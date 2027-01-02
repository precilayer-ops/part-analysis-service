"""DFM checks, as the SDK reports them in body["dfm"]: accessibility (from
the face graph) and thickness and clearance (from the mesh).

The body's mesh (the one written to the GLB files) is cut into pieces about
SAMPLE_FRACTION of its bounding-box diagonal across (the SDK meshes elements
of 1/1000 to 1/100 of the diagonal), with one sample in each. From every
sample a ray goes inward (thickness: distance to the other side of the
material) and outward (clearance: distance to the next wall of the part);
min and max are taken over the samples that hit, and "area" is the area of
the pieces whose sample is below the reference value. Those pieces are the
DFM GLB's "Thickness issues" and "Clearance issues", as in the SDK's, whose
area is the reported area.

The smallest of these distances is often no wall or gap but the sharp edge or
corner where two faces meet. So the thinnest wall and the smallest gap between
two faces that do not touch are reported as well, with those faces."""
import math

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape
from OCP.gp import gp_Pnt, gp_Vec

from . import export, geom, raycast
from .aag import CONCAVE
from .milling import TANGENT, Rays

REF_THICKNESS = 0.5  # mm, the app's -tx
REF_CLEARANCE = 1.0  # mm, the app's -cx
SAMPLE_FRACTION = 1e-2  # sample spacing, as a fraction of the diagonal
RAY_EPS = 1e-7  # hits closer than this fraction of the diagonal are the start face
SQUARE = math.pi / 2 + math.radians(0.5)  # concave angle beyond square: an undercut
EDGE_SPOTS = (0.1, 0.5, 0.9)  # where along an edge the ways in are tried
EDGE_OFF = 0.01  # mm: rays to an edge start this far off its faces
AROUND = 0.7  # an edge goes around an axis when the cosine between them is below this
INTO = 0.02  # a way in leans into a face when it goes against its normal by more than this
SPOTS = 16  # on each face, looked at for its accessibility
SEEN = 1 / 8  # the share of them that may be seen on a face still out of reach
OFF_MESH, MAX_OFF_MESH = 1e-4, 0.02  # the spots' distance off the face: of the diagonal, and at most in mm
SAME_AXIS = 0.9999  # cosine
LOOKS = 20000  # faces times directions cast at once
R2_A, R2_B = 0.7548776662466927, 0.5698402909980532  # R2 low-discrepancy sequence


def samples(points, normals, triangles, spacing):
    """Sample points spread over the mesh: each triangle is cut into k x k
    equal pieces about spacing across (k = 1 for small triangles), with one
    sample per piece, at a point of a low-discrepancy sequence inside it (the
    centroid when k = 1). Returns the pieces' corners (n x 3 x 3), the
    samples' positions and unit normals (interpolated from the vertex
    normals), the pieces' areas and the triangles they are cut from."""
    a, b, c = (points[triangles[:, i]] for i in range(3))
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    k = np.maximum(np.ceil(np.sqrt(area) / spacing), 1).astype(np.int64)
    corners, centres, dirs, areas, sources = [], [], [], [], []
    for kk in np.unique(k):
        sel = np.nonzero(k == kk)[0]
        g = _grid(int(kk))  # pieces x corners x weights
        if kk == 1:
            inner = np.full((1, 3), 1 / 3)
        else:  # R2 sequence mapped uniformly onto each piece
            j = np.arange(len(g)) + 0.5
            root = np.sqrt((j * R2_A) % 1.0)
            r2 = (j * R2_B) % 1.0
            inner = np.stack([1 - root, root * (1 - r2), root * r2], axis=1)
        wp = np.einsum("pc,pcw->pw", inner, g)  # each sample's weights on its triangle
        tri_pts, tri_nrm = np.stack([a[sel], b[sel], c[sel]], axis=1), normals[triangles[sel]]
        corners.append(np.einsum("pcw,mwx->mpcx", g, tri_pts).reshape(-1, 3, 3))
        centres.append(np.einsum("pw,mwx->mpx", wp, tri_pts).reshape(-1, 3))
        dirs.append(_unit(np.einsum("pw,mwx->mpx", wp, tri_nrm)).reshape(-1, 3))
        areas.append(np.repeat(area[sel] / kk ** 2, kk ** 2))
        sources.append(np.repeat(sel, kk ** 2))
    return tuple(np.concatenate(x) for x in (corners, centres, dirs, areas, sources))


def _grid(k):
    """Barycentric weights (k * k, 3 corners, 3) of a triangle cut into
    k x k equal triangles, all turned as the triangle is: row i (from the
    first corner), then j, an upright piece and (but last in the row) the one
    upside down after it."""
    tris = []
    for i in range(k):
        for j in range(k - i):
            tris.append(((i, j), (i + 1, j), (i, j + 1)))
            if j < k - i - 1:
                tris.append(((i + 1, j), (i + 1, j + 1), (i, j + 1)))
    uv = np.array(tris, float) / k
    return np.concatenate([1 - uv.sum(axis=-1, keepdims=True), uv], axis=-1)


def _unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-30)


def _summary(dist, area, ref, kind):
    hit = np.isfinite(dist)
    d = dist[hit]
    return {
        f"max{kind}": float(d.max()) if len(d) else 0.0,
        f"min{kind}": float(d.min()) if len(d) else 0.0,
        f"ref{kind}": ref,
        "area": float(area[hit][d < ref].sum()),
    }


def _touching(solid, count):
    """The pairs of faces that share a vertex (each face with itself among
    them), as a sorted array of face * count + face, with 0-based faces."""
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(solid, TopAbs_FACE, faces)
    vertex_faces = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(solid, TopAbs_VERTEX, TopAbs_FACE, vertex_faces)
    pairs = {f * (count + 1) for f in range(count)}
    for i in range(1, vertex_faces.Extent() + 1):
        at = {faces.FindIndex(f) - 1 for f in vertex_faces.FindFromIndex(i)}
        pairs |= {a * count + b for a in at for b in at}
    return np.array(sorted(pairs))


def _closest(dist, pairs, touching, count):
    """{"value", "faceIds"} of the shortest distance between two faces that do
    not touch, or None."""
    apart = np.nonzero(np.isfinite(dist) & ~np.isin(pairs, touching))[0]
    if not len(apart):
        return None
    at = apart[dist[apart].argmin()]
    return {"value": float(dist[at]), "faceIds": sorted(int(f) + 1 for f in divmod(pairs[at], count))}


def analyze(solid, meshes):
    """({"thicknessAnalysis": ..., "clearanceAnalysis": ...}, issues) for a
    body, from its face meshes (export.face_meshes), with "thinnestWall" and
    "smallestGap" where it has them. issues: the DFM GLB's groups
    [(name, [(positions, normals, triangles)])], those with samples below."""
    points, normals, triangles = export.merged(meshes)
    if not len(triangles):
        return {"thicknessAnalysis": _summary(np.zeros(0), np.zeros(0), REF_THICKNESS, "Thickness"),
                "clearanceAnalysis": _summary(np.zeros(0), np.zeros(0), REF_CLEARANCE, "Clearance")}, []
    diag = float(np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
    corners, centres, dirs, area, sources = samples(points, normals, triangles, SAMPLE_FRACTION * diag)
    dist, hit = raycast.nearest_hits(points[triangles], np.concatenate([centres, centres]),
                                     np.concatenate([-dirs, dirs]), RAY_EPS * diag)
    n = len(centres)
    issues = []
    for name, below in (("Thickness issues", dist[:n] < REF_THICKNESS),
                        ("Clearance issues", dist[n:] < REF_CLEARANCE)):
        if below.any():
            m = int(below.sum())
            issues.append((name, [(corners[below].reshape(-1, 3), np.repeat(dirs[below], 3, axis=0),
                                   np.arange(3 * m).reshape(m, 3))]))
    result = {
        "thicknessAnalysis": _summary(dist[:n], area, REF_THICKNESS, "Thickness"),
        "clearanceAnalysis": _summary(dist[n:], area, REF_CLEARANCE, "Clearance"),
    }
    count = len(meshes)
    faces = np.repeat(np.arange(count), [len(t) for _, _, t in meshes])  # of each triangle
    pairs = np.tile(faces[sources], 2) * count + faces[hit]
    touching = _touching(solid, count)
    for name, part in (("thinnestWall", slice(n)), ("smallestGap", slice(n, None))):
        closest = _closest(dist[part], pairs[part], touching, count)
        if closest:
            result[name] = closest
    return result, issues


def warnings(result):
    """The image's semantic warnings for a DFM result: a thickness issue when
    some area is thinner than the reference thickness, a clearance issue when
    some is closer than the reference clearance (both without face ids)."""
    out = []
    if result["thicknessAnalysis"]["area"] > 0:
        out.append({"code": 2204, "label": "cncCode_PartBody_Warn_ThicknessIssue"})
    if result["clearanceAnalysis"]["area"] > 0:
        out.append({"code": 2205, "label": "cncCode_PartBody_Warn_ClearanceIssue"})
    return out



def _threads(aag):
    """The faces of modelled threads: freeform faces that meet in a concave
    spiral (a flank and the root), and the faces that only close such a
    groove's ends."""
    spirals = {f for f in aag.ids() if aag.kinds[f] == geom.FREEFORM
               for nb, link in aag.neighbors(f).items() if link.kind == CONCAVE and aag.kinds[nb] == geom.FREEFORM
               and any(BRepAdaptor_Curve(aag.edge(e)).GetType() not in (GeomAbs_Line, GeomAbs_Circle)
                       for e in link.edges)}
    inner = {f: {nb for nb, link in aag.neighbors(f).items() if link.kind == CONCAVE} for f in aag.ids()}
    return spirals | {f for f in aag.ids() if inner[f] and inner[f] <= spirals}


def _blocked_edges(aag, rays, exempt):
    """(undercuts, blocked): the concave edges no milling tool can cut. An
    undercut's faces close in past square. Any other edge is blocked when at
    some spot on it no tool comes straight in: not square onto either of its
    faces (an end mill's corner cuts it), nor along the axis of the round
    hole it goes around (a drill's tip or a counterbore does). Edges between
    two exempt faces are left out."""
    undercuts, blocked = [], []
    for f in aag.ids():
        for nb, link in aag.neighbors(f).items():
            if nb < f or link.kind != CONCAVE or link.angle <= TANGENT or (f in exempt and nb in exempt):
                continue
            if link.angle > SQUARE:
                undercuts += link.edges
            else:
                blocked += [e for e in link.edges if not _cuttable(aag, rays, e, (f, nb))]
    return undercuts, blocked


def _cuttable(aag, rays, eid, fids):
    """True when at every spot tried on the edge a tool comes straight in."""
    curve = BRepAdaptor_Curve(aag.edge(eid))
    first, last = curve.FirstParameter(), curve.LastParameter()
    sides = [(aag.face(f), BRepAdaptor_Surface(aag.face(f), False), aag.edge(eid)) for f in fids]
    axes = [gp_Vec(geom.axis_of(aag.face(f))[1]) for f in fids
            if aag.kinds[f] in (geom.CYLINDER, geom.CONE) and geom.is_internal(aag.face(f))]
    axes += [a.Reversed() for a in axes]
    for spot in EDGE_SPOTS:
        t = first + (last - first) * spot
        p, along = gp_Pnt(), gp_Vec()
        curve.D1(t, p, along)
        normals = [aag.normal_on_edge(*side, t) for side in sides]
        if None in normals or along.Magnitude() < 1e-12:
            continue
        along.Normalize()
        for n in normals:
            p.Translate(n.Multiplied(EDGE_OFF))
        ways = [a for a in axes if abs(a.Dot(along)) < AROUND and all(a.Dot(n) > -INTO for n in normals)]
        if all(rays.blocked(p, way) for way in ways + normals):
            return False
    return True


def _spots(positions, normals, triangles):
    """(points, unit normals): SPOTS points spread evenly over a face's mesh."""
    corners = positions[triangles]
    area = np.linalg.norm(np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), axis=1)
    j = np.arange(SPOTS) + 0.5
    pick = np.searchsorted(np.cumsum(area), j / SPOTS * area.sum()).clip(max=len(area) - 1)
    root, r2 = np.sqrt((j * R2_A) % 1.0), (j * R2_B) % 1.0  # (as in samples)
    w = np.stack([1 - root, root * (1 - r2), root * r2], axis=1)
    return (np.einsum("pw,pwx->px", w, corners[pick]),
            _unit(np.einsum("pw,pwx->px", w, normals[triangles[pick]])))


def _hidden_faces(meshes, axes, exempt):
    """The faces, but for the exempt ones, that no straight tool sees along
    any of the part's axes (x, y, z and `axes`, both ways): all but SEEN of
    the spots on them are in the dark. axes: {face id: its axis} of the
    round faces."""
    fids = [f for f, mesh in enumerate(meshes, 1) if f not in exempt and len(mesh[2])]
    if not fids:
        return []
    points, normals = (np.stack(x) for x in zip(*(_spots(*meshes[f - 1]) for f in fids)))
    vertices, _, triangles = export.merged(meshes)
    diag = float(np.linalg.norm(vertices.max(axis=0) - vertices.min(axis=0)))
    starts = points + normals * min(OFF_MESH * diag, MAX_OFF_MESH)
    main = np.eye(3)
    every = main
    for d in axes.values():
        if np.abs(every @ d).max() < SAME_AXIS:
            every = np.vstack([every, d])
    lit = np.zeros(points.shape[:2], dtype=bool)
    # Nearly every face is seen along x, y or z or its own axis: only the few
    # others are looked at along all the axes.
    for ways in (lambda f: main, lambda f: [axes[f]] if f in axes else [], lambda f: every):
        looks = [(i, d) for i in np.nonzero(lit.mean(axis=1) <= SEEN)[0] for way in ways(fids[i]) for d in (way, -way)]
        for at in range(0, len(looks), LOOKS):
            which, dirs = (np.array(x) for x in zip(*looks[at:at + LOOKS]))
            look, spot = np.nonzero(np.einsum("lsx,lx->ls", normals[which], dirs) > -1e-4)
            dist, _ = raycast.nearest_hits(vertices[triangles], starts[which[look], spot], dirs[look], RAY_EPS * diag)
            free = np.isinf(dist)
            lit[which[look[free]], spot[free]] = True
    return [f for f, share in zip(fids, lit.mean(axis=1)) if share <= SEEN]


def accessibility(aag, meshes, turned=frozenset()):
    """(the accessibility part of body["dfm"], its warnings): the faces and
    concave edges no milling tool can reach, and the impossible corners,
    where every edge is concave (walls meeting sharp, which a round tool
    cannot cut). `turned` faces, cut on the lathe, and those of modelled
    threads need no mill to reach them. The faces are looked at on their
    meshes (export.face_meshes), which needs the compiled ray caster: without
    it they are left out. Ids are the SDK's (1-based map order)."""
    concave = {e for f in aag.ids() for link in aag.neighbors(f).values() if link.kind == CONCAVE for e in link.edges}
    exempt = turned | _threads(aag)
    undercuts, blocked = _blocked_edges(aag, Rays(aag), exempt)
    edges = sorted(undercuts + blocked)
    vertices = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(aag.solid, TopAbs_VERTEX, vertices)
    vertex_edges = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(aag.solid, TopAbs_VERTEX, TopAbs_EDGE, vertex_edges)
    vertex_faces = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(aag.solid, TopAbs_VERTEX, TopAbs_FACE, vertex_faces)
    corners, faces = [], set()
    for i in range(1, vertices.Extent() + 1):
        v = vertices.FindKey(i)
        at = {aag.edge_map.FindIndex(e) for e in vertex_edges.FindFromKey(v)}
        if len(at) >= 3 and at <= concave:
            corners.append(i)
            faces |= {aag.face_map.FindIndex(f) for f in vertex_faces.FindFromKey(v)}
    result, warnings = {}, []
    if corners:
        warnings.append({"code": 2201, "label": "cncCode_PartBody_Warn_ImpossibleCorner",
                         "faceIds": sorted(faces), "vertexIds": corners})
    if raycast.available:
        round_faces = {f: np.array(geom.axis_of(aag.face(f))[1].Coord()) for f in aag.ids()
                       if aag.kinds[f] in (geom.CYLINDER, geom.CONE)}
        hidden = _hidden_faces(meshes, round_faces, exempt)
        result["faceAccessibility"] = {"inaccessibleArea": sum(geom.face_area(aag.face(f)) for f in hidden),
                                       "numInaccessibleFaces": len(hidden)}
        warnings += [{"code": 2202, "label": "cncCode_PartBody_Warn_InaccessibleFaces", "faceIds": group}
                     for group in _joined(aag, hidden)]
    if edges:
        warnings.append({"code": 2203, "label": "cncCode_PartBody_Warn_InaccessibleEdges", "edgeIds": edges})
    result |= {
        "edgeAccessibility": {"inaccessibleLength": sum(geom.edge_length(aag.edge(e)) for e in edges),
                              # (the SDK counts a blocked edge once for each of its two faces)
                              "numInaccessibleEdges": len(undercuts) + 2 * len(blocked)},
        "vertexAccessibility": {"numInaccessibleVertices": len(corners)},
    }
    return result, warnings


def _joined(aag, fids):
    """The faces in groups that touch, each sorted."""
    left, groups = set(fids), []
    while left:
        group, grow = set(), {min(left)}
        while grow:
            group |= grow
            grow = {nb for f in grow for nb in aag.neighbors(f)} & left - group
        left -= group
        groups.append(sorted(group))
    return groups
