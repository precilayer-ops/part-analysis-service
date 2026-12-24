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
area is the reported area."""
import math

import numpy as np
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape

from . import geom, raycast
from .aag import CONCAVE

REF_THICKNESS = 0.5  # mm, the app's -tx
REF_CLEARANCE = 1.0  # mm, the app's -cx
SAMPLE_FRACTION = 1e-2  # sample spacing, as a fraction of the diagonal
RAY_EPS = 1e-7  # hits closer than this fraction of the diagonal are the start face
MIN_EDGE = 1e-3  # mm: a concave edge shorter than this cannot be cut
SQUARE = math.pi / 2 + math.radians(0.5)  # concave angle beyond square: an undercut
R2_A, R2_B = 0.7548776662466927, 0.5698402909980532  # R2 low-discrepancy sequence


def _merge(meshes):
    meshes = [m for m in meshes if len(m[2])]
    offsets = np.cumsum([0] + [len(p) for p, _, _ in meshes])[:-1]
    points = np.concatenate([p for p, _, _ in meshes])
    normals = np.concatenate([n for _, n, _ in meshes])
    triangles = np.concatenate([t.astype(np.int64) + o for (_, _, t), o in zip(meshes, offsets)])
    return points, normals, triangles


def samples(points, normals, triangles, spacing):
    """Sample points spread over the mesh: each triangle is cut into k x k
    equal pieces about spacing across (k = 1 for small triangles), with one
    sample per piece, at a point of a low-discrepancy sequence inside it (the
    centroid when k = 1). Returns the pieces' corners (n x 3 x 3), the
    samples' positions and unit normals (interpolated from the vertex
    normals) and the pieces' areas."""
    a, b, c = (points[triangles[:, i]] for i in range(3))
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    k = np.maximum(np.ceil(np.sqrt(area) / spacing), 1).astype(np.int64)
    corners, centres, dirs, areas = [], [], [], []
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
    return np.concatenate(corners), np.concatenate(centres), np.concatenate(dirs), np.concatenate(areas)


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


def analyze(meshes):
    """({"thicknessAnalysis": ..., "clearanceAnalysis": ...}, issues) for a
    body, from its face meshes (export.face_meshes). issues: the DFM GLB's
    groups [(name, [(positions, normals, triangles)])], those with samples below."""
    points, normals, triangles = _merge(meshes)
    if not len(triangles):
        return {"thicknessAnalysis": _summary(np.zeros(0), np.zeros(0), REF_THICKNESS, "Thickness"),
                "clearanceAnalysis": _summary(np.zeros(0), np.zeros(0), REF_CLEARANCE, "Clearance")}, []
    diag = float(np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
    corners, centres, dirs, area = samples(points, normals, triangles, SAMPLE_FRACTION * diag)
    dist, _ = raycast.nearest_hits(points[triangles], np.concatenate([centres, centres]),
                                   np.concatenate([-dirs, dirs]), RAY_EPS * diag)
    n = len(centres)
    issues = []
    for name, below in (("Thickness issues", dist[:n] < REF_THICKNESS),
                        ("Clearance issues", dist[n:] < REF_CLEARANCE)):
        if below.any():
            m = int(below.sum())
            issues.append((name, [(corners[below].reshape(-1, 3), np.repeat(dirs[below], 3, axis=0),
                                   np.arange(3 * m).reshape(m, 3))]))
    return {
        "thicknessAnalysis": _summary(dist[:n], area, REF_THICKNESS, "Thickness"),
        "clearanceAnalysis": _summary(dist[n:], area, REF_CLEARANCE, "Clearance"),
    }, issues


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



def accessibility(aag):
    """(the accessibility part of body["dfm"], its warnings). An edge is
    inaccessible when it is concave and either its faces close in past
    square (an undercut no end mill reaches) or it is shorter than MIN_EDGE;
    a corner is impossible when every edge at it is concave (walls meeting
    sharp, which a round tool cannot cut). Faces are never inaccessible here,
    as on all the SDK's outputs seen. Ids are the SDK's (1-based map order)."""
    concave = {e: l.angle for f in aag.ids() for nb, l in aag.neighbors(f).items()
               if l.kind == CONCAVE for e in l.edges}
    short = {e for e in concave if geom.edge_length(aag.edge(e)) < MIN_EDGE}
    edges = sorted(e for e, angle in concave.items() if angle > SQUARE or e in short)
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
        if len(at) >= 3 and at <= concave.keys():
            corners.append(i)
            faces |= {aag.face_map.FindIndex(f) for f in vertex_faces.FindFromKey(v)}
    result = {
        "faceAccessibility": {"inaccessibleArea": 0, "numInaccessibleFaces": 0},
        "edgeAccessibility": {"inaccessibleLength": sum(geom.edge_length(aag.edge(e)) for e in edges),
                              # A short edge is counted once for each of its two faces
                              # (as the SDK counts them, seen on one body: 085DAP1110).
                              "numInaccessibleEdges": len(edges) + len(short)},
        "vertexAccessibility": {"numInaccessibleVertices": len(corners)},
    }
    warnings = []
    if corners:
        warnings.append({"code": 2201, "label": "cncCode_PartBody_Warn_ImpossibleCorner",
                         "faceIds": sorted(faces), "vertexIds": corners})
    if edges:
        warnings.append({"code": 2203, "label": "cncCode_PartBody_Warn_InaccessibleEdges", "edgeIds": edges})
    return result, warnings

