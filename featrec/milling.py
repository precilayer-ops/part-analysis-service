"""Milling features: free flats, side milling faces, shoulders and prismatic
milling (pockets, slots and steps).

Faces are split into:
- pockets: faces joined by concave edges (plus inside corner blends and the
  walls those blend into), all machined along one tool axis;
- shoulders: a pocket of exactly two planes meeting in one concave edge,
  both reachable by the tool; when only the floor is reachable it is an
  end milling face instead;
- free flats: the remaining planes without concave edges (outer faces of
  the stock, top faces of bosses, outer chamfers);
- side milling: the remaining outside (convex) cylinders.
"""
import math
from collections import OrderedDict

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepTools import BRepTools
from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
from OCP.GProp import GProp_GProps
from OCP.IntCurvesFace import IntCurvesFace_Intersector
from OCP.TopAbs import TopAbs_EDGE, TopAbs_IN, TopAbs_VERTEX
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt2d, gp_Vec

from . import blends, geom
from .aag import CONCAVE, CONVEX, SMOOTH
from .lathe import boundary_points

ANG_TOL = 1e-3  # rad
BOX_TOL = 1e-3  # mm
AXES = (gp_Vec(1, 0, 0), gp_Vec(0, 1, 0), gp_Vec(0, 0, 1))
BEVEL = (math.radians(30), math.radians(60))  # concave edge angles that do not join a pocket
REACH_GRID = 3  # sample points per face side for the reachability test
REACH_GRID_MAX = 27  # finer grids (x3) are tried while no point lands inside the face
REACH_START = 1e-3  # mm: rays start this far off the face
RAY_BOX_GAP = 1e-3  # mm: face boxes are enlarged by this before the ray test
RAY_CACHE = 2000  # face intersectors kept between rays
FULL_TURN = 2 * math.pi - math.radians(2.0)
OFF_FACE = 0.05  # mm: the SDK's side access rays (and a plane's opposite face) start this far off the face


class Rays:
    """Tests whether a tool can reach a face straight along a direction.

    A ray is tested only against the faces whose bounding box it crosses;
    their intersectors are built on demand and at most RAY_CACHE are kept,
    so memory does not grow with the size of the part."""

    def __init__(self, aag):
        self.aag = aag
        lo, hi = [], []
        for fid in aag.ids():
            box = Bnd_Box()
            BRepBndLib.Add_s(aag.face(fid), box, False)
            box.Enlarge(RAY_BOX_GAP)
            x0, y0, z0, x1, y1, z1 = box.Get()
            lo.append((x0, y0, z0))
            hi.append((x1, y1, z1))
        # (one row per axis: the slab test runs an axis at a time)
        self.lo, self.hi = np.array(lo).T.copy(), np.array(hi).T.copy()
        self.cache = OrderedDict()

    def _intersector(self, fid):
        isect = self.cache.pop(fid, None)
        if isect is None:
            isect = IntCurvesFace_Intersector(self.aag.face(fid), 1e-6)
            if len(self.cache) >= RAY_CACHE:
                self.cache.popitem(last=False)
        self.cache[fid] = isect
        return isect

    def _crossed(self, p, direction):
        """(line, ids of the faces whose box the ray from p crosses, nearest
        box first, and the distance along the ray to each box)."""
        o = np.array([p.X(), p.Y(), p.Z()])
        d = np.array([direction.X(), direction.Y(), direction.Z()])
        d = d / np.linalg.norm(d)
        # Slab test of the ray against every face box (an axis where the ray
        # does not move: inside the slab = no limit, outside = missed).
        n = self.lo.shape[1]
        t_near, t_far = np.full(n, -np.inf), np.full(n, np.inf)
        for k in range(3):
            if abs(d[k]) > 1e-12:
                t1, t2 = (self.lo[k] - o[k]) / d[k], (self.hi[k] - o[k]) / d[k]
                np.maximum(t_near, np.minimum(t1, t2), out=t_near)
                np.minimum(t_far, np.maximum(t1, t2), out=t_far)
            else:
                out = (self.lo[k] > o[k]) | (o[k] > self.hi[k])
                t_near[out], t_far[out] = np.inf, -np.inf
        hit = np.nonzero(t_far >= np.maximum(t_near, REACH_START))[0]
        hit = hit[np.argsort(t_near[hit])]
        return gp_Lin(p, gp_Dir(*d)), [int(i) + 1 for i in hit], t_near[hit]

    def _blocked(self, p, direction):
        """True when the ray from p along the direction meets the part."""
        line, fids, _ = self._crossed(p, direction)
        for fid in fids:
            isect = self._intersector(fid)
            isect.Perform(line, REACH_START, 1e9)
            if isect.NbPnt():
                return True
        return False

    def distance(self, p, direction):
        """How far the ray from p along the direction goes before it meets
        the part (None: it never does)."""
        line, fids, enter = self._crossed(p, direction)
        best = None
        for fid, t in zip(fids, enter):
            if best is not None and t > best:  # (no face is met before its box)
                break
            isect = self._intersector(fid)
            isect.Perform(line, REACH_START, 1e9)
            for k in range(1, isect.NbPnt() + 1):
                if best is None or isect.WParameter(k) < best:
                    best = isect.WParameter(k)
        return best

    def reachable(self, aag, fid, direction):
        """True when at least half of the sample points inside the face see
        open space along the direction (nothing of the part in the way)."""
        points = [p for _, _, p in _sample_points(aag.face(fid))]
        free = blocked = 0
        for p in points:  # stop as soon as the majority is known
            if self._blocked(p, direction):
                blocked += 1
            else:
                free += 1
            if 2 * free >= len(points):
                return True
            if 2 * blocked > len(points):
                return False
        return False

    def side_axes(self, aag, fid, axes):
        """The axes along the face a side milling tool can come along: those
        along which every sample point of the face (on a plane its boundary,
        else a grid over it), OFF_FACE off it, sees open space."""
        face = aag.face(fid)
        if aag.kinds[fid] == geom.PLANE:
            off = face_normal(aag, fid).Multiplied(OFF_FACE)
            points = [p.Translated(off) for p in _corners_and_middles(face)]
        else:
            points = []
            for u, v, p in _sample_points(face):
                n = geom.face_normal_at(face, u, v)
                points.append(p.Translated(n.Normalized().Multiplied(OFF_FACE)) if n else p)
        return [a for a in axes if points and not any(self._blocked(p, a) for p in points)]


def _sample_points(face):
    """(u, v, point) on a REACH_GRID x REACH_GRID grid over the face's
    parameter range, inside the face; a finer grid where none is (a ring
    whose hole covers the coarse grid)."""
    surf = BRepAdaptor_Surface(face)
    inside = BRepTopAdaptor_FClass2d(face, 1e-7)
    u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
    v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
    grid = REACH_GRID
    while True:
        points = []
        for i in range(grid):
            for j in range(grid):
                u = u0 + (u1 - u0) * (i + 0.5) / grid
                v = v0 + (v1 - v0) * (j + 0.5) / grid
                if inside.Perform(gp_Pnt2d(u, v)) == TopAbs_IN:
                    points.append((u, v, surf.Value(u, v)))
        if points or grid >= REACH_GRID_MAX:
            return points
        grid *= 3


def _corners_and_middles(face):
    """The face's vertices and the middle of each of its edges."""
    corners = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(face, TopAbs_VERTEX, corners)
    points = [BRep_Tool.Pnt_s(TopoDS.Vertex_s(corners.FindKey(i))) for i in range(1, corners.Extent() + 1)]
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        c = BRepAdaptor_Curve(TopoDS.Edge_s(exp.Current()))
        points.append(c.Value((c.FirstParameter() + c.LastParameter()) / 2))
        exp.Next()
    return points


def _outer_contour(face):
    """(area, length) inside the face's outer boundary (holes in it filled)."""
    wire = BRepTools.OuterWire_s(face)
    filled = BRepBuilderAPI_MakeFace(BRep_Tool.Surface_s(face), wire).Face()
    length = 0.0
    exp = TopExp_Explorer(wire, TopAbs_EDGE)
    while exp.More():
        length += geom.edge_length(TopoDS.Edge_s(exp.Current()))
        exp.Next()
    return geom.face_area(filled), length


def face_normal(aag, fid):
    face = aag.face(fid)
    n = geom.face_normal_at(face, *geom.face_mid_uv(face))
    return n.Normalized()


def json_dir(v):
    return [0 if abs(c) < 1e-9 else round(c, 6) for c in (v.X(), v.Y(), v.Z())]


def _on_box(aag, fid, box):
    """True for a plane lying on a side of the bounding box (raw stock face)."""
    pl = BRepAdaptor_Surface(aag.face(fid)).Plane()
    d, o = pl.Axis().Direction(), pl.Location()
    for i, (c, dc) in enumerate(((o.X(), d.X()), (o.Y(), d.Y()), (o.Z(), d.Z()))):
        if abs(abs(dc) - 1) < ANG_TOL:
            return abs(c - box[i]) < BOX_TOL or abs(c - box[i + 3]) < BOX_TOL
    return False


def _inside_curved(aag, fid):
    return aag.kinds[fid] in (geom.CYLINDER, geom.CONE) and geom.is_internal(aag.face(fid))


def _blends_in(aag, seeds, f, nb):
    """A smooth edge joins nb to f's pocket when one side started the pocket;
    an outer round (convex curved face) only joins next to an inside arc."""
    for a, b in ((f, nb), (nb, f)):
        if a in seeds and (aag.kinds[b] == geom.PLANE or b in seeds or _inside_curved(aag, a)):
            return True
    return False


def _joins(link):
    """A concave edge joins two faces of a pocket unless it is a 45-degree
    bevel's (30 to 60 degrees): walls meet floors and each other square."""
    return link.kind == CONCAVE and not BEVEL[0] < link.angle < BEVEL[1]


def _pockets(aag, cand):
    """Connected groups of candidate faces joined by concave edges. A smooth
    edge joins a face to the group only next to a face that is concave or
    curved inwards: corner blends and the walls they round off join, outer
    rounds between free flats do not."""
    seeds = {f for f in cand if _inside_curved(aag, f) or any(
        _joins(link) and nb in cand for nb, link in aag.neighbors(f).items())}
    groups, seen = [], set()
    for start in sorted(seeds):
        if start in seen:
            continue
        group, stack = set(), [start]
        while stack:
            f = stack.pop()
            if f in group:
                continue
            group.add(f)
            for nb, link in aag.neighbors(f).items():
                if nb not in cand or nb in group:
                    continue
                if _joins(link) or (link.kind == SMOOTH and _blends_in(aag, seeds, f, nb)):
                    stack.append(nb)
        seen |= group
        groups.append(group)
    return groups


def _extent(aag, fid, axis):
    """Min and max of the face's boundary projected on an axis."""
    ts = [gp_Vec(p.X(), p.Y(), p.Z()).Dot(axis) for p in boundary_points(aag.face(fid))]
    return min(ts), max(ts)


def _in_plane_size(aag, fid, normal):
    """(maxLength, maxWidth) of a planar face, measured along the two
    coordinate axes lying in its plane (or its own u/v otherwise)."""
    dirs = [a for a in AXES if abs(a.Dot(normal)) < ANG_TOL]
    if len(dirs) < 2:
        pl = BRepAdaptor_Surface(aag.face(fid)).Plane().Position()
        dirs = [gp_Vec(pl.XDirection()), gp_Vec(pl.YDirection())]
    sizes = sorted((hi - lo for lo, hi in (_extent(aag, fid, d) for d in dirs[:2])), reverse=True)
    return sizes[0], sizes[1]


def _axis(aag, group):
    """Tool axis of a pocket: the plane normal (pointing out of the
    material) under which the largest area is either a floor facing along
    it or a wall parallel to it."""
    def fits(axis):
        total = 0.0
        for f in group:
            if aag.kinds[f] == geom.PLANE:
                d = face_normal(aag, f).Dot(axis)
                ok = d > 1 - ANG_TOL or abs(d) < ANG_TOL
            elif aag.kinds[f] == geom.CYLINDER:
                ok = abs(abs(gp_Vec(geom.axis_of(aag.face(f))[1]).Dot(axis)) - 1) < ANG_TOL
            else:
                ok = False
            total += geom.face_area(aag.face(f)) if ok else 0.0
        return total
    options = [face_normal(aag, f) for f in sorted(group) if aag.kinds[f] == geom.PLANE]
    options += [gp_Vec(geom.axis_of(aag.face(f))[1]) for f in sorted(group)
                if aag.kinds[f] == geom.CYLINDER]
    return max(options, key=fits) if options else None


def _parallel(aag, fid, axis):
    """True when the face runs along the axis (a wall for that axis)."""
    if aag.kinds[fid] == geom.PLANE:
        return abs(face_normal(aag, fid).Dot(axis)) < ANG_TOL
    if aag.kinds[fid] == geom.CYLINDER:
        return abs(abs(gp_Vec(geom.axis_of(aag.face(fid))[1]).Dot(axis)) - 1) < ANG_TOL
    return False


def _through_axis(aag, group):
    """A direction every face of the group runs along (a cut through the
    part), pointing towards a positive coordinate; None if there is none."""
    planes = [face_normal(aag, f) for f in sorted(group) if aag.kinds[f] == geom.PLANE]
    options = list(AXES) + [gp_Vec(geom.axis_of(aag.face(f))[1]) for f in sorted(group)
                            if aag.kinds[f] == geom.CYLINDER]
    options += [a.Crossed(b) for a in planes for b in planes if a.Crossed(b).Magnitude() > 1e-3][:1]
    for d in options:
        d = d.Normalized()
        if all(_parallel(aag, f, d) for f in group):
            return d.Reversed() if min(d.X(), d.Y(), d.Z()) < -1 + ANG_TOL or (
                d.X() + d.Y() + d.Z()) < 0 else d
    return None


def _open_along(aag, rays, group, axis):
    """Whether a side milling tool can come along the axis to any face of the group."""
    return any(rays.side_axes(aag, f, [axis]) for f in sorted(group))


def _axes(aag, rays, group):
    """Tool axes the pocket is machined along. Floors (planes joined to the
    rest by concave or smooth edges, reachable along their normal) are taken
    largest first, each only if it adds faces no earlier axis covers; a cut
    through the part is added last, again only if it covers something new."""
    floors = sorted((f for f in group if aag.kinds[f] == geom.PLANE and any(
        link.kind in (CONCAVE, SMOOTH) and nb in group for nb, link in aag.neighbors(f).items())),
        key=lambda f: -geom.face_area(aag.face(f)))
    options = [face_normal(aag, f) for f in floors if rays.reachable(aag, f, face_normal(aag, f))]
    through = _through_axis(aag, group)
    if through is not None and not _open_along(aag, rays, group, through) and _open_along(
            aag, rays, group, through.Reversed()):
        through = through.Reversed()  # a cut open at one end only is machined from that end
    if through is not None:
        # In a cut through the part, a floor counts only as the bottom of a
        # channel (walls on both sides), not of an open step.
        options = [a for a in options if sum(
            1 for f in group if aag.kinds[f] == geom.PLANE and _parallel(aag, f, a)) >= 2]
        options.append(through)
    axes, covered = [], set()
    for axis in options:
        faces = {f for f in group if _parallel(aag, f, axis) or (
            aag.kinds[f] == geom.PLANE and face_normal(aag, f).Dot(axis) > 1 - ANG_TOL)}
        if faces - covered:
            axes.append(axis)
            covered |= faces
    return axes


def _configuration(aag, rays, group, axis, walls_parallel):
    faces = sorted(group)
    bottoms = [f for f in faces if axis is not None and aag.kinds[f] == geom.PLANE
               and face_normal(aag, f).Dot(axis) > 1 - ANG_TOL]
    walls = [f for f in faces if f not in bottoms
             and (not walls_parallel or _parallel(aag, f, axis))]
    depth = 0.0
    if axis is not None:
        spans = [_extent(aag, f, axis) for f in faces]
        depth = max(hi for _, hi in spans) - min(lo for lo, _ in spans)
    # Blends left over (between the floor and its walls) are the
    # configuration's fillets.
    fillets = [b for b in (blends.fillet(aag, f) for f in faces if f not in walls and f not in bottoms)
               if b is not None]
    fillet_faces = {f for b in fillets for f in b["faceIds"]}
    wall_items = [_wall(aag, rays, f, axis) for f in walls]
    curvature = {w["faceId"]: w["maxConcaveCurvature"] for w in wall_items}
    distances = [w["oppositeFaceDistance"] for w in wall_items if w["oppositeFaceDistance"] is not None]
    bottom_items = []
    for f in bottoms:
        length, width = _in_plane_size(aag, f, axis)
        # Its walls: met in a concave edge, or across a floor fillet.
        sides = {nb for nb, link in aag.neighbors(f).items() if link.kind == CONCAVE and nb in group}
        sides |= {w for nb in aag.neighbors(f) if nb in fillet_faces
                  for w in aag.neighbors(nb) if w in curvature}
        curved = [curvature[w] for w in sides if curvature.get(w) is not None]
        bottom_items.append({
            "faceId": f,
            "area": geom.face_area(aag.face(f)),
            "maxLength": length,
            "maxWidth": width,
            "outerContourLength": _outer_contour(aag.face(f))[1],
            "maxConcaveCurvature": max(curved) if curved else None,
            "walls": sorted(sides),
        })
    return {
        "axis": json_dir(axis) if axis is not None else None,
        "depth": depth,
        "clearance": min(distances) if distances else None,
        "faceIds": sorted(walls + bottoms + sorted(fillet_faces)),
        "walls": wall_items,
        "bottomFaces": bottom_items,
        "filletChains": fillets,
        "outline": {"processingTime": 0, "contours": []},  # (empty in every SDK output)
    }


def _pocket(aag, rays, group):
    axes = _axes(aag, rays, group)
    if axes:
        configs = [_configuration(aag, rays, group, a, True) for a in axes]
    else:  # nothing reachable: report it under its best-fitting axis
        configs = [_configuration(aag, rays, group, _axis(aag, group), False)]
    return {"faceIds": sorted(group), "configurations": configs}


def _flat_face(aag, fid):
    length, width = _in_plane_size(aag, fid, face_normal(aag, fid))
    return {"faceId": fid, "area": geom.face_area(aag.face(fid)),
            "maxLength": length, "maxWidth": width}


def _end_milling_face(aag, fid):
    return {**_flat_face(aag, fid), "outerContourLength": _outer_contour(aag.face(fid))[1]}


def _free_flat(aag, rays, fid, chamfer_faces):
    """A free flat as the SDK describes it: its own plane axes (u, v), its
    size along them, its outer contour, and how a tool reaches it."""
    face = aag.face(fid)
    normal = face_normal(aag, fid)
    pos = BRepAdaptor_Surface(face).Plane().Position()
    u, v = gp_Vec(pos.XDirection()), gp_Vec(pos.YDirection())
    u_lo, u_hi = _extent(aag, fid, u)
    v_lo, v_hi = _extent(aag, fid, v)
    outer_area, outer_length = _outer_contour(face)
    side = rays.side_axes(aag, fid, [u, v, u.Reversed(), v.Reversed()])
    return {"faceId": fid, "isChamfer": fid in chamfer_faces,
            "normalAxis": json_dir(normal),
            "endMillingAccessible": rays.reachable(aag, fid, normal),
            "accessibleSideMillingAxes": [json_dir(a) for a in side],
            "area": geom.face_area(face),
            "outerContourArea": outer_area, "outerContourLength": outer_length,
            "uAxis": json_dir(u), "vAxis": json_dir(v),
            "uLength": u_hi - u_lo, "vLength": v_hi - v_lo}


def _shoulder_side(aag, fid):
    return {"normalAxis": json_dir(face_normal(aag, fid)), "faces": [_flat_face(aag, fid)]}


def _wall(aag, rays, fid, axis=None):
    """A face milled with the side of the tool (a pocket wall along axis,
    or an outer cylinder): its length round the tool, its height, its
    curvature where it is curved inwards, how far away the face it looks at
    is, and the axes along the face a tool can come along. With no axis (a
    pocket with no plane or cylinder to take one from) a face that is not
    a cylinder has no height or length."""
    face = aag.face(fid)
    surf = BRepAdaptor_Surface(face)
    area = geom.face_area(face)
    curvature = None
    if aag.kinds[fid] == geom.CYLINDER:
        cyl = surf.Cylinder()
        length = cyl.Radius() * (surf.LastUParameter() - surf.FirstUParameter())
        height = surf.LastVParameter() - surf.FirstVParameter()
        if geom.is_internal(face):
            curvature = 1 / cyl.Radius()
        along = gp_Vec(cyl.Axis().Direction())
        axes = [along, along.Reversed()]
    else:
        lo, hi = _extent(aag, fid, axis) if axis is not None else (0.0, 0.0)
        height = hi - lo
        if aag.kinds[fid] == geom.PLANE:
            across = axis.Crossed(face_normal(aag, fid)) if axis is not None else gp_Vec()
            a_lo, a_hi = _extent(aag, fid, across.Normalized()) if across.Magnitude() > ANG_TOL else (0.0, 0.0)
            length = a_hi - a_lo
            pos = surf.Plane().Position()
            u, v = gp_Vec(pos.XDirection()), gp_Vec(pos.YDirection())
            axes = [u, v, u.Reversed(), v.Reversed()]
        else:  # (a cone or freeform wall: its mean length across)
            length = area / height if height > 0 else 0.0
            axes = []
    # The face it looks at: a ray along the normal from the face's middle
    # (on a plane its centre of area, where that lies on the face).
    u, v = geom.face_mid_uv(face)
    origin, normal = surf.Value(u, v), geom.face_normal_at(face, u, v)
    if aag.kinds[fid] == geom.PLANE:
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        if BRepClass_FaceClassifier(face, props.CentreOfMass(), 1e-6).State() == TopAbs_IN:
            origin = props.CentreOfMass()
    opposite = None if normal is None else rays.distance(origin, normal)
    if opposite is not None and aag.kinds[fid] == geom.PLANE:
        opposite -= OFF_FACE
    return {"faceId": fid, "area": area, "contourLength": length, "maxHeight": height,
            "maxConcaveCurvature": curvature, "oppositeFaceDistance": opposite,
            "accessibleSideMillingAxes": [json_dir(a) for a in rays.side_axes(aag, fid, axes)]}


def _is_step(aag, group):
    """Two planes meeting in a concave edge, with no other concave edge (a
    floor bounded by more walls, even of holes or chamfers, is a pocket)."""
    if len(group) != 2:
        return False
    a, b = sorted(group)
    link = aag.neighbors(a).get(b)
    return (aag.kinds[a] == aag.kinds[b] == geom.PLANE
            and link is not None and link.kind == CONCAVE
            and all(sum(lk.kind == CONCAVE for lk in aag.neighbors(f).values()) == 1 for f in (a, b)))


def _on_inner_loop(aag, fid):
    """Whether the face meets a neighbouring plane on one of that plane's
    inner loops (as a chamfer round a pocket's opening does)."""
    for nb, link in aag.neighbors(fid).items():
        if aag.kinds[nb] != geom.PLANE:
            continue
        outer = []
        exp = TopExp_Explorer(BRepTools.OuterWire_s(aag.face(nb)), TopAbs_EDGE)
        while exp.More():
            outer.append(exp.Current())
            exp.Next()
        if any(not any(aag.edge(e).IsSame(o) for o in outer) for e in link.edges):
            return True
    return False


def _join_blocked_flats(aag, rays, groups, cand, stock, chamfer_faces):
    """Planes with no concave edge that no tool reaches along their normal
    (the facing walls of a narrow slit's mouth) join the pocket next to them,
    and so does a chamfer on their rim whose other faces are stock or that
    pocket. Returns the blocked planes: none of them is a free flat."""
    in_group = {f: g for g in groups for f in g}
    blocked = set()
    for f in sorted(cand - stock - chamfer_faces - set(in_group)):
        if aag.kinds[f] != geom.PLANE or any(link.kind == CONCAVE for link in aag.neighbors(f).values()):
            continue
        if rays.reachable(aag, f, face_normal(aag, f)):
            continue
        blocked.add(f)
        group = next((in_group[nb] for nb in sorted(aag.neighbors(f)) if nb in in_group), None)
        if group is not None:
            group.add(f)
            in_group[f] = group
    for c in sorted(chamfer_faces & (cand - set(in_group))):
        near = [nb for nb in aag.neighbors(c) if nb not in stock]
        if (aag.kinds[c] == geom.PLANE and near and all(nb in in_group for nb in near)
                and len({id(in_group[nb]) for nb in near}) == 1 and any(nb in blocked for nb in near)):
            in_group[near[0]].add(c)
    return blocked


def _runs_along(aag, group, axis):
    """Whether every face of the group runs along the axis: a wall for it, or
    a cone about a parallel axis."""
    return all(_parallel(aag, f, axis) or (aag.kinds[f] == geom.CONE and abs(abs(
        gp_Vec(geom.axis_of(aag.face(f))[1]).Dot(axis)) - 1) < ANG_TOL) for f in group)


def _is_bevel(aag, group):
    """Planes, cylinders and cones joined by smooth edges only that share no
    axis they all run along: a 45-degree bevel round a slot's edge, not a
    pocket. Its planes are milled with the tool's end."""
    if any(aag.kinds[f] not in (geom.PLANE, geom.CYLINDER, geom.CONE) for f in group):
        return False
    if any(link.kind == CONCAVE and nb in group for f in group for nb, link in aag.neighbors(f).items()):
        return False
    axes = list(AXES) + [gp_Vec(geom.axis_of(aag.face(f))[1]) for f in group if aag.kinds[f] != geom.PLANE]
    return not any(_runs_along(aag, group, a) for a in axes)


def _join_across_bores(aag, groups):
    """A lone piece of a bore that a slot or slit runs into joins the pockets
    it meets in convex edges whose faces all run along its axis: bore and
    slot are cut as one. (A bore half that took a slit's blocked wall is no
    longer alone and stays apart, as in a clamp with a relief slot.)"""
    groups = [set(g) for g in groups]
    lone = sorted(f for g in groups if len(g) == 1 for f in g if aag.kinds[f] == geom.CYLINDER)
    for c in lone:
        mine = next(g for g in groups if c in g)
        axis = gp_Vec(geom.axis_of(aag.face(c))[1])
        for nb, link in sorted(aag.neighbors(c).items()):
            other = next((g for g in groups if nb in g), None)
            if link.kind == CONVEX and other is not None and other is not mine and _runs_along(aag, other, axis):
                mine |= other
                groups.remove(other)
    return groups


def recognize(aag, box, exclude, chamfer_faces):
    """Returns (features dict, faces owned by pockets and shoulders).
    `exclude` are faces already owned by holes and turning. A chamfer joins a
    pocket only at a narrow slit's mouth; otherwise it is reported as a free
    flat when planar, unless it rims an opening in a plane."""
    cand = {f for f in aag.ids() if f not in exclude}
    stock = {f for f in cand if aag.kinds[f] == geom.PLANE and _on_box(aag, f, box)}
    groups = _pockets(aag, cand - stock - chamfer_faces)
    rays = Rays(aag)
    blocked = _join_blocked_flats(aag, rays, groups, cand, stock, chamfer_faces)
    groups = _join_across_bores(aag, groups)
    pockets, shoulders, end_milling, owned = [], [], [], set()
    for group in groups:
        owned |= group
        if _is_bevel(aag, group):
            end_milling += [_end_milling_face(aag, f) for f in sorted(group) if aag.kinds[f] == geom.PLANE]
            continue
        if _is_step(aag, group):
            # Two planes in one concave edge: a shoulder when the tool reaches
            # both, end milling of the floor when the wall is blocked.
            reach = [f for f in sorted(group) if rays.reachable(aag, f, face_normal(aag, f))]
            if len(reach) == 2:
                primary, secondary = sorted(group, key=lambda f: -geom.face_area(aag.face(f)))
                shoulders.append({"primary": _shoulder_side(aag, primary),
                                  "secondary": _shoulder_side(aag, secondary)})
                continue
            if len(reach) == 1:
                end_milling.append(_end_milling_face(aag, reach[0]))
                continue
        pockets.append(_pocket(aag, rays, group))

    free_flat, side = [], []
    for f in sorted(cand - owned - blocked):
        if f in chamfer_faces and _on_inner_loop(aag, f):
            continue
        if aag.kinds[f] == geom.PLANE and not any(
                link.kind == CONCAVE for link in aag.neighbors(f).values()):
            free_flat.append(_free_flat(aag, rays, f, chamfer_faces))
        elif aag.kinds[f] == geom.CYLINDER and not geom.is_internal(aag.face(f)):
            side.append(_wall(aag, rays, f))
    return {
        "prismaticMilling": pockets,
        "freeFlat": free_flat,
        "sideMilling": side,
        "endMilling": end_milling,
        "shoulders": shoulders,
    }, owned


def recognize_shafts(aag):
    """Shafts of a milled body: its outer cylinders that go all the way round
    (bosses, the rim of a disk), one per face, as the SDK lists them."""
    out = []
    for fid in aag.ids():
        face = aag.face(fid)
        if aag.kinds[fid] != geom.CYLINDER or geom.is_internal(face) or geom.u_span(face) < FULL_TURN:
            continue
        surf = BRepAdaptor_Surface(face)
        axis = surf.Cylinder().Axis().Direction()
        out.append({"faceIds": [fid], "diameter": 2 * surf.Cylinder().Radius(),
                    "length": surf.LastVParameter() - surf.FirstVParameter(),
                    "axis": [axis.X(), axis.Y(), axis.Z()]})
    return out
