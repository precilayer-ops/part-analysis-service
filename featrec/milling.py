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
- side milling: the remaining outside (convex) cylinders and freeform walls
  running along one of the part's axes.
"""
import math
from collections import OrderedDict

import numpy as np
from OCP.Bnd import Bnd_Box, Bnd_Box2d
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepTools import BRepTools
from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
from OCP.ElSLib import ElSLib
from OCP.GProp import GProp_GProps
from OCP.IntCurvesFace import IntCurvesFace_Intersector
from OCP.TopAbs import TopAbs_EDGE, TopAbs_IN, TopAbs_OUT, TopAbs_VERTEX, TopAbs_WIRE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt2d, gp_Vec

from . import blends, geom
from .aag import CONCAVE, CONVEX, SMOOTH

ANG_TOL = 1e-3  # rad
BOX_TOL = 1e-3  # mm
AXES = (gp_Vec(1, 0, 0), gp_Vec(0, 1, 0), gp_Vec(0, 0, 1))
BEVEL = (math.radians(30), math.radians(60))  # concave edge angles that do not join a pocket
BLUNT = 2  # a flat more than this many times wider than a cut's end wall is no bevel of it
STUB = 10  # an end wall this many times shorter than the other is a stub, no wall to chamfer
TANGENT = math.radians(3.0)  # an edge this nearly flat grows a pocket as a smooth one does
REACH_GRID = 3  # sample points per face side for the reachability test
REACH_GRID_MAX = 27  # finer grids (x3) are tried while no point lands inside the face
REACH_START = 1e-3  # mm: rays start this far off the face
RAY_BOX_GAP = 1e-3  # mm: face boxes are enlarged by this before the ray test
MANY_OPENINGS = 20  # on a plane: see _plane_inside
RAY_CACHE = 2000  # face intersectors (and plane classifiers) kept between rays
FULL_TURN = 2 * math.pi - math.radians(2.0)
OFF_FACE = 0.05  # mm: the SDK's side access rays (and a plane's opposite face) start this far off the face


class Rays:
    """Tests whether a tool can reach a face straight along a direction.

    A ray is tested only against the faces whose bounding box it crosses;
    their intersectors are built on demand and at most RAY_CACHE are kept,
    so memory does not grow with the size of the part. A plane is met where
    the ray crosses its support inside the face: that point is classified
    in 2D, which on a plane with many holes is far quicker than the general
    intersector (the same answer, up to rounding)."""

    def __init__(self, aag):
        self.aag = aag
        lo, hi = [], []
        self.planes = {}
        self.freeform = {fid for fid in aag.ids() if aag.kinds[fid] == geom.FREEFORM}
        for fid in aag.ids():
            if aag.kinds[fid] == geom.PLANE:
                self.planes[fid] = BRepAdaptor_Surface(aag.face(fid)).Plane()
            box = Bnd_Box()
            BRepBndLib.Add_s(aag.face(fid), box, False)
            box.Enlarge(RAY_BOX_GAP)
            x0, y0, z0, x1, y1, z1 = box.Get()
            lo.append((x0, y0, z0))
            hi.append((x1, y1, z1))
        # (one row per axis: the slab test runs an axis at a time)
        self.lo, self.hi = np.array(lo).T.copy(), np.array(hi).T.copy()
        self.cache = OrderedDict()

    def _cached(self, key, make):
        value = self.cache.pop(key, None)
        if value is None:
            value = make()
            if len(self.cache) >= RAY_CACHE:
                self.cache.popitem(last=False)
        self.cache[key] = value
        return value

    def _meets(self, fid, line):
        """The distances along the ray at which it meets the face."""
        plane = self.planes.get(fid)
        direction = line.Direction()
        if plane is not None:
            along = direction.Dot(plane.Axis().Direction())
            if abs(along) > 1e-12:  # (a ray along the plane goes to the intersector)
                t = gp_Vec(line.Location(), plane.Location()).Dot(gp_Vec(plane.Axis().Direction())) / along
                if t < REACH_START:
                    return []
                inside = self._cached(("in", fid), lambda: _plane_inside(self.aag.face(fid)))
                u, v = ElSLib.Parameters_s(plane, line.Location().Translated(gp_Vec(direction).Multiplied(t)))
                return [t] if inside(gp_Pnt2d(u, v)) else []
        isect = self._cached(fid, lambda: IntCurvesFace_Intersector(self.aag.face(fid), 1e-6))
        isect.Perform(line, REACH_START, 1e9)
        return [isect.WParameter(k) for k in range(1, isect.NbPnt() + 1)]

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

    def blocked(self, p, direction):
        """True when the ray from p along the direction meets the part."""
        line, fids, _ = self._crossed(p, direction)
        # (the freeform faces last: a ray against one takes a hundred times longer)
        return any(self._meets(fid, line) for fid in sorted(fids, key=self.freeform.__contains__))

    def distance(self, p, direction):
        """How far the ray from p along the direction goes before it meets
        the part (None: it never does)."""
        line, fids, enter = self._crossed(p, direction)
        best = None
        for fid, t in zip(fids, enter):
            if best is not None and t > best:  # (no face is met before its box)
                break
            for w in self._meets(fid, line):
                if best is None or w < best:
                    best = w
        return best

    def reachable(self, aag, fid, direction):
        """True when at least half of the sample points inside the face see
        open space along the direction (nothing of the part in the way)."""
        points = [p for _, _, p in _sample_points(aag.face(fid))]
        free = blocked = 0
        for p in points:  # stop as soon as the majority is known
            if self.blocked(p, direction):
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
        return [a for a in axes if points and not any(self.blocked(p, a) for p in points)]


def _plane_inside(face):
    """A test for points (u, v) on a plane face: True inside it and on its
    boundary. On a plane with MANY_OPENINGS the general classifier takes
    milliseconds a point: there only the openings whose box holds the point
    are looked at."""
    outer = BRepTools.OuterWire_s(face)
    openings = []
    exp = TopExp_Explorer(face, TopAbs_WIRE)
    while exp.More():
        if not exp.Current().IsSame(outer):
            openings.append(TopoDS.Wire_s(exp.Current()))
        exp.Next()
    if len(openings) < MANY_OPENINGS:
        whole = BRepTopAdaptor_FClass2d(face, 1e-6)
        return lambda p: whole.Perform(p) != TopAbs_OUT

    def filled(wire):
        return BRepTopAdaptor_FClass2d(BRepBuilderAPI_MakeFace(BRep_Tool.Surface_s(face), wire).Face(), 1e-6)

    boxes = np.empty((len(openings), 4))
    for k, wire in enumerate(openings):
        box = Bnd_Box2d()
        BRepTools.AddUVBounds_s(face, wire, box)
        boxes[k] = box.Get()
    outline, cut = filled(outer), {}

    def inside(p):
        if outline.Perform(p) == TopAbs_OUT:
            return False
        u, v = p.X(), p.Y()
        for k in np.nonzero((boxes[:, 0] <= u) & (boxes[:, 1] <= v) & (u <= boxes[:, 2]) & (v <= boxes[:, 3]))[0]:
            if k not in cut:
                cut[k] = filled(openings[k])
            if cut[k].Perform(p) == TopAbs_IN:
                return False
        return True

    return inside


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


def on_box(aag, fid, box):
    """True for a plane lying on a side of the bounding box (raw stock face)."""
    pl = BRepAdaptor_Surface(aag.face(fid)).Plane()
    d, o = pl.Axis().Direction(), pl.Location()
    for i, (c, dc) in enumerate(((o.X(), d.X()), (o.Y(), d.Y()), (o.Z(), d.Z()))):
        if abs(abs(dc) - 1) < ANG_TOL:
            return abs(c - box[i]) < BOX_TOL or abs(c - box[i + 3]) < BOX_TOL
    return False


def _inside_curved(aag, fid):
    if aag.kinds[fid] == geom.FREEFORM:
        sweep = aag.sweep(fid)
        return sweep is not None and sweep[1] is not None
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
    (or nearly flat) edge joins a face to the group only next to a face that
    is concave or curved inwards: corner blends and the walls they round off
    join, outer rounds between free flats do not. Planes meeting nearly flat
    (facets of one faceted wall) always join, and so do two whose inside
    corner a chamfer bevels."""
    across = {}
    for c in aag.ids():
        a, b = blends.inside_bevel(aag, c) or (None, None)
        if a in cand and b in cand:
            across.setdefault(a, set()).add(b)
            across.setdefault(b, set()).add(a)
    seeds = {f for f in cand if f in across or _inside_curved(aag, f) or any(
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
            stack += across.get(f, ())
            for nb, link in aag.neighbors(f).items():
                if nb not in cand or nb in group:
                    continue
                if _joins(link) or (link.angle < TANGENT and (
                        _blends_in(aag, seeds, f, nb) or aag.kinds[f] == aag.kinds[nb] == geom.PLANE)):
                    stack.append(nb)
        seen |= group
        groups.append(group)
    return groups


def _extent(aag, fid, axis):
    """Min and max of the face's boundary projected on an axis."""
    ts = [gp_Vec(p.X(), p.Y(), p.Z()).Dot(axis) for p in geom.boundary_points(aag.face(fid))]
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
    options = [a for a in options if _principal(a)]
    return max(options, key=fits) if options else None


def _principal(axis):
    """Whether the direction is one of the part's axes (pockets are machined
    only along x, y or z)."""
    return max(abs(axis.X()), abs(axis.Y()), abs(axis.Z())) > 1 - ANG_TOL


def _parallel(aag, fid, axis):
    """True when the face runs along the axis (a wall for that axis)."""
    if aag.kinds[fid] == geom.PLANE:
        return abs(face_normal(aag, fid).Dot(axis)) < ANG_TOL
    if aag.kinds[fid] == geom.CYLINDER:
        return abs(abs(gp_Vec(geom.axis_of(aag.face(fid))[1]).Dot(axis)) - 1) < ANG_TOL
    if aag.kinds[fid] == geom.FREEFORM:
        sweep = aag.sweep(fid)
        return sweep is not None and abs(abs(sweep[0].Dot(axis)) - 1) < ANG_TOL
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


def _cut_floor(aag, group, fid):
    """Whether a floor in a cut through the part counts: the bottom of a
    channel (walls on both sides) or of a step with a sharp inner corner,
    not of a step rounded into its wall."""
    walls = [f for f in group if aag.kinds[f] == geom.PLANE and _parallel(aag, f, face_normal(aag, fid))]
    links = aag.neighbors(fid)
    return len(walls) >= 2 or any(f in links and links[f].kind == CONCAVE for f in walls)


def _axes(aag, rays, group):
    """Tool axes (of the part's x, y and z) the pocket is machined along.
    Floors (planes joined to the rest by concave or smooth edges, reachable
    along their normal) are taken largest first, each only if it adds faces
    no earlier axis covers; a cut through the part is added last, again only
    if it covers something new."""
    floors = sorted((f for f in group if aag.kinds[f] == geom.PLANE and any(
        link.kind in (CONCAVE, SMOOTH) and nb in group for nb, link in aag.neighbors(f).items())),
        key=lambda f: -geom.face_area(aag.face(f)))
    floors = [f for f in floors if _principal(face_normal(aag, f)) and rays.reachable(aag, f, face_normal(aag, f))]
    through = _through_axis(aag, group)
    if through is not None and not _principal(through):
        through = None
    if through is not None and not _open_along(aag, rays, group, through) and _open_along(
            aag, rays, group, through.Reversed()):
        through = through.Reversed()  # a cut open at one end only is machined from that end
    if through is not None:
        floors = [f for f in floors if _cut_floor(aag, group, f)]
    options = [face_normal(aag, f) for f in floors] + ([through] if through is not None else [])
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


def _shoulder_side(aag, faces, along):
    """One side of a shoulder: its normal, and its faces measured along the
    shoulder's inner edge and across it."""
    normal = face_normal(aag, faces[0])
    across = normal.Crossed(along).Normalized()
    items = []
    for f in faces:
        (lo, hi), (lo2, hi2) = _extent(aag, f, along), _extent(aag, f, across)
        items.append({"faceId": f, "area": geom.face_area(aag.face(f)), "maxLength": hi - lo, "maxWidth": hi2 - lo2})
    return {"normalAxis": json_dir(normal), "faces": items}


def _shoulder(aag, sides, link):
    """A step of two sides meeting in the link's edge, the larger one first."""
    primary, secondary = sorted(sides, key=lambda side: -sum(geom.face_area(aag.face(f)) for f in side))
    c = BRepAdaptor_Curve(aag.edge(link.edges[0]))
    along = gp_Vec(c.Value(c.FirstParameter()), c.Value(c.LastParameter())).Normalized()
    return {"primary": _shoulder_side(aag, primary, along),
            "secondary": _shoulder_side(aag, secondary, along)}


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
            sweep = aag.sweep(fid) if aag.kinds[fid] == geom.FREEFORM else None
            axes = [] if sweep is None else [sweep[0], sweep[0].Reversed()]
            curvature = None if sweep is None else sweep[1]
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


def _coplanar(aag, a, b):
    pa, pb = (BRepAdaptor_Surface(aag.face(f)).Plane() for f in (a, b))
    offset = gp_Vec(pa.Location(), pb.Location()).Dot(face_normal(aag, a))
    return face_normal(aag, a).Dot(face_normal(aag, b)) > 1 - ANG_TOL and abs(offset) < BOX_TOL


def _step_sides(aag, group):
    """The two sides of a step, each the faces of one plane (a wall cut
    through by holes is several), every concave edge running between them;
    None for any other group (a floor bounded by more walls, even of holes
    or chamfers, is a pocket)."""
    if any(aag.kinds[f] != geom.PLANE for f in group):
        return None
    sides = []
    for f in sorted(group):
        side = next((s for s in sides if _coplanar(aag, s[0], f)), None)
        if side is None:
            sides.append([f])
        else:
            side.append(f)
    if len(sides) != 2:
        return None
    for side, other in (sides, sides[::-1]):
        for f in side:
            inside = [nb for nb, link in aag.neighbors(f).items() if link.kind == CONCAVE]
            if not inside or any(nb not in other for nb in inside):
                return None
    return sides


def _on_inner_loop(aag, fid):
    """Whether the face meets a neighbouring plane on one of that plane's
    inner loops (as a chamfer round a pocket's opening does)."""
    for nb, link in aag.neighbors(fid).items():
        if aag.kinds[nb] != geom.PLANE:
            continue
        if not set(link.edges) <= aag.outline(nb):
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
    if any(aag.kinds[f] == geom.PLANE and _principal(face_normal(aag, f)) for f in group):
        return False  # a floor rounded into its walls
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


def _join_smooth(aag, groups):
    """Pockets that run into each other smoothly (an outer round turning
    into the next wall of one outline) are one."""
    root = list(range(len(groups)))

    def find(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i

    index = {f: i for i, g in enumerate(groups) for f in g}
    for i, g in enumerate(groups):
        for f in sorted(g):
            for nb, link in aag.neighbors(f).items():
                if nb in index and link.angle < TANGENT and link.kind != CONCAVE:
                    root[find(index[nb])] = find(i)
    merged = {}
    for i, g in enumerate(groups):
        merged.setdefault(find(i), set()).update(g)
    return list(merged.values())


def _closed_walls(aag, group):
    """The walls (and floor) of each recess in the group closed all round: a
    floor and the walls standing on its whole outline, or the walls of an
    opening through a plane."""
    for f in sorted(group):
        links = aag.neighbors(f)
        walls = {nb for nb, l in links.items() if aag.outline(f) & set(l.edges)}
        if aag.kinds[f] == geom.PLANE and walls and all(links[w].kind == CONCAVE for w in walls):
            yield walls | {f}
    for p in sorted({nb for f in group for nb in aag.neighbors(f)} - group):
        links = aag.neighbors(p)
        for loop in aag.openings(p) if aag.kinds[p] == geom.PLANE else ():
            walls = {nb for nb, l in links.items() if loop & set(l.edges)}
            if walls <= group and all(links[w].kind == CONVEX for w in walls):
                yield walls


def _part_recesses(aag, groups):
    """A closed recess that only runs smoothly into the rest of its pocket (a
    wall of it going on as a wall of a larger pocket above) is a pocket of
    its own."""
    out = []
    for group in groups:
        for recess in list(_closed_walls(aag, group)):
            rest = group - recess
            if recess < group and any(
                    _joins(l) and nb in rest for f in rest for nb, l in aag.neighbors(f).items()) and not any(
                    l.kind == CONCAVE and nb in rest for f in recess for nb, l in aag.neighbors(f).items()):
                out.append(recess)
                group = rest
        out.append(group)
    return out


def _cross_rounds(aag, rays, groups):
    """Outer rounds of a pocket lying across every axis it is machined along
    (rounding the edge of its rim): fillets, not pocket faces."""
    out = set()
    for group in groups:
        rounds = [f for f in group if aag.kinds[f] == geom.CYLINDER and not geom.is_internal(aag.face(f))]
        if not rounds:
            continue
        axes = _axes(aag, rays, group)
        out |= {f for f in rounds if axes and all(
            abs(gp_Vec(geom.axis_of(aag.face(f))[1]).Dot(a)) < ANG_TOL for a in axes)}
    return out


def _rim_rounds(aag, group, pocket, free):
    """Outer rounds a pocket's faces run smoothly into, along one of its
    axes, smooth all round (ending in blends, not at the part's faces): the
    SDK cuts them with the pocket."""
    axes = [gp_Vec(*c["axis"]) for c in pocket["configurations"] if c["axis"] is not None]
    out = set()
    for c in sorted({nb for f in group for nb in aag.neighbors(f)} & free):
        if aag.kinds[c] != geom.CYLINDER or geom.is_internal(aag.face(c)):
            continue
        links = aag.neighbors(c)
        if all(l.kind == SMOOTH for l in links.values()) and any(nb in group for nb in links) and any(
                _parallel(aag, c, a) for a in axes):
            out.add(c)
    return out


def _outer_rounds(aag, faces):
    return {f for f in faces if aag.kinds[f] == geom.CYLINDER and not geom.is_internal(aag.face(f))}


def _join_wall_rounds(aag, groups, cand):
    """Outer rounds between pocket walls are cut like the walls: a round
    from one wall to another, ending at a face, joins their pocket (two
    pockets become one when together they are one cut through the part, else
    the first takes it); a run of rounds from wall to wall (the tip of a
    tooth between two slots) is a pocket of its own."""
    walls = {f: g for g in groups if not _is_bevel(aag, g) and _step_sides(aag, g) is None for f in g}
    rounds = _outer_rounds(aag, cand - set().union(*groups))
    groups, seen = list(groups), set()
    for start in sorted(rounds):
        if start in seen:
            continue
        run, stack, smooth, ends = set(), [start], set(), False
        while stack:
            f = stack.pop()
            if f in run:
                continue
            run.add(f)
            links = aag.neighbors(f)
            smooth |= {nb for nb, link in links.items() if link.kind == SMOOTH
                       and aag.kinds[nb] in (geom.PLANE, geom.CYLINDER)}
            ends |= any(link.kind == CONVEX for link in links.values())
            stack += smooth & rounds - run
        seen |= run
        sides = smooth - run
        if len(sides) < 2 or not ends or not sides <= walls.keys():
            continue
        if len(run) == 1:
            joined = sorted((g for g in groups if g & sides), key=min)
            if _through_axis(aag, run.union(*joined)) is None:
                joined = joined[:1]
            groups = [g for g in groups if g not in joined] + [run.union(*joined)]
        else:
            groups.append(run)
    return groups


def _open_rim_rounds(aag, group, free):
    """Outer rounds that the walls of a cut through the part run into, on to
    a flat outside it, when the rounding carries on round the corners and the
    cut is open at the side: the SDK cuts them with the pocket. (Round a
    closed opening they are fillets.) Returns the rounds that run along the
    cut, and {wall: rounds along its rim}."""
    along, rims = set(), {}
    axis = _through_axis(aag, group)
    if axis is None:
        return along, rims
    for c in sorted(_outer_rounds(aag, {nb for f in group for nb in aag.neighbors(f)} & free)):
        smooth = {nb for nb, link in aag.neighbors(c).items() if link.kind == SMOOTH}
        if not any(aag.kinds[nb] == geom.PLANE for nb in smooth & free) or not any(
                aag.kinds[nb] in (geom.TORUS, geom.SPHERE) for nb in smooth) or _on_inner_loop(aag, c):
            continue
        for wall in sorted(smooth & group):
            if _parallel(aag, c, axis):
                along.add(c)
            else:
                rims.setdefault(wall, []).append(c)
    return along, rims


def _turned_edge_rounds(aag, group, turned, free, grouped):
    """Outer rounds (or runs of them) between a pocket's wall and a turned
    surface, the broken edge of a slot in a shaft: cut with the pocket."""
    rounds = {f for f in free if aag.kinds[f] == geom.CYLINDER and not geom.is_internal(aag.face(f))}
    out = set()
    for start in sorted({nb for f in group for nb in aag.neighbors(f)} & rounds):
        run, stack, smooth = set(), [start], set()
        while stack:
            f = stack.pop()
            if f not in run:
                run.add(f)
                smooth |= {nb for nb, link in aag.neighbors(f).items() if link.kind == SMOOTH}
                stack += smooth & rounds - run
        around = {nb for f in run for nb in aag.neighbors(f)} - run
        if smooth & group and smooth & turned and around <= grouped | turned:
            out |= run
    return out


def _blunt_bevel(aag, fid):
    """The width of a plane bevelling a square corner evenly between two
    planes, or a plane and an inside arc (whether long enough for a chamfer
    or not); None for any other."""
    rails = [link for nb, link in aag.neighbors(fid).items() if link.kind == CONVEX
             and (aag.kinds[nb] == geom.PLANE or _inside_curved(aag, nb))
             and abs(link.angle - math.pi / 4) < blends.EVEN_TOL]
    if aag.kinds[fid] != geom.PLANE or len(rails) != 2:
        return None
    return geom.face_area(aag.face(fid)) / max(
        sum(geom.edge_length(aag.edge(e)) for e in link.edges) for link in rails)


def _profile_edges(aag, group, pocket, stock, free, chamfer_faces, grouped):
    """Faces a profile cut through the part (one axis, walls only) takes in
    from its rim, cut with its walls: chamfers running along its axis at its
    mouth, beside the shorter of its two end walls (or either when they
    match), flats bevelling the corner there too short to be chamfers, and
    outer rounds along it that one of its walls runs smoothly
    into, every other side of them on the stock or a pocket."""
    configs = pocket["configurations"]
    if len(configs) != 1 or configs[0]["bottomFaces"] or configs[0]["axis"] is None:
        return set()
    axis = gp_Vec(*configs[0]["axis"])
    # The end walls (where the walls go on into faces outside the cut), by length.
    ends = {w["faceId"]: w["contourLength"] for w in configs[0]["walls"] if any(
        nb not in group and _parallel(aag, nb, axis) for nb in aag.neighbors(w["faceId"]))}
    out = set()
    for c in sorted({nb for f in group for nb in aag.neighbors(f)} & free):
        links = aag.neighbors(c)
        if not _parallel(aag, c, axis) or blends.inside_bevel(aag, c):
            continue
        width = 0.0 if c in chamfer_faces and aag.kinds[c] == geom.PLANE else _blunt_bevel(aag, c)
        if width is not None:
            if any(f in links and width < BLUNT * length and all(
                    length < other + BOX_TOL and other < STUB * length for g, other in ends.items() if g != f)
                   for f, length in ends.items()):
                out.add(c)
        elif (aag.kinds[c] == geom.CYLINDER and not geom.is_internal(aag.face(c))
              and all(nb in grouped or nb in stock for nb in links)
              and any(nb in group and link.kind == SMOOTH for nb, link in links.items())):
            out.add(c)
    return out


def recognize(aag, box, exclude, chamfer_faces, turning_axis=None):
    """Returns (features dict, faces owned by pockets and shoulders).
    `exclude` are faces already owned by holes and turning; `turning_axis`
    is the main turning axis of a turned body. A chamfer joins a
    pocket at a narrow slit's mouth or along a profile cut through the part
    (see _profile_edges); otherwise it is reported as a free
    flat when planar, unless it rims an opening in a plane or bevels unevenly
    in a chain."""
    # A convex corner blend (a torus or patch rounding an outer corner) is a fillet,
    # never a pocket face, so it does not join the pockets it touches.
    cand = {f for f in aag.ids() if f not in exclude
            and not (aag.kinds[f] == geom.TORUS and blends.convex(aag.face(f))) and not blends.outer_corner(aag, f)}
    stock = {f for f in cand if aag.kinds[f] == geom.PLANE and on_box(aag, f, box)}
    rays = Rays(aag)

    def grouping(faces):
        groups = _pockets(aag, faces - stock - chamfer_faces)
        blocked = _join_blocked_flats(aag, rays, groups, faces, stock, chamfer_faces)
        groups = _join_across_bores(aag, groups)
        return _join_smooth(aag, groups), blocked

    groups, blocked = grouping(cand)
    rim_fillets = _cross_rounds(aag, rays, groups)
    if rim_fillets:
        # Without them the pockets they joined fall apart.
        cand -= rim_fillets
        groups, blocked = grouping(cand)
    groups = _part_recesses(aag, _join_wall_rounds(aag, groups, cand))
    grouped = set().union(*groups)
    free = cand - stock - grouped
    pockets, shoulders, end_milling, side_walls, owned = [], [], [], [], set()
    for group in groups:
        owned |= group
        if _is_bevel(aag, group):
            end_milling += [_end_milling_face(aag, f) for f in sorted(group) if aag.kinds[f] == geom.PLANE]
            continue
        sides = _step_sides(aag, group)
        if sides is not None:
            # A step: a shoulder when the tool reaches both sides, end milling
            # of the floor when the wall is blocked (unless the floor faces
            # along the turning axis: it is faced on the lathe).
            reach = [side for side in sides if all(rays.reachable(aag, f, face_normal(aag, f)) for f in side)]
            if len(reach) == 2:
                shoulders.append(_shoulder(aag, sides, next(
                    aag.neighbors(p)[q] for p in sides[0] for q in sides[1] if q in aag.neighbors(p))))
                continue
            if len(reach) == 1:
                floor = reach[0]
                if turning_axis is None or abs(abs(face_normal(aag, floor[0]).Dot(gp_Vec(*turning_axis))) - 1) > ANG_TOL:
                    end_milling += [_end_milling_face(aag, f) for f in floor]
                continue
        pocket = _pocket(aag, rays, group)
        loose = group - {f for c in pocket["configurations"] for f in c["faceIds"]}
        if loose:
            # Faces no axis machines (a floor tilted off the part's axes)
            # leave the pocket: end milled when planar.
            group -= loose
            end_milling += [_end_milling_face(aag, f) for f in sorted(loose) if aag.kinds[f] == geom.PLANE]
            pocket = _pocket(aag, rays, group)
        taken = _profile_edges(aag, group, pocket, stock, free, chamfer_faces, grouped)
        taken |= _rim_rounds(aag, group, pocket, free)
        along, rims = _open_rim_rounds(aag, group, free | stock)
        taken |= along
        if turning_axis is not None:
            taken |= _turned_edge_rounds(aag, group, exclude, free, grouped)
        if taken:
            group |= taken
            owned |= taken
            free -= taken
            pocket = _pocket(aag, rays, group)
        for wall, rounds in rims.items():
            # Each wall's rim is machined along it.
            axis = gp_Vec(geom.axis_of(aag.face(rounds[0]))[1])
            pocket["configurations"].append(_configuration(aag, rays, {wall, *rounds}, axis, True))
            pocket["faceIds"] = sorted({*pocket["faceIds"], *rounds})
            owned |= set(rounds)
            free -= set(rounds)
        if len(group) == 1 and aag.kinds[next(iter(group))] in (geom.CYLINDER, geom.FREEFORM) and not any(
                c["bottomFaces"] for c in pocket["configurations"]):
            # A lone curved wall with no floor (a half hole through the side):
            # milled with the side of a tool, not a pocket.
            axis = pocket["configurations"][0]["axis"]
            side_walls.append(_wall(aag, rays, next(iter(group)), axis and gp_Vec(*axis)))
            continue
        pockets.append(pocket)

    free_flat, side = [], []
    for f in sorted(cand - owned - blocked):
        if f in chamfer_faces and (_on_inner_loop(aag, f) or blends.only_in_chain(aag, f, chamfer_faces)):
            continue
        concave = {nb: link for nb, link in aag.neighbors(f).items() if link.kind == CONCAVE}
        if aag.kinds[f] == geom.PLANE and not concave:
            free_flat.append(_free_flat(aag, rays, f, chamfer_faces))
        elif aag.kinds[f] == geom.PLANE and f not in chamfer_faces and (
                not any(_joins(l) for l in concave.values())
                or concave.keys() <= chamfer_faces and blends.is_flare(aag, f)):
            # Met inside only by bevels (the foot of a ramp), or a flare met
            # inside only by chamfers: no pocket, but milled with the end of a tool.
            end_milling.append(_end_milling_face(aag, f))
        elif aag.kinds[f] == geom.PLANE and f not in chamfer_faces and len(concave) == 1 and (
                concave.keys() <= chamfer_faces) and all(
                abs(l.angle - math.pi / 2) < ANG_TOL for l in concave.values()):
            # The square end of a chamfer that stops short: a step with it.
            chamfer, link = next(iter(concave.items()))
            shoulders.append(_shoulder(aag, [[chamfer], [f]], link))
        elif aag.kinds[f] == geom.CYLINDER and not geom.is_internal(aag.face(f)):
            wall = _wall(aag, rays, f)
            # A rounded edge no tool can run along from end to end is a fillet only.
            if len(wall["accessibleSideMillingAxes"]) == 2 or not blends.is_edge_round(aag, f):
                side.append(wall)
        elif aag.kinds[f] == geom.FREEFORM and not concave and any(_parallel(aag, f, a) for a in AXES):
            side.append(_wall(aag, rays, f, next(a for a in AXES if _parallel(aag, f, a))))
    return {
        "prismaticMilling": pockets,
        "freeFlat": free_flat,
        "sideMilling": sorted(side + side_walls, key=lambda w: w["faceId"]),
        "endMilling": end_milling,
        "shoulders": shoulders,
    }, owned


def beyond_axes(aag, pocket):
    """Whether the pocket has a freeform face that is no wall along one of
    its axes (a corner patch included): more than 2.5-axis milling."""
    axes = [gp_Vec(*c["axis"]) for c in pocket["configurations"] if c["axis"] is not None]
    return any(aag.kinds[f] == geom.FREEFORM and not any(_parallel(aag, f, a) for a in axes)
               for f in pocket["faceIds"])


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
