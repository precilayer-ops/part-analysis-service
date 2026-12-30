"""Fillet and chamfer chain recognition."""
import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Vec
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Cylinder, GeomAbs_Line, GeomAbs_Sphere, GeomAbs_Torus

from . import geom
from .aag import CONCAVE, CONVEX, SMOOTH

HALF_TURN_TOL = math.radians(2.0)
CHAMFER_MIN_ANGLE = math.radians(1.0)
CHAMFER_MAX_ANGLE = math.radians(89.0)
RAIL_RATIO = 1.1  # a chamfer's rails share clearly more boundary than its other sides
PARALLEL_TOL = math.radians(0.5)
SQUARE_TOL = math.radians(1.0)
EVEN_TOL = math.radians(1.0)  # rail angles this close bevel evenly
SQUAT = 1.5  # a convex bevel of a square corner shorter than this many widths is a flat, not a chamfer
# A strip turning less than this at both rails is a facet of a curve (a
# wall made of flat strips: the SDK takes them as walls of the pocket they
# bound). In the reference data such strips turn up to 5.7 degrees, real
# chamfers 22.5 and more.
FACET = math.radians(8.0)
SHALLOW = math.radians(30.0)
FLARE_MIN = math.radians(5.0)  # a flare turns out at least this much (a drafted wall less)
# A bevel turning less than this at a rail is a flat (in the reference data
# such flats turn up to 5 degrees, chamfers 5.7 and more).
BEVEL_MIN = math.radians(5.5)
QUARTER_TOL = math.radians(1.0)
# A corner lies on a chamfer's far side within this distance (mm).
ON_TOL = 1e-4


def _blend_shape(face):
    """(radius, length along the blend, arc angle across it, the arc's
    (u, v) ends, None for a spherical corner patch) of a blend face; radius
    None when it is not one."""
    surf = BRepAdaptor_Surface(face)
    kind = surf.GetType()
    u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
    v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
    if kind == GeomAbs_Cylinder:
        vm = (v0 + v1) / 2
        return surf.Cylinder().Radius(), v1 - v0, u1 - u0, ((u0, vm), (u1, vm))
    if kind == GeomAbs_Torus:
        t, um = surf.Torus(), (u0 + u1) / 2
        return t.MinorRadius(), t.MajorRadius() * (u1 - u0), v1 - v0, ((um, v0), (um, v1))
    if kind == GeomAbs_Sphere:
        return surf.Sphere().Radius(), 0.0, math.pi / 2, None
    return None, 0.0, 0.0, ()


def corner_patch(aag, fid):
    """For a freeform face where fillets meet (a corner patch, rolled with
    the same ball as a round it runs into): (radius, whether it is an outer
    round); None for any other face."""
    if aag.kinds[fid] != geom.FREEFORM:
        return None
    smooth = [nb for nb, l in aag.neighbors(fid).items() if l.kind == SMOOTH]
    if len(smooth) < 2:
        return None
    for radius in sorted({geom.axis_of(aag.face(nb))[2] for nb in smooth if aag.kinds[nb] == geom.CYLINDER}):
        way = geom.rolled(aag.face(fid), radius)
        if way is not None:
            return radius, way == "out"
    return None


def outer_corner(aag, fid):
    """Whether the face is a corner patch of outer rounds: a fillet of its
    own, not part of a pocket (one between two inside corners is the
    pocket's)."""
    patch = corner_patch(aag, fid)
    return patch is not None and patch[1] and sum(
        l.kind == SMOOTH and aag.kinds[nb] == geom.CYLINDER and geom.is_internal(aag.face(nb))
        for nb, l in aag.neighbors(fid).items()) < 2


def _patch_record(fid, patch):
    # (the SDK gives a freeform patch no length)
    return {"faceIds": [fid], "totalLength": 0.0, "radius": patch[0], "convex": patch[1], "contourLength": 0.0}


def convex(face):
    """A round (material inside the blend's curvature), not a concave fillet."""
    surf = BRepAdaptor_Surface(face)
    kind = surf.GetType()
    if kind == GeomAbs_Cylinder:
        return not geom.is_internal(face)
    u, v = geom.face_mid_uv(face)
    p, n = surf.Value(u, v), geom.face_normal_at(face, u, v)
    if kind == GeomAbs_Sphere:
        centre = surf.Sphere().Location()
    else:  # torus: the centre of the minor circle through p
        t = surf.Torus()
        axis = gp_Vec(t.Axis().Direction())
        radial = gp_Vec(t.Location(), p)
        radial.Subtract(axis.Multiplied(radial.Dot(axis)))
        centre = t.Location().Translated(radial.Normalized().Multiplied(t.MajorRadius()))
    return gp_Vec(centre, p).Dot(gp_Vec(n.XYZ())) > 0


def _fillet_approaches(aag, fid, arc, ends):
    """The directions the fillet faces at the ends of its arc (at the
    corners of a spherical corner patch), written by the SDK for quarter
    turns only: the normal of the plane it runs into there, if any (exact),
    else its own."""
    if abs(arc - math.pi / 2) > QUARTER_TOL:
        return None
    face = aag.face(fid)
    if ends is None:
        normals = [geom.normal_at_point(face, BRep_Tool.Pnt_s(TopoDS.Vertex_s(v)))
                   for v in _vertices(face)]
    else:
        normals = [geom.face_normal_at(face, u, v) for u, v in ends]
    planes = [geom.face_normal_at(aag.face(nb), *geom.face_mid_uv(aag.face(nb)))
              for nb, l in aag.neighbors(fid).items()
              if l.kind == SMOOTH and aag.kinds[nb] == geom.PLANE]
    out = []
    for n in normals:
        n = next((m for m in planes if m.IsParallel(n, PARALLEL_TOL) and m.Dot(n) > 0), n)
        out.append({"angle": None, "axis": [float(f"{v:.6g}") for v in n.Coord()]})
    return out


def _vertices(face):
    seen = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(face, TopAbs_VERTEX, seen)
    return [seen.FindKey(i) for i in range(1, seen.Extent() + 1)]


def is_edge_round(aag, fid):
    """Whether a cylinder rounds an edge: less than half a turn, tangent to
    two supports."""
    return (geom.u_span(aag.face(fid)) < math.pi - HALF_TURN_TOL
            and sum(l.kind == SMOOTH for l in aag.neighbors(fid).values()) >= 2)


def _is_round_end(aag, fid):
    """Whether an outer cylinder rounds off the end of a bar: half a turn or
    more between two planes it runs smoothly into."""
    face = aag.face(fid)
    return (not geom.is_internal(face) and geom.u_span(face) >= math.pi - HALF_TURN_TOL
            and sum(l.kind == SMOOTH and aag.kinds[nb] == geom.PLANE for nb, l in aag.neighbors(fid).items()) == 2)


def recognize_fillets(aag, exclude):
    blends = {}
    for fid in aag.ids():
        if fid not in exclude and (patch := corner_patch(aag, fid)) is not None:
            blends[fid] = _patch_record(fid, patch)
        if fid in exclude or aag.kinds[fid] not in (geom.CYLINDER, geom.TORUS, geom.SPHERE):
            continue
        face = aag.face(fid)
        links = aag.neighbors(fid)
        smooth = [nb for nb, l in links.items() if l.kind == SMOOTH]
        if aag.kinds[fid] == geom.SPHERE and all(aag.kinds[nb] == geom.SPHERE for nb in smooth):
            continue  # a ball standing on a face, not a blend
        if aag.kinds[fid] == geom.CYLINDER:
            if not is_edge_round(aag, fid) and not _is_round_end(aag, fid):
                continue
            # A concave corner whose ends only meet cap faces convexly runs the
            # full height of a pocket wall: a milled wall corner, not a fillet.
            if geom.is_internal(face) and all(
                    l.kind == CONVEX for l in links.values() if l.kind != SMOOTH):
                continue
        elif not smooth:
            continue
        radius, length, arc, ends = _blend_shape(face)
        if radius is None:
            continue
        blend = _fillet_record(fid, face, radius, length, arc, ends)
        approaches = _fillet_approaches(aag, fid, arc, ends)
        if approaches is not None:
            blend["approaches"] = approaches
        blends[fid] = blend
    # The reference output reports every blend face as its own chain.
    return list(blends.values()), set(blends)


def fillet(aag, fid):
    """A blend face as a fillet chain of its own (None if the face is not a
    cylinder, torus or sphere blend, or a freeform corner patch)."""
    patch = corner_patch(aag, fid)
    if patch is not None:
        return _patch_record(fid, patch)
    if aag.kinds[fid] not in (geom.CYLINDER, geom.TORUS, geom.SPHERE):
        return None
    face = aag.face(fid)
    radius, length, arc, ends = _blend_shape(face)
    return None if radius is None else _fillet_record(fid, face, radius, length, arc, ends)


def _fillet_record(fid, face, radius, length, arc, ends):
    return {"faceIds": [fid], "totalLength": length, "radius": radius, "convex": convex(face),
            "contourLength": 0.0 if ends is None else radius * arc}  # (a sphere: none)


def _chamfer_size(face):
    """(width, length): length is the longest boundary edge. The width is
    measured across the chamfer's ends, as the SDK does: the far side is the
    line (or circle) of the longest edge parallel to that edge, and the width
    is the shorter of the distances from its two ends to the nearest corner
    of the boundary on the far side."""
    edges, corners = [], []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        e = TopoDS.Edge_s(exp.Current())
        c = BRepAdaptor_Curve(e)
        edges.append(e)
        corners += [c.Value(c.FirstParameter()), c.Value(c.LastParameter())]
        exp.Next()
    main = max(edges, key=geom.edge_length)
    far = [e for e in edges if not e.IsSame(main) and _parallel(e, main)]
    c = BRepAdaptor_Curve(main)
    ends = (c.Value(c.FirstParameter()), c.Value(c.LastParameter()))
    if not far:
        return 0.0, geom.edge_length(main)
    curve = BRep_Tool.Curve_s(max(far, key=geom.edge_length), 0.0, 0.0)
    on_far = [p for p in corners if _distance(p, curve) < ON_TOL]
    return min(min(p.Distance(q) for q in on_far) for p in ends), geom.edge_length(main)


def _distance(p, curve):
    """Distance from a point to a curve (infinite when it cannot be projected)."""
    proj = GeomAPI_ProjectPointOnCurve(p, curve)
    return proj.LowerDistance() if proj.NbPoints() else math.inf


def _parallel(e1, e2):
    """Two lines with the same direction, or two circles with the same axis."""
    c1, c2 = BRepAdaptor_Curve(e1), BRepAdaptor_Curve(e2)
    if c1.GetType() == c2.GetType() == GeomAbs_Line:
        return c1.Line().Direction().IsParallel(c2.Line().Direction(), PARALLEL_TOL)
    if c1.GetType() == c2.GetType() == GeomAbs_Circle:
        return c1.Circle().Axis().IsParallel(c2.Circle().Axis(), PARALLEL_TOL)
    return False


def _shared(aag, link):
    return sum(geom.edge_length(aag.edge(e)) for e in link.edges)


def _rails(aag, fid, chained=()):
    """The two neighbors sharing the longest boundary with the face, leaving
    out the chained ones."""
    links = [(nb, l) for nb, l in aag.neighbors(fid).items() if nb not in chained]
    return sorted(links, key=lambda kv: -_shared(aag, kv[1]))[:2]


def _sharp(link):
    return link.kind == CONVEX and CHAMFER_MIN_ANGLE <= link.angle <= CHAMFER_MAX_ANGLE


def _line_direction(aag, link):
    """Direction of the single straight edge of a link, else None."""
    if len(link.edges) != 1:
        return None
    curve = BRepAdaptor_Curve(aag.edge(link.edges[0]))
    if curve.GetType() != GeomAbs_Line:
        return None
    return curve.Line().Direction()


def _parallel_rails(aag, fid, along=True):
    """For a plane bevelling a square corner unevenly (say 80 and 10
    degrees), whose longest sides may meet other faces: the two neighbors
    joined along parallel straight edges at sharp convex angles adding up to
    90 degrees, one of them shallow (the longest such pair), or None. (Even
    45-degree pairs on the short ends are sides of chamfered outlines.)
    along: the pair must run along the face, not across its ends."""
    sharp = [(nb, l, _line_direction(aag, l)) for nb, l in aag.neighbors(fid).items() if _sharp(l)]
    pairs = [((a, la), (b, lb)) for i, (a, la, da) in enumerate(sharp) for b, lb, db in sharp[i + 1:]
             if da is not None and db is not None and da.IsParallel(db, PARALLEL_TOL)
             and abs(la.angle + lb.angle - math.pi / 2) < SQUARE_TOL
             and min(la.angle, lb.angle) < SHALLOW]
    # A bevel runs along its rails, not across the face's ends.
    length = _chamfer_size(aag.face(fid))[1]
    pairs = [p for p in pairs if not along or max(_shared(aag, l) for _, l in p) >= length / 2]
    if not pairs:
        return None
    return max(pairs, key=lambda p: _shared(aag, p[0][1]) + _shared(aag, p[1][1]))


def _ramp(aag, fid, rails):
    """Whether the plane steps down from one face to a parallel one: one rail
    meets it at a convex edge and the other at a concave edge of the same
    chamfer angle. (A bevel running smoothly on round the end of a slot is a
    band round the cut, not a ramp.)"""
    if aag.kinds[fid] != geom.PLANE or len(rails) < 2 or any(aag.kinds[nb] != geom.PLANE for nb, _ in rails):
        return False
    if any(l.kind == SMOOTH for l in aag.neighbors(fid).values()):
        return False
    (_, a), (_, b) = rails
    return ({a.kind, b.kind} == {CONVEX, CONCAVE} and abs(a.angle - b.angle) < EVEN_TOL
            and all(CHAMFER_MIN_ANGLE <= l.angle <= CHAMFER_MAX_ANGLE for l in (a, b)))


def is_flare(aag, fid):
    """Whether the face is a drafted wall flaring out where a cut opens
    (see _flare_rails)."""
    return _flare_rails(aag, fid) is not None


def _flare_rails(aag, fid):
    """For a drafted wall flaring out where a cut opens (a plane bevelling a
    square corner unevenly that stands in the cut, meeting a face in a
    concave edge): its rails, else None."""
    if aag.kinds[fid] != geom.PLANE or not any(l.kind == CONCAVE for l in aag.neighbors(fid).values()):
        return None
    rails = _parallel_rails(aag, fid, along=False)
    if rails is None or min(l.angle for _, l in rails) < FLARE_MIN:
        return None
    return rails


def _candidate(aag, fid, chained=()):
    """The face's size and rails as a chamfer, or None if it is none."""
    rails, uneven = _rails(aag, fid, chained), False
    if len(rails) == 2 and all(l.kind == CONVEX and l.angle < FACET for _, l in rails):
        return None
    if not (len(rails) == 2 and all(_sharp(l) for _, l in rails)) and not _ramp(aag, fid, rails):
        flare = _flare_rails(aag, fid)
        if flare is not None:
            # As the SDK takes it: an unsized chamfer, or a wall of the cut
            # (no chamfer) when a round at the cut's floor runs into it.
            if any(aag.kinds[nb] == geom.CYLINDER for nb in aag.neighbors(fid)):
                return None
            width, length = _chamfer_size(aag.face(fid))
            return {"width": width, "length": length, "rails": [], "sized": False,
                    "sides": [nb for nb, _ in flare]}
        rails = _parallel_rails(aag, fid) if aag.kinds[fid] == geom.PLANE else None
        if rails is None:
            return None
        uneven = True
    width, length = _chamfer_size(aag.face(fid))
    a, b = (l.angle for _, l in rails)
    flat = min(a, b) < BEVEL_MIN or length < SQUAT * width and (
        abs(a - b) < EVEN_TOL or abs(a + b - math.pi / 2) < SQUARE_TOL and _flare_rails(aag, fid) is None)
    if flat and all(l.kind == CONVEX for _, l in rails):
        return None
    # A corner patch between chamfers (all sides alike) bevels nothing.
    others = [_shared(aag, l) for nb, l in aag.neighbors(fid).items() if nb not in dict(rails)]
    bevels = not others or min(_shared(aag, l) for _, l in rails) > RAIL_RATIO * max(others)
    return {"width": width, "length": length, "rails": [nb for nb, _ in rails] if bevels else [],
            "sized": bevels or uneven, "sides": [nb for nb, _ in rails]}


def inside_bevel(aag, fid):
    """The two planes whose square inside corner a smaller plane bevels at 45
    degrees (as a chamfer running down into a notch leaves), else None."""
    if aag.kinds[fid] != geom.PLANE:
        return None
    rails = _rails(aag, fid)
    if len(rails) == 2 and all(aag.kinds[nb] == geom.PLANE and l.kind == CONCAVE
                               and abs(l.angle - math.pi / 4) < EVEN_TOL
                               and geom.face_area(aag.face(nb)) > geom.face_area(aag.face(fid)) for nb, l in rails):
        return [nb for nb, _ in rails]
    return None


def _mitre(aag, fid, chamfers):
    """Whether the plane is the corner where three or more chamfers end: at
    most one of its neighbours is something else, and none bevels it."""
    links = aag.neighbors(fid)
    near = [chamfers[nb]["sides"] for nb in links if nb in chamfers]
    return (aag.kinds[fid] == geom.PLANE and len(near) >= 3 and len(links) - len(near) <= 1
            and not any(fid in sides for sides in near))


def recognize_chamfers(aag, exclude, stock):
    """A chamfer is a plane, partial cone or outer cone whose two longest boundaries
    both meet their neighbors at a sharp convex angle (or a plane stepping
    down between two parallel faces at one such angle), and that is not
    itself one of the two faces a narrower chamfer bevels (in a run of
    faces all at chamfer angles, such as an octagon, the narrow ones are
    the chamfers). A stock face (on the bounding box) running into a round
    side is the flat a round was cut to, not a chamfer. The bevel of an inside
    corner, and the corner where three chamfers meet, are chamfers too."""
    faces = [f for f in aag.ids() if f not in exclude and (aag.kinds[f] == geom.PLANE or (
        # A full-turn inner cone is a bore's, not a milled chamfer.
        aag.kinds[f] == geom.CONE and (geom.u_span(aag.face(f)) < 2 * math.pi - HALF_TURN_TOL
                                       or not geom.is_internal(aag.face(f)))))]
    candidates = {f: c for f in faces if (c := _candidate(aag, f)) is not None}
    for f in faces:
        # A chain of chamfers going on round a corner into a face cut short
        # (its longest side the smooth edge to the chain): that edge is no rail.
        chained = {nb for nb, l in aag.neighbors(f).items() if l.kind == SMOOTH and nb in candidates}
        if f not in candidates and chained and (c := _candidate(aag, f, chained)) is not None:
            candidates[f] = c
    candidates = {f: c for f, c in candidates.items()
                  if f not in stock or all(aag.kinds[nb] == geom.PLANE for nb in c["sides"])}
    chamfers, bevelled = {}, set()
    # (a face not measured across, such as the flat end of a boss, goes by its mean width)
    for fid, c in sorted(candidates.items(), key=lambda kv: (
            kv[1]["width"] or geom.face_area(aag.face(kv[0])) / kv[1]["length"], kv[0])):
        if fid not in bevelled:
            chamfers[fid] = c
            bevelled.update(c["rails"])
    for f in faces:
        if f not in chamfers and (sides := inside_bevel(aag, f)):
            chamfers[f] = {"width": 0.0, "sized": False, "sides": sides}
    for f in [f for f in faces if f not in chamfers and _mitre(aag, f, chamfers)]:
        chamfers[f] = {"width": 0.0, "sized": False, "sides": []}
    out = []
    for f, c in chamfers.items():
        if aag.kinds[f] == geom.CONE and len(aag.neighbors(f)) > 4:
            continue  # a bevel round a bore whose rim slots cut up: the SDK lists it as nothing
        if c["sized"] and c["width"] > 0:
            links = aag.neighbors(f)
            order = _wire_order(aag, f)
            rails = sorted(c["sides"], key=lambda nb: min(order.get(e, len(order)) for e in links[nb].edges))
            out.append({"faceIds": [f], "totalLength": c["length"], "maxWidth": c["width"],
                        "approaches": [_approach(aag, nb, links[nb]) for nb in rails]})
        else:
            # A corner patch, or a bevel with no side parallel to its
            # longest edge: the SDK gives it no size.
            out.append({"faceIds": [f], "totalLength": None, "maxWidth": None})
    # Listed as the SDK does: touching chamfers together, each group by its
    # lowest face id.
    reported, group = {c["faceIds"][0] for c in out}, {}
    for f in sorted(reported):
        stack = [f]
        while stack:
            g = stack.pop()
            if g not in group:
                group[g] = f
                stack += [nb for nb in aag.neighbors(g) if nb in reported]
    return sorted(out, key=lambda c: (group[c["faceIds"][0]], c["faceIds"][0])), set(chamfers)


def only_in_chain(aag, fid, chamfer_faces):
    """Whether the chamfer runs on smoothly into another chamfer and either
    turns an inside corner there (an inner cone) or meets its two rails at
    different angles (a drafted side running round an outline, or a sliver
    of a chain cut short): the SDK lists no such chamfer as a free flat."""
    chained = {nb for nb, l in aag.neighbors(fid).items() if l.kind == SMOOTH and nb in chamfer_faces}
    if not chained:
        return False
    if any(aag.kinds[nb] == geom.CONE and geom.is_internal(aag.face(nb)) for nb in chained):
        return True
    rails = _rails(aag, fid, chained)
    if len(rails) < 2 or not all(_sharp(l) for _, l in rails):
        rails = _parallel_rails(aag, fid) or rails
    return len(rails) == 2 and abs(rails[0][1].angle - rails[1][1].angle) > EVEN_TOL


def _wire_order(aag, fid):
    """{edge id: position} of the face's edges, in the face's own order."""
    order = {}
    exp = TopExp_Explorer(aag.face(fid), TopAbs_EDGE)
    while exp.More():
        order.setdefault(aag.edge_map.FindIndex(exp.Current()), len(order))
        exp.Next()
    return order


def _approach(aag, nb, link):
    """How a tool reaches a chamfer from one of its rails: along the rail's
    normal (none for a curved rail), at the chamfer's angle to that axis
    (to half a degree, and axes to 6 digits, as the SDK writes them)."""
    axis = None
    if aag.kinds[nb] == geom.PLANE:
        n = geom.normal_at_point(aag.face(nb), geom.edge_mid(aag.edge(link.edges[0]))[0])
        axis = [float(f"{v:.6g}") for v in n.Coord()]
    return {"angle": round((90.0 - math.degrees(link.angle)) * 2) / 2, "axis": axis}
