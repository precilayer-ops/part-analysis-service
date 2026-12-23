"""Fillet and chamfer chain recognition."""
import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Line, GeomAbs_Sphere, GeomAbs_Torus

from . import geom
from .aag import CONVEX, SMOOTH

HALF_TURN_TOL = math.radians(2.0)
CHAMFER_MIN_ANGLE = math.radians(1.0)
CHAMFER_MAX_ANGLE = math.radians(89.0)
RAIL_RATIO = 1.1  # a chamfer's rails share clearly more boundary than its other sides
PARALLEL_TOL = math.radians(0.5)
SQUARE_TOL = math.radians(1.0)
SHALLOW = math.radians(30.0)


def _blend_radius_and_length(face):
    surf = BRepAdaptor_Surface(face)
    kind = surf.GetType()
    if kind == GeomAbs_Cylinder:
        return surf.Cylinder().Radius(), surf.LastVParameter() - surf.FirstVParameter()
    if kind == GeomAbs_Torus:
        t = surf.Torus()
        return t.MinorRadius(), t.MajorRadius() * (surf.LastUParameter() - surf.FirstUParameter())
    if kind == GeomAbs_Sphere:
        return surf.Sphere().Radius(), 0.0
    return None, 0.0


def recognize_fillets(aag, exclude):
    blends = {}
    for fid in aag.ids():
        if fid in exclude or aag.kinds[fid] not in (geom.CYLINDER, geom.TORUS, geom.SPHERE):
            continue
        face = aag.face(fid)
        links = aag.neighbors(fid)
        smooth = [nb for nb, l in links.items() if l.kind == SMOOTH]
        if aag.kinds[fid] == geom.CYLINDER:
            # A fillet spans less than half a turn and is tangent to two supports.
            if geom.u_span(face) >= math.pi - HALF_TURN_TOL or len(smooth) < 2:
                continue
            # A concave corner whose ends only meet cap faces convexly runs the
            # full height of a pocket wall: a milled wall corner, not a fillet.
            if geom.is_internal(face) and all(
                    l.kind == CONVEX for l in links.values() if l.kind != SMOOTH):
                continue
        elif not smooth:
            continue
        radius, length = _blend_radius_and_length(face)
        if radius is None:
            continue
        # Convex (round) when material is inside the blend's curvature.
        convex = not geom.is_internal(face) if aag.kinds[fid] == geom.CYLINDER else None
        blends[fid] = {"radius": radius, "length": length, "convex": convex}

    # The reference output reports every blend face as its own chain.
    out = [{"faceIds": [f], "radius": b["radius"], "totalLength": b["length"],
            "convex": b["convex"]} for f, b in blends.items()]
    return out, set(blends)


def _spring_links(aag, fid):
    """Neighbors joined by a sharp convex edge at a chamfer-like angle."""
    return [(nb, l) for nb, l in aag.neighbors(fid).items()
            if l.kind == CONVEX and CHAMFER_MIN_ANGLE <= l.angle <= CHAMFER_MAX_ANGLE]


def _chamfer_size(face):
    """(width, length): length is the longest boundary edge, width the
    farthest the face's boundary gets from that edge's curve."""
    edges = []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        edges.append(TopoDS.Edge_s(exp.Current()))
        exp.Next()
    main = max(edges, key=geom.edge_length)
    curve = BRep_Tool.Curve_s(main, 0.0, 0.0)
    width = 0.0
    for e in edges:
        c = BRepAdaptor_Curve(e)
        t0, t1 = c.FirstParameter(), c.LastParameter()
        for i in range(9):
            proj = GeomAPI_ProjectPointOnCurve(c.Value(t0 + (t1 - t0) * i / 8), curve)
            if proj.NbPoints():
                width = max(width, proj.LowerDistance())
    return width, geom.edge_length(main)


def _shared(aag, link):
    return sum(geom.edge_length(aag.edge(e)) for e in link.edges)


def _rails(aag, fid):
    """The two neighbors sharing the longest boundary with the face."""
    return sorted(aag.neighbors(fid).items(), key=lambda kv: -_shared(aag, kv[1]))[:2]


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


def _parallel_rails(aag, fid):
    """For a plane bevelling a square corner unevenly (say 80 and 10
    degrees), whose longest sides may meet other faces: the two neighbors
    joined along parallel straight edges at sharp convex angles adding up to
    90 degrees, one of them shallow (the longest such pair), or None. (Even
    45-degree pairs on the short ends are sides of chamfered outlines.)"""
    sharp = [(nb, l, _line_direction(aag, l)) for nb, l in aag.neighbors(fid).items() if _sharp(l)]
    pairs = [((a, la), (b, lb)) for i, (a, la, da) in enumerate(sharp) for b, lb, db in sharp[i + 1:]
             if da is not None and db is not None and da.IsParallel(db, PARALLEL_TOL)
             and abs(la.angle + lb.angle - math.pi / 2) < SQUARE_TOL
             and min(la.angle, lb.angle) < SHALLOW]
    # A bevel runs along its rails, not across the face's ends.
    length = _chamfer_size(aag.face(fid))[1]
    pairs = [p for p in pairs if max(_shared(aag, l) for _, l in p) >= length / 2]
    if not pairs:
        return None
    return max(pairs, key=lambda p: _shared(aag, p[0][1]) + _shared(aag, p[1][1]))


def recognize_chamfers(aag, exclude):
    """A chamfer is a plane or partial cone whose two longest boundaries
    both meet their neighbors at a sharp convex angle, and that is not
    itself one of the two faces a narrower chamfer bevels (in a run of
    faces all at chamfer angles, such as an octagon, the narrow ones are
    the chamfers)."""
    candidates = {}
    for fid in aag.ids():
        if fid in exclude or aag.kinds[fid] not in (geom.PLANE, geom.CONE):
            continue
        # Full-turn cones are turned features, not milled chamfers.
        if aag.kinds[fid] == geom.CONE and geom.u_span(aag.face(fid)) >= 2 * math.pi - HALF_TURN_TOL:
            continue
        rails = _rails(aag, fid)
        if len(rails) >= 2 and all(_sharp(l) for _, l in rails):
            width, length = _chamfer_size(aag.face(fid))
        else:
            rails = _parallel_rails(aag, fid) if aag.kinds[fid] == geom.PLANE else None
            if rails is None:
                continue
            (_, la), (_, lb) = rails
            line = BRepAdaptor_Curve(aag.edge(la.edges[0])).Line()
            width = line.Distance(BRepAdaptor_Curve(aag.edge(lb.edges[0])).Value(0.0))
            length = max(_shared(aag, la), _shared(aag, lb))
        # A corner patch between chamfers (all sides alike) bevels nothing.
        others = [_shared(aag, l) for nb, l in aag.neighbors(fid).items() if nb not in dict(rails)]
        bevels = not others or min(_shared(aag, l) for _, l in rails) > RAIL_RATIO * max(others)
        candidates[fid] = {"width": width, "length": length,
                           "rails": [nb for nb, _ in rails] if bevels else []}
    chamfers, bevelled = {}, set()
    for fid, c in sorted(candidates.items(), key=lambda kv: (kv[1]["width"], kv[0])):
        if fid not in bevelled:
            chamfers[fid] = c
            bevelled.update(c["rails"])
    out = [{"faceIds": [f], "maxWidth": c["width"], "totalLength": c["length"]}
           for f, c in chamfers.items()]
    return out, set(chamfers)
