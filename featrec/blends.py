"""Fillet and chamfer chain recognition."""
import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_Torus

from . import geom
from .aag import CONVEX, SMOOTH

HALF_TURN_TOL = math.radians(2.0)
CHAMFER_MIN_ANGLE = math.radians(1.0)
CHAMFER_MAX_ANGLE = math.radians(89.0)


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


def _rails(aag, fid):
    """The two neighbors sharing the longest boundary with the face."""
    by_length = sorted(aag.neighbors(fid).items(),
                       key=lambda kv: -sum(geom.edge_length(aag.edge(e)) for e in kv[1].edges))
    return by_length[:2]


def recognize_chamfers(aag, exclude):
    """A chamfer is a plane or partial cone whose two longest boundaries
    both meet their neighbors at a sharp convex angle."""
    chamfers = {}
    for fid in aag.ids():
        if fid in exclude or aag.kinds[fid] not in (geom.PLANE, geom.CONE):
            continue
        # Full-turn cones are turned features, not milled chamfers.
        if aag.kinds[fid] == geom.CONE and geom.u_span(aag.face(fid)) >= 2 * math.pi - HALF_TURN_TOL:
            continue
        rails = _rails(aag, fid)
        if len(rails) < 2 or not all(
                l.kind == CONVEX and CHAMFER_MIN_ANGLE <= l.angle <= CHAMFER_MAX_ANGLE for _, l in rails):
            continue
        width, length = _chamfer_size(aag.face(fid))
        chamfers[fid] = {"width": width, "length": length}
    out = [{"faceIds": [f], "maxWidth": c["width"], "totalLength": c["length"]}
           for f, c in chamfers.items()]
    return out, set(chamfers)
