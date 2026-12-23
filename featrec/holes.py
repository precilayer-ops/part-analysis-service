"""Hole recognition: coaxial internal cylinders/cones, split into bores,
counterbores and countersinks, ordered from the hole entrance."""
import math

from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRep import BRep_Tool
from OCP.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Vec

from . import geom
from .aag import CONVEX

FULL_TURN_TOL = math.radians(2.0)
RADIUS_TOL = 1e-3


EDGE_SAMPLES = 16


def _vertices(face):
    pts = []
    exp = TopExp_Explorer(face, TopAbs_VERTEX)
    while exp.More():
        pts.append(BRep_Tool.Pnt_s(TopoDS.Vertex_s(exp.Current())))
        exp.Next()
    return pts


def _boundary_points(face):
    """Points sampled along the face's real (trimmed) boundary edges."""
    pts = []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        curve = BRepAdaptor_Curve(TopoDS.Edge_s(exp.Current()))
        t0, t1 = curve.FirstParameter(), curve.LastParameter()
        pts += [curve.Value(t0 + (t1 - t0) * i / EDGE_SAMPLES) for i in range(EDGE_SAMPLES + 1)]
        exp.Next()
    return pts


def _axial_range(face, loc, direction):
    return geom.axial_range(_boundary_points(face), loc, direction)


def _cone_diameters(face, loc, direction):
    """Min/max diameter of a cone face, measured on its boundary."""
    dv = gp_Vec(direction)
    radii = []
    for p in _boundary_points(face):
        r = gp_Vec(loc, p)
        radii.append(r.Subtracted(dv.Multiplied(r.Dot(dv))).Magnitude())
    return 2 * min(radii), 2 * max(radii)


def _candidates(aag, exclude):
    out = {}
    for fid in aag.ids():
        if fid not in exclude and aag.kinds[fid] in (geom.CYLINDER, geom.CONE):
            face = aag.face(fid)
            if geom.is_internal(face):
                out[fid] = geom.axis_of(face)
    return out


def _group(aag, cands):
    """Connected components of coaxial candidate faces. Steps connect through
    planar rings bounded only by candidates (counterbore floors)."""
    def reachable(f):
        for nb in aag.neighbors(f):
            if nb in cands:
                yield nb
            elif aag.kinds[nb] == geom.PLANE and all(x in cands for x in aag.neighbors(nb)):
                yield from (x for x in aag.neighbors(nb) if x != f)

    seen, groups = set(), []
    for start in cands:
        if start in seen:
            continue
        comp, stack = [], [start]
        seen.add(start)
        while stack:
            f = stack.pop()
            comp.append(f)
            for nb in reachable(f):
                if nb not in seen and geom.collinear(cands[start], cands[nb]):
                    seen.add(nb)
                    stack.append(nb)
        groups.append(comp)
    return groups


def _closes_full_turn(aag, comp, cands):
    """A hole wall must go all the way round its axis (excludes slots and fillets)."""
    by_radius = {}
    for f in comp:
        if aag.kinds[f] == geom.CYLINDER:
            key = round(cands[f][2] / RADIUS_TOL)
            by_radius[key] = by_radius.get(key, 0) + geom.u_span(aag.face(f))
    return any(span >= 2 * math.pi - FULL_TURN_TOL for span in by_radius.values())


def _closing_planes(aag, comp, direction):
    """Planar faces bounded only by the hole (flat bottoms, counterbore floors)."""
    planes = set()
    for f in comp:
        for nb in aag.neighbors(f):
            if aag.kinds[nb] != geom.PLANE or nb in planes:
                continue
            if not all(x in comp for x in aag.neighbors(nb)):
                continue
            n = geom.normal_at_point(aag.face(nb), _vertices(aag.face(nb))[0])
            if n is not None and n.IsParallel(gp_Vec(direction), math.radians(1)):
                planes.add(nb)
    return planes


def recognize(aag, exclude=frozenset()):
    cands = _candidates(aag, exclude)
    holes, used = [], set()
    for comp in _group(aag, cands):
        if not _closes_full_turn(aag, comp, cands):
            continue
        loc, direction, _ = cands[comp[0]]
        faces = set(comp) | _closing_planes(aag, comp, direction)

        ranges = {f: _axial_range(aag.face(f), loc, direction) for f in faces}
        lo = min(r[0] for r in ranges.values())
        hi = max(r[1] for r in ranges.values())

        # The entrance is the axial end where hole faces meet outer faces convexly.
        dv = gp_Vec(direction)

        def touches_outside(at):
            for f in comp:
                for nb, link in aag.neighbors(f).items():
                    if nb in faces or link.kind != CONVEX:
                        continue
                    for eid in link.edges:
                        p, _ = geom.edge_mid(aag.edge(eid))
                        if abs(gp_Vec(loc, p).Dot(dv) - at) < 1e-3:
                            return True
            return False

        open_lo, open_hi = touches_outside(lo), touches_outside(hi)
        entrance = lo if open_lo or not open_hi else hi
        open_ends = [at for at, is_open in ((lo, open_lo), (hi, open_hi)) if is_open]

        def at_end(f, ends):
            return any(abs(r - at) < 1e-3 for r in ranges[f] for at in ends)

        # Countersinks are cones at an open end; a cone closing the far end
        # of a blind hole is the drill tip and does not count towards depth.
        countersinks, tips = [], set()
        for f in comp:
            if aag.kinds[f] != geom.CONE:
                continue
            d_min, d_max = _cone_diameters(aag.face(f), loc, direction)
            if at_end(f, open_ends) and d_max - d_min >= 2 * RADIUS_TOL:
                semi = BRepAdaptor_Surface(aag.face(f)).Cone().SemiAngle()
                countersinks.append({"diameter": d_max,
                                     "depth": ranges[f][1] - ranges[f][0],
                                     "angle": math.degrees(2 * abs(semi))})
            elif d_min < 2 * RADIUS_TOL and not at_end(f, open_ends):
                tips.add(f)
        depth_lo = min(ranges[f][0] for f in faces if f not in tips)
        depth_hi = max(ranges[f][1] for f in faces if f not in tips)

        # Merge coaxial cylinders of the same radius into segments.
        segments = {}
        for f in comp:
            if aag.kinds[f] != geom.CYLINDER:
                continue
            key = round(cands[f][2] / RADIUS_TOL)
            seg = segments.setdefault(key, {"diameter": 2 * cands[f][2], "lo": 1e300, "hi": -1e300})
            seg["lo"] = min(seg["lo"], ranges[f][0])
            seg["hi"] = max(seg["hi"], ranges[f][1])
        segs = sorted(segments.values(),
                      key=lambda s: min(abs(s["lo"] - entrance), abs(s["hi"] - entrance)))
        min_d = min(s["diameter"] for s in segs)
        bores, counterbores = [], []
        for s in segs:
            item = {"diameter": s["diameter"], "depth": s["hi"] - s["lo"]}
            (bores if s["diameter"] - min_d < 2 * RADIUS_TOL else counterbores).append(item)

        holes.append({
            "faceIds": sorted(faces),
            "fullyRecognized": True,
            "totalDepth": depth_hi - depth_lo,
            "through": open_lo and open_hi,
            "bores": bores,
            "counterbores": counterbores,
            "countersinks": countersinks,
            "threads": [],
        })
        used |= faces
    return holes, used
