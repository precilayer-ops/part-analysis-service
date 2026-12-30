"""Hole recognition: coaxial internal cylinders/cones, split into bores,
counterbores and countersinks, ordered from the hole entrance. An outer cone
going all the way round that touches them (a floor sloping the other way, the
rim of a thin washer) belongs to the hole."""
import math

from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRep import BRep_Tool
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Ellipse, GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Vec

from . import geom
from .aag import CONCAVE, CONVEX, SMOOTH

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


def _edge_points(edge, spline_ends=False):
    """Points along an edge; with spline_ends only the ends of an edge that
    is not a line, circle or ellipse."""
    curve = BRepAdaptor_Curve(edge)
    t0, t1 = curve.FirstParameter(), curve.LastParameter()
    analytic = curve.GetType() in (GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse)
    k = EDGE_SAMPLES if analytic or not spline_ends else 1
    return [curve.Value(t0 + (t1 - t0) * i / k) for i in range(k + 1)]


def _boundary_points(face, spline_ends=False):
    """Points sampled along the face's real (trimmed) boundary edges."""
    pts = []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        pts += _edge_points(TopoDS.Edge_s(exp.Current()), spline_ends)
        exp.Next()
    return pts


def _axial_range(face, loc, direction):
    """Axial extent of a hole face. A cylinder wall is measured as the SDK
    does: where it meets a curved face along a B-spline edge, from that
    edge's ends (the rim's corners), not from its lowest point."""
    return geom.axial_range(_boundary_points(face, geom.surface_kind(face) == geom.CYLINDER),
                            loc, direction)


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
            internal = geom.is_internal(face)
            if internal and not _breaks_into_next(aag, fid) or not internal and (
                    aag.kinds[fid] == geom.CONE and geom.u_span(face) >= 2 * math.pi - FULL_TURN_TOL):
                out[fid] = geom.axis_of(face)
    return out


def _breaks_into_next(aag, fid):
    """A counterbore wall that breaks into the one beside it over a floor
    they share: the two are one pocket."""
    if aag.kinds[fid] != geom.CYLINDER:
        return False
    links = aag.neighbors(fid)
    floors = {nb for nb, l in links.items() if l.kind == CONCAVE and aag.kinds[nb] == geom.PLANE}
    axis = geom.axis_of(aag.face(fid))
    return any(
        l.kind == CONVEX and aag.kinds[nb] == geom.CYLINDER and geom.is_internal(aag.face(nb))
        and geom.axis_of(aag.face(nb))[1].IsParallel(axis[1], RADIUS_TOL)
        and any(f in floors and k.kind == CONCAVE for f, k in aag.neighbors(nb).items())
        for nb, l in links.items())


def _across(aag, fid, cands):
    """The candidate cylinders of the same radius met by a cylinder this one
    runs into: the same hole going on across a crossing bore or groove."""
    if aag.kinds[fid] != geom.CYLINDER:
        return set()
    return {x for nb in aag.neighbors(fid) if aag.kinds[nb] == geom.CYLINDER
            for x in aag.neighbors(nb) if x != fid and x in cands and aag.kinds[x] == geom.CYLINDER
            and abs(cands[x][2] - cands[fid][2]) < RADIUS_TOL}


def _group(aag, cands):
    """Connected components of coaxial candidate faces. Steps connect through
    planar rings bounded only by hole walls (counterbore floors: met
    concavely from the wider side and convexly from the narrower one)."""
    walls = {f for f in cands if geom.is_internal(aag.face(f))}

    def reachable(f):
        for nb, link in aag.neighbors(f).items():
            if nb in cands:
                yield nb
            elif f in walls and aag.kinds[nb] == geom.PLANE and aag.neighbors(nb).keys() <= walls:
                yield from (x for x, l in aag.neighbors(nb).items()
                            if x != f and CONVEX in (link.kind, l.kind))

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
    """A hole wall, cylinder or cone, must go all the way round its axis
    (excludes slots and fillets). A cone blending into other faces is the
    drafted wall of a pocket."""
    spans = {}
    for f in comp:
        face = aag.face(f)
        if not geom.is_internal(face):
            continue
        if aag.kinds[f] == geom.CYLINDER:
            key = round(cands[f][2] / RADIUS_TOL)
        elif any(l.kind == SMOOTH and nb not in comp for nb, l in aag.neighbors(f).items()):
            continue
        else:  # (the pieces of one cone share its tip)
            tip = BRepAdaptor_Surface(face).Cone().Apex()
            key = tuple(round(c / RADIUS_TOL) for c in tip.Coord())
        spans[key] = spans.get(key, 0) + geom.u_span(face)
    return any(span >= 2 * math.pi - FULL_TURN_TOL for span in spans.values())


def _join_across(aag, groups, cands):
    """Holes with coaxial bores of one radius on either side of a bore or
    groove crossing them are one hole."""
    out = []
    for group in groups:
        near = {x for f in group for x in _across(aag, f, cands) if geom.collinear(cands[f], cands[x])}
        parts = [g for g in out if near & set(g)]
        out = [g for g in out if g not in parts] + [sum(parts, group)]
    return out


def _touching(aag, faces):
    """The faces in groups that touch each other."""
    groups = []
    for f in faces:
        near = [g for g in groups if g & aag.neighbors(f).keys()]
        groups = [g for g in groups if g not in near] + [{f}.union(*near)]
    return groups


def _radius(p, loc, dv):
    r = gp_Vec(loc, p)
    return r.Subtracted(dv.Multiplied(r.Dot(dv))).Magnitude()


def _floors(aag, comp, loc, direction, radii):
    """Planes square to the axis that floor a hole cylinder or cone: met
    concavely by it and lying within its radius (or within the radius of the
    floor they continue): counterbore floors and flat bottoms, even when
    split into pieces or opening onto something else."""
    dv = gp_Vec(direction)
    floors, stack = set(), [(f, radii[f]) for f in comp]
    while stack:
        f, radius = stack.pop()
        for nb, link in aag.neighbors(f).items():
            if aag.kinds[nb] != geom.PLANE or nb in floors or nb in comp or link.kind != CONCAVE:
                continue
            face = aag.face(nb)
            n = geom.normal_at_point(face, _vertices(face)[0])
            if n is None or not n.IsParallel(dv, math.radians(1)):
                continue
            if all(_radius(p, loc, dv) <= radius + RADIUS_TOL for p in _boundary_points(face)):
                floors.add(nb)
                stack.append((nb, radius))
    return floors


def _closed_by(aag, floors, faces):
    """True when the floors are bounded only by the hole's own faces."""
    return all(nb in faces for f in floors for nb in aag.neighbors(f))


def _axis(face):
    d = geom.axis_of(face)[1]
    return [d.X(), d.Y(), d.Z()]


def recognize(aag, exclude=frozenset()):
    """Holes as the SDK reports them: coaxial internal cylinders and cones
    going all the way round, with their floors. From the entrance down:
    the narrowest cylinders are bores; a wider cylinder is a counterbore,
    together with the step below it (the floor or cone leading to a smaller
    diameter); a cone narrowing at the far end, or the floor there, is the
    bottom (not counted in the depth); the other cones are countersinks,
    those that touch one together, measured at the widest. A hole of cones
    only has no bore and no bottom, and is not fully recognized.
    A counterbore whose floor opens onto something that is not round (no
    bore below it) leaves the hole not fully recognized."""
    cands = _candidates(aag, exclude)
    holes, used = [], set()
    groups = [g for g in _group(aag, cands) if _closes_full_turn(aag, g, cands)]
    for comp in _join_across(aag, groups, cands):
        loc, direction, _ = cands[comp[0]]
        dv = gp_Vec(direction)
        diameters = {}
        for f in comp:
            if aag.kinds[f] == geom.CYLINDER:
                diameters[f] = (2 * cands[f][2], 2 * cands[f][2])
            else:
                diameters[f] = _cone_diameters(aag.face(f), loc, direction)
        floors = _floors(aag, comp, loc, direction, {f: d / 2 for f, (_, d) in diameters.items()})
        faces = set(comp) | floors
        for f in floors:
            radii = [_radius(p, loc, dv) for p in _boundary_points(aag.face(f))]
            diameters[f] = (2 * min(radii), 2 * max(radii))

        ranges = {f: _axial_range(aag.face(f), loc, direction) for f in faces}
        lo = min(r[0] for r in ranges.values())
        hi = max(r[1] for r in ranges.values())

        # The entrance is the axial end where hole faces meet outer faces convexly.
        def touches_outside(at):
            for f in comp:
                for nb, link in aag.neighbors(f).items():
                    if nb in faces or link.kind != CONVEX:
                        continue
                    for eid in link.edges:
                        if any(abs(gp_Vec(loc, p).Dot(dv) - at) < 1e-3
                               for p in _edge_points(aag.edge(eid), spline_ends=True)):
                            return True
            return False

        open_lo, open_hi = touches_outside(lo), touches_outside(hi)
        sign = 1.0 if open_lo or not open_hi else -1.0
        entrance = lo if sign > 0 else hi
        # (near, far) distance of each face from the entrance.
        span = {f: tuple(sorted((sign * (r[0] - entrance), sign * (r[1] - entrance)))) for f, r in ranges.items()}
        bottom_at = max(far for _, far in span.values())
        through = open_lo and open_hi
        out = [-sign * c for c in direction.Coord()]  # from the far end out through the entrance

        def toward_end(near, far):
            """Unit axis pointing out through the hole end nearer to [near, far]."""
            return out if near + far <= bottom_at else [-c for c in out]

        # The bottom: a cone narrowing at the far end, or floors there that
        # close the hole.
        bottom = None
        cylinders = [f for f in comp if aag.kinds[f] == geom.CYLINDER]
        deepest = [f for f in faces if span[f][1] > bottom_at - 1e-3]
        cones = [f for f in deepest if aag.kinds[f] == geom.CONE]
        planes = sorted(f for f in deepest if f in floors and span[f][1] - span[f][0] < 1e-3)
        if len(cones) == 1 and cylinders and _narrows(aag, cones[0], loc, dv, sign):
            (f,) = cones
            semi = BRepAdaptor_Surface(aag.face(f)).Cone().SemiAngle()
            bottom = {"faceIds": [f], "axis": out,
                      "bottomAngle": math.degrees(2 * abs(semi)), "depth": span[f][1] - span[f][0]}
        elif planes and _closed_by(aag, planes, faces):
            bottom = {"faceIds": planes, "axis": out, "bottomAngle": 180, "depth": 0}
        bottom_faces = set(bottom["faceIds"]) if bottom else set()

        # Cylinders of the same diameter that meet along the axis, or across a
        # bore crossing them, form one segment.
        segments = []
        for f in sorted(cylinders, key=lambda f: span[f]):
            d = diameters[f][0]
            seg = next((s for s in segments if abs(s["diameter"] - d) < 2 * RADIUS_TOL
                        and (span[f][0] <= s["far"] + 1e-3 and span[f][1] >= s["near"] - 1e-3
                             or _across(aag, f, cands) & set(s["faceIds"]))), None)
            if seg is None:
                segments.append({"faceIds": [f], "diameter": d, "near": span[f][0], "far": span[f][1]})
            else:
                seg["faceIds"].append(f)
                seg["near"], seg["far"] = min(seg["near"], span[f][0]), max(seg["far"], span[f][1])
        segments.sort(key=lambda s: s["near"])
        steps = [f for f in faces - bottom_faces if aag.kinds[f] != geom.CYLINDER]
        # A floor opening onto something not round: the cylinder above is a
        # counterbore even when nothing narrower follows.
        open_floor = bool(floors - bottom_faces) and not _closed_by(aag, floors - bottom_faces, faces)
        min_d = min((s["diameter"] for s in segments), default=0.0)
        bores, counterbores = [], []
        for s in segments:
            item = {"faceIds": sorted(s["faceIds"]),
                    "axis": _axis(aag.face(s["faceIds"][0])) if through else out,
                    "diameter": s["diameter"], "depth": s["far"] - s["near"]}
            below = sorted(f for f in steps if diameters[f][0] < s["diameter"] - 2 * RADIUS_TOL
                           and any(nb in s["faceIds"] for nb in aag.neighbors(f)))
            if s["diameter"] - min_d < 2 * RADIUS_TOL and not (open_floor and below and len(segments) == 1):
                bores.append(item)
            else:
                counterbores.append({"faceIds": sorted(s["faceIds"] + below), "bores": item["faceIds"],
                                     "axis": toward_end(s["near"], s["far"]),
                                     "diameter": item["diameter"], "depth": item["depth"]})
        counterbores.sort(key=lambda c: c["faceIds"])
        countersinks = []
        sinks = sorted((f for f in comp if aag.kinds[f] == geom.CONE and f not in bottom_faces),
                       key=lambda f: span[f])
        for group in _touching(aag, sinks):
            f = max(sorted(group), key=lambda f: diameters[f][1])
            semi = BRepAdaptor_Surface(aag.face(f)).Cone().SemiAngle()
            countersinks.append({"faceIds": sorted(group), "axis": _axis(aag.face(f)), "diameter": diameters[f][1],
                                 "depth": span[f][1] - span[f][0], "angle": math.degrees(2 * abs(semi))})
        depth = max(span[f][1] for f in faces - bottom_faces) - min(span[f][0] for f in faces)

        holes.append({
            "faceIds": sorted(faces),
            "fullyRecognized": bool(bores),
            "totalDepth": depth,
            "bores": bores,
            "bottom": bottom,
            "countersinks": countersinks,
            "counterbores": counterbores,
            "threads": [],
        })
        used |= faces
    return _walk_order(aag, holes), used


def _walk_order(aag, holes):
    """Holes in the SDK's order: by lowest face id, each followed at once by
    the holes touching it (depth first)."""
    faces = [set(h["faceIds"]) for h in holes]
    near = [{nb for f in fs for nb in aag.neighbors(f)} for fs in faces]
    by_id = sorted(range(len(holes)), key=lambda i: min(faces[i]))
    out, seen = [], set()
    for first in by_id:
        if first in seen:
            continue
        seen.add(first)
        out.append(holes[first])
        stack = [(first, iter(by_id))]
        while stack:
            i, rest = stack[-1]
            j = next((j for j in rest if j not in seen and near[i] & faces[j]), None)
            if j is None:
                stack.pop()
            else:
                seen.add(j)
                out.append(holes[j])
                stack.append((j, iter(by_id)))
    return out


def _narrows(aag, f, loc, dv, sign):
    """True when a cone face gets narrower going away from the entrance."""
    pts = _boundary_points(aag.face(f))
    t = [sign * gp_Vec(loc, p).Dot(dv) for p in pts]
    near, far = min(t), max(t)
    r_near = max(_radius(p, loc, dv) for p, x in zip(pts, t) if x < near + 1e-6)
    r_far = max(_radius(p, loc, dv) for p, x in zip(pts, t) if x > far - 1e-6)
    return r_far < r_near - RADIUS_TOL
