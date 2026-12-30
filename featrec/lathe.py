"""Lathe analysis: the main turning axis, turned faces around it, axial bores
and the maximum turned state (the envelope a lathe must start from)."""
import math

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_Torus
from OCP.gp import gp_Vec

from . import envelope, geom, turning
from .aag import CONCAVE, CONVEX, SMOOTH

ANG_TOL = math.radians(0.5)
# A body is turned when its outer turned faces reach at least this share of
# its max radius about the axis (lathe parts: 0.60-1.0, milled: to 0.53).
TURNED_RADIUS_RATIO = 0.565
# ...and at least one of them covers more than half the circle: the rest may be
# cut away by flats or slots (lathe parts: 256 degrees and up, milled: to 74).
MIN_TURNED_SPAN = math.pi + math.radians(2.0)
# ...in pieces of at least this size: the tips of a toothed wheel are milled
# (largest piece of a broken rim: lathe parts 115 degrees and up, a wheel 14).
MIN_TURNED_PIECE = math.radians(60.0)
FULL_TURN = 2 * math.pi - math.radians(2.0)
# A turned surface whose pieces together cover this much stays turned where
# milled features round off its edges.
NEARLY_ROUND = math.radians(300.0)


def revolution_axis(face):
    """(location, direction) for faces of revolution; None for other faces."""
    surf = BRepAdaptor_Surface(face)
    kind = surf.GetType()
    if kind == GeomAbs_Cylinder:
        ax = surf.Cylinder().Axis()
    elif kind == GeomAbs_Cone:
        ax = surf.Cone().Axis()
    elif kind == GeomAbs_Torus:
        ax = surf.Torus().Axis()
    elif kind == GeomAbs_Sphere:
        ax = surf.Sphere().Position().Axis()
    else:
        return None
    return ax.Location(), ax.Direction()


def _on_axis(loc, direction, face_axis, lin_tol=1e-3):
    """True when a face's revolution axis coincides with the given axis."""
    floc, fdir = face_axis
    if not fdir.IsParallel(direction, ANG_TOL):
        return False
    v = gp_Vec(loc, floc)
    dv = gp_Vec(direction)
    return v.Subtracted(dv.Multiplied(v.Dot(dv))).Magnitude() < lin_tol


def _is_sphere_on_axis(face, loc, direction):
    surf = BRepAdaptor_Surface(face)
    c = surf.Sphere().Location()
    v = gp_Vec(loc, c)
    dv = gp_Vec(direction)
    return v.Subtracted(dv.Multiplied(v.Dot(dv))).Magnitude() < 1e-3


def _plane_normal(face):
    surf = BRepAdaptor_Surface(face)
    return surf.Plane().Axis().Direction()


def classify_faces(aag, loc, direction, normals, near):
    """The turned faces, {fid: category}: revolved about the axis, or planes
    perpendicular to it. normals: {plane's id: its normal}; near: the ids of
    the other faces that may be revolved about the axis."""
    cats = {fid: "face" for fid, n in normals.items() if n.IsParallel(direction, ANG_TOL)}
    for fid in near:
        face = aag.face(fid)
        kind = aag.kinds[fid]
        if kind == geom.SPHERE:
            if _is_sphere_on_axis(face, loc, direction):
                cats[fid] = "contour"
            continue
        ax = revolution_axis(face)
        if ax is None or not _on_axis(loc, direction, ax):
            continue
        cats[fid] = {geom.CYLINDER: "diameter", geom.CONE: "taper"}.get(kind, "contour")
    cats = dict(sorted(cats.items()))
    # A partial revolved face that meets a face that is not coaxial in a
    # concave corner, or blends into one, is part of a milled feature, not
    # turned (blending: unless it is a piece of a nearly whole round).
    revolved = [f for f, c in cats.items() if c != "face"]
    spans = _spans(aag, {f: radial_extent(aag, loc, direction, [f]) for f in revolved})
    for fid in revolved:
        cuts = (CONCAVE,) if spans[fid] >= NEARLY_ROUND else (SMOOTH, CONCAVE)
        if geom.u_span(aag.face(fid)) < FULL_TURN and any(
                link.kind in cuts and nb not in cats for nb, link in aag.neighbors(fid).items()):
            del cats[fid]
    return cats


def _distinct_axes(aag):
    """[(location, direction, ids of the faces revolved about it)], the
    distinct axes of all faces of revolution."""
    axes = []
    locs, dirs = np.empty((aag.n, 3)), np.empty((aag.n, 3))
    for fid in aag.ids():
        ax = revolution_axis(aag.face(fid))
        if ax is None:
            continue
        n, p, d = len(axes), np.array(ax[0].Coord()), np.array(ax[1].Coord())
        # A quick look at all the axes so far leaves few to compare closely
        # (a plate can have a thousand holes).
        v = p - locs[:n]
        off = np.linalg.norm(v - (v * dirs[:n]).sum(axis=1, keepdims=True) * dirs[:n], axis=1)
        for i in np.nonzero((off < 2e-3) & (np.abs(dirs[:n] @ d) > 0.99))[0]:
            if _on_axis(*axes[i][:2], ax):
                axes[i][2].append(fid)
                break
        else:
            locs[n], dirs[n] = p, d
            axes.append((*ax, [fid]))
    return axes


def main_axis(aag):
    """(location, direction, classify_faces) of the axis the largest area is
    turned about; None for a body with no face of revolution."""
    normals = {f: _plane_normal(aag.face(f)) for f in aag.ids() if aag.kinds[f] == geom.PLANE}
    spheres = [f for f in aag.ids() if aag.kinds[f] == geom.SPHERE]
    # The faces near an axis are the most that can be turned about it: from
    # the largest down, until no axis left can beat the best one found.
    axes = [(loc, direction, sorted({*fids, *spheres})) for loc, direction, fids in _distinct_axes(aag)]
    areas = {f: geom.face_area(aag.face(f)) for f in {f for a in axes for f in a[2]}}
    most = [sum(areas[f] for f in near) for _, _, near in axes]
    best, largest = None, (-1.0, 0)
    for i in sorted(range(len(axes)), key=lambda i: -most[i]):
        if most[i] < largest[0] - 1e-6:
            break
        loc, direction, near = axes[i]
        cats = classify_faces(aag, loc, direction, normals, near)
        area = sum(areas[f] for f, c in cats.items() if c != "face")
        if (area, -i) > largest:  # (of equal ones the first)
            best, largest = (loc, direction, cats), (area, -i)
    return best


def radial_extent(aag, loc, direction, faces=None):
    """(max radius, axial min, axial max) of the given faces (all by default),
    measured on the trimmed boundary: a face's untrimmed parameter range can
    reach well past the part."""
    if faces is None:  # whole body: visit every edge once
        pts = [p for e in range(1, aag.edge_map.Extent() + 1) for p in geom.edge_points(aag.edge(e))]
    else:
        pts = [p for fid in faces for p in geom.boundary_points(aag.face(fid))]
    dv = gp_Vec(direction)
    rmax, zmin, zmax = 0.0, math.inf, -math.inf
    for p in pts:
        v = gp_Vec(loc, p)
        z = v.Dot(dv)
        r = v.Subtracted(dv.Multiplied(z)).Magnitude()
        rmax, zmin, zmax = max(rmax, r), min(zmin, z), max(zmax, z)
    return rmax, zmin, zmax


def _internal(aag, fid, loc, direction):
    """True when the face's material lies away from the axis (a bore wall)."""
    face = aag.face(fid)
    u, v = geom.face_mid_uv(face)
    p = BRepAdaptor_Surface(face).Value(u, v)
    n = geom.face_normal_at(face, u, v)
    if n is None:
        return False
    radial = gp_Vec(loc, p)
    dv = gp_Vec(direction)
    return radial.Subtracted(dv.Multiplied(radial.Dot(dv))).Dot(n) < 0


def _runs(aag, faces):
    """Connected groups of the faces."""
    seen = set()
    for start in sorted(faces):
        if start in seen:
            continue
        run, stack = set(), [start]
        while stack:
            f = stack.pop()
            if f not in run:
                run.add(f)
                stack += [nb for nb in aag.neighbors(f) if nb in faces]
        seen |= run
        yield run


def _face_groove_walls(aag, loc, direction, cats, internal, z_lo, z_hi):
    """Outward-facing faces of a run of turned faces reaching an end of the
    part inside a bore wall (a pin or tube standing in a groove in an end
    face, with all its steps): the SDK counts them with the bore. (Inside a
    bore away from the ends they stay turned, unless bore walls are all
    they meet: see _enclosed_runs.)"""
    walls = [radial_extent(aag, loc, direction, [g]) for g in internal]
    out = set()
    for run in _runs(aag, cats.keys() - internal):
        run = {f for f in run if cats[f] != "face"}
        r, z0, z1 = radial_extent(aag, loc, direction, run)
        if min(abs(z0 - z_lo), abs(z1 - z_hi)) < 1e-3 and any(
                rg > r + 1e-6 and min(z1, b) - max(z0, a) > 1e-6 for rg, a, b in walls):
            out |= run
    return out


def _enclosed_runs(aag, cats, internal):
    """Outward-facing turned faces (no end faces) that, run by run, meet
    nothing but bore walls (a ring stepping inside a bore): the SDK counts
    them with the bore."""
    rest = {f for f, c in cats.items() if c != "face" and f not in internal}
    return {f for run in _runs(aag, rest)
            if all(nb in internal for g in run for nb in aag.neighbors(g) if nb not in run) for f in run}


def _milled_outline(aag, fid, cats, internal):
    """Whether a plane square to the axis meets turned faces only at the rims
    of bores, and faces that are not turned round its outside: the end of a
    hexagon or of a block, a flat rather than a turned face."""
    links = aag.neighbors(fid)
    if any(n in cats and (n not in internal or l.kind != CONVEX) for n, l in links.items()):
        return False
    outline = aag.outline(fid)
    return not any(outline & set(l.edges) for n, l in links.items() if n in cats)


def _split_planes(aag, cats, internal):
    """Perpendicular planes are turn faces or bore faces, or neither (milled
    steps, and end faces with a milled outline)."""
    revolved = {f for f, c in cats.items() if c != "face"}
    turn, bore = set(), set()
    for f, c in cats.items():
        if c != "face":
            continue
        links = aag.neighbors(f)
        if not any(n in revolved for n in links):
            continue
        if any(l.kind == SMOOTH and n not in cats and geom.is_internal(aag.face(n)) for n, l in links.items()):
            continue  # the floor of a milled feature, rounded into its wall
        if _milled_outline(aag, f, cats, internal):
            continue
        if (any(l.kind == CONCAVE and n in internal for n, l in links.items())
                or all(n in internal for n in links if n in revolved)):
            bore.add(f)
        elif not any(l.kind == CONCAVE and n not in revolved for n, l in links.items()):
            turn.add(f)
    return turn, bore




def _bores(aag, loc, direction, cats, internal, bore_planes, z_lo, z_hi):
    members = internal | bore_planes
    seen, bores = set(), []
    for start in sorted(members):
        if start in seen:
            continue
        comp, stack = [], [start]
        seen.add(start)
        while stack:
            f = stack.pop()
            comp.append(f)
            for nb in aag.neighbors(f):
                if nb in members and nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        if not set(comp) & internal:
            continue
        rmax, z0, z1 = radial_extent(aag, loc, direction, comp)
        open_lo, open_hi = abs(z0 - z_lo) < 1e-3, abs(z1 - z_hi) < 1e-3
        sign = 1 if open_lo or not open_hi else -1
        axis = [sign * direction.X(), sign * direction.Y(), sign * direction.Z()]

        bottom = None
        if open_lo != open_hi:
            far = z1 if open_lo else z0
            for f in comp:
                _, a, b = radial_extent(aag, loc, direction, [f])
                if min(abs(a - far), abs(b - far)) > 1e-3:
                    continue
                if f in bore_planes:
                    bottom = {"faceIds": [f], "bottomAngle": 180}
                elif aag.kinds[f] == geom.CONE:
                    semi = BRepAdaptor_Surface(aag.face(f)).Cone().SemiAngle()
                    bottom = {"faceIds": [f], "bottomAngle": math.degrees(2 * abs(semi))}

        def of(cat):
            return sorted(f for f in comp if f in internal and cats[f] == cat)

        bores.append((comp, {
            "boreDiameters": of("diameter"),
            "boreContours": of("contour"),
            "boreFaces": sorted(f for f in comp if f in bore_planes),
            "boreTapers": of("taper"),
            "axis": axis,
            "bottom": bottom,
            "threads": [],
            "maximumState": (2 * rmax, z0, z1),  # (made a state by analyze)
        }))
    return bores




def obstructions(aag, loc, direction, cats):
    """extras.latheObstructions: each cylinder or cone about the axis that
    meets a face that is not turned smoothly or in a concave corner (a
    milled feature cutting into it), with the length along the axis of the
    edges where they meet."""
    dv = gp_Vec(direction)
    out = []
    for fid in aag.ids():
        if aag.kinds[fid] not in (geom.CYLINDER, geom.CONE):
            continue
        if not _on_axis(loc, direction, revolution_axis(aag.face(fid))):
            continue
        zs = [gp_Vec(loc, p).Dot(dv) for nb, link in aag.neighbors(fid).items()
              if link.kind in (SMOOTH, CONCAVE) and nb not in cats
              for e in link.edges for p in geom.edge_points(aag.edge(e))]
        if zs:
            out.append({"id": fid, "length": max(zs) - min(zs)})
    return out


def _spans(aag, extents):
    """{face id: angle about the axis that it covers together with the other
    faces of its kind over the same radius and axial range} (one turned
    surface, split by the model or by flats and slots).
    extents: {face id: radial_extent}."""
    keys = {f: (aag.kinds[f],) + tuple(round(x / 1e-3) for x in e) for f, e in extents.items()}
    totals = {}
    for f, key in keys.items():
        totals[key] = totals.get(key, 0.0) + geom.u_span(aag.face(f))
    return {f: totals[key] for f, key in keys.items()}


def analyze(aag, meshes):
    """Returns (type, lathe features, faces they own, turning profile, lathe
    obstructions) for a body (meshes: its export.face_meshes); type is
    CNC_MILLING with no features, profile or obstructions when the body is
    not turned."""
    axis = main_axis(aag)
    if axis is None:
        return "CNC_MILLING", {}, set(), None, []
    loc, direction, cats = axis
    rmax, z_lo, z_hi = radial_extent(aag, loc, direction)
    internal = {f for f, c in cats.items() if c != "face" and _internal(aag, f, loc, direction)}
    internal |= _face_groove_walls(aag, loc, direction, cats, internal, z_lo, z_hi)
    internal |= _enclosed_runs(aag, cats, internal)
    outer = [f for f, c in cats.items() if c != "face" and f not in internal]
    extents = {f: radial_extent(aag, loc, direction, [f]) for f in outer}
    outer_r = max((e[0] for e in extents.values()), default=0.0)
    span = max((s for f, s in _spans(aag, extents).items() if geom.u_span(aag.face(f)) >= MIN_TURNED_PIECE),
               default=0.0)
    if rmax <= 0 or outer_r < TURNED_RADIUS_RATIO * rmax or span < MIN_TURNED_SPAN:
        return "CNC_MILLING", {}, set(), None, []

    turn_planes, bore_planes = _split_planes(aag, cats, internal)
    bores = _bores(aag, loc, direction, cats, internal, bore_planes, z_lo, z_hi)
    turned = set(outer) | turn_planes
    owned = turned | bore_planes | internal
    body_type = "CNC_LATHE" if len(owned) == aag.n else "CNC_LATHE_MILLING"

    def ext(cat):
        return sorted(f for f in outer if cats[f] == cat)

    # Maximum states run along the axis as first found (before the front is
    # chosen), as the SDK measures them.
    for comp, bore in bores:
        z0, z1 = bore["maximumState"][1:]
        bore["maximumState"] = envelope.maximum_state(
            aag, meshes, comp, cats, loc, direction, z0, z1, bore["maximumState"][0])
    turned_state = envelope.maximum_state(
        aag, meshes, aag.ids(), cats, loc, direction, z_lo, z_hi, 2 * rmax)

    profile = turning.build(aag.solid, loc, direction, {f: aag.kinds[f] for f in cats})
    if profile is not None:
        direction = profile.direction  # front first, as the SDK orients it
    features = {
        "mainTurningAxis": [direction.X(), direction.Y(), direction.Z()],
        "turnDiameters": ext("diameter"),
        "turnTapers": ext("taper"),
        "turnContours": ext("contour"),
        "turnFaces": sorted(turn_planes),
        "bores": [bore for _, bore in bores],
        "maximumTurnedState": turned_state,
        "nvFeatures": profile.features() if profile is not None else
        {"segments": [], "nvSteps": [], "nvBores": [], "nvGrooves": []},
    }
    return body_type, features, owned, profile, obstructions(aag, loc, direction, cats)
