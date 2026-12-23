"""Maximum states: the diameter of a turned body, or of a bore, along its
axis, as the SDK samples it (the stock a lathe starts from, the drill that
makes a bore), with the volume and contour of the solid it sweeps."""
import math

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder

STATIONS = 100  # sections along the axis, both ends included
MERIDIAN_SAMPLES = 64  # points on a curved turned face's generating line
SAME = 1e-6  # mm: diameters equal along a run of stations


def maximum_state(aag, meshes, faces, turned, loc, direction, z0, z1, max_diameter):
    """The state of the given faces (ids) between z0 and z1 along direction
    (from loc): their diameter at each station, from the faces' own
    generating lines where they are turned about the axis (turned: their
    lathe categories by id) and from their mesh sections elsewhere (meshes:
    export.face_meshes of the body), with z from z0."""
    o = np.array(loc.Coord())
    d = np.array(direction.Coord())
    stations = z0 + (z1 - z0) * np.arange(STATIONS) / (STATIONS - 1)
    radii = np.zeros(STATIONS)
    for f in faces:
        if turned.get(f) == "face":
            continue  # a plane square to the axis lies in a section: it adds none
        if f in turned:
            radii = np.maximum(radii, _line_radius(_meridian(aag.face(f), o, d), stations))
        elif len(meshes[f - 1][2]):
            radii = np.maximum(radii, _mesh_radius(_triangles(meshes[f - 1], o, d), stations))
    points = _runs([(2 * r, z - z0) for r, z in zip(radii, stations)])
    volume, contour, centre = _solid(points)
    return {"volume": volume, "contourLength": contour, "maxDiameter": max_diameter,
            "length": z1 - z0, "centerOfMassZ": centre, "contourPointsXZ": points}


def _meridian(face, o, d):
    """(z, r) along a turned face's generating line (at its middle angle)."""
    surf = BRepAdaptor_Surface(face)
    u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
    v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
    n = 2 if surf.GetType() in (GeomAbs_Cylinder, GeomAbs_Cone) else MERIDIAN_SAMPLES
    um = (u0 + u1) / 2
    return [_zr(np.array(surf.Value(um, v0 + (v1 - v0) * k / (n - 1)).Coord()), o, d)
            for k in range(n)]


def _zr(p, o, d):
    v = p - o
    z = float(v @ d)
    return z, float(np.linalg.norm(v - z * d))


def _line_radius(line, stations):
    """Largest radius of a (z, r) polyline at each station (0 off it)."""
    out = np.zeros(len(stations))
    for (za, ra), (zb, rb) in zip(line, line[1:]):
        lo, hi = min(za, zb), max(za, zb)
        on = (stations >= lo - 1e-9) & (stations <= hi + 1e-9)
        if not on.any():
            continue
        if hi - lo < 1e-12:
            r = np.full(on.sum(), max(ra, rb))
        else:
            r = ra + (stations[on] - za) / (zb - za) * (rb - ra)
        out[on] = np.maximum(out[on], r)
    return out


def _triangles(mesh, o, d):
    """(z, radial vector) of a face mesh's triangle corners, (T x 3) and (T x 3 x 3)."""
    pts, _, tris = mesh
    v = pts[tris] - o
    z = v @ d
    return z, v - z[..., None] * d


def _mesh_radius(tri, stations):
    """Largest distance from the axis of the mesh's section at each station:
    on a triangle's section it is reached where the section meets an edge."""
    z, radial = tri
    out = np.zeros(len(stations))
    for a, b in ((0, 1), (1, 2), (2, 0)):
        za, zb = z[:, a, None], z[:, b, None]
        ra, rb = radial[:, a, None, :], radial[:, b, None, :]
        dz = zb - za
        flat = np.abs(dz) < 1e-12
        t = np.where(flat, 0.0, (stations - za) / np.where(flat, 1.0, dz))
        hit = (t >= -1e-9) & (t <= 1 + 1e-9) & ~flat
        r = np.linalg.norm(ra + t[..., None] * (rb - ra), axis=-1)
        out = np.maximum(out, np.where(hit, r, 0.0).max(axis=0, initial=0.0))
        level = flat & (np.abs(za - stations) < 1e-9)  # an edge lying in the section
        r_end = np.maximum(np.linalg.norm(ra, axis=-1), np.linalg.norm(rb, axis=-1))
        out = np.maximum(out, np.where(level, r_end, 0.0).max(axis=0, initial=0.0))
    return out


def _runs(points):
    """The contour with each run of equal diameters cut to its ends."""
    out = []
    for i, (dia, z) in enumerate(points):
        if (0 < i < len(points) - 1 and abs(dia - points[i - 1][0]) < SAME
                and abs(dia - points[i + 1][0]) < SAME):
            continue
        out.append([float(dia), float(z)])
    return out


def _solid(points):
    """Volume and contour length (radius in, along the contour, radius out)
    of the solid the contour sweeps, and the centre along the axis of the
    contour's half section (the area under radius over z), as the SDK takes it."""
    volume = area = moment = 0.0
    contour = points[0][0] / 2 + points[-1][0] / 2
    for (da, za), (db, zb) in zip(points, points[1:]):
        ra, rb, h = da / 2, db / 2, zb - za
        volume += math.pi * h * (ra * ra + ra * rb + rb * rb) / 3
        a = h * (ra + rb) / 2
        if a > 0:
            moment += a * (za + h * (ra + 2 * rb) / (3 * (ra + rb)))
        area += a
        contour += math.hypot(rb - ra, h)
    return volume, contour, moment / area if area else 0.0
