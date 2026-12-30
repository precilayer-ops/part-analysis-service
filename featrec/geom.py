"""Low-level OCCT helpers shared by the recognizers."""
import math

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import (GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane,
                         GeomAbs_Sphere, GeomAbs_Torus)
from OCP.TopAbs import TopAbs_EDGE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt, gp_Vec

SAMPLES = (0.05, 0.35, 0.65, 0.95)  # of a face's u and v ranges
EDGE_SAMPLES = 24
SWEEP_TOL = 1e-3
ROLL_TOL, ROLL_STRAY = 0.01, 0.1  # of the curvature: most points, and any point

PLANE, CYLINDER, CONE, SPHERE, TORUS, FREEFORM = (
    "plane", "cylinder", "cone", "sphere", "torus", "freeform")

_SURF_KIND = {
    GeomAbs_Plane: PLANE,
    GeomAbs_Cylinder: CYLINDER,
    GeomAbs_Cone: CONE,
    GeomAbs_Sphere: SPHERE,
    GeomAbs_Torus: TORUS,
}


def surface_kind(face):
    return _SURF_KIND.get(BRepAdaptor_Surface(face).GetType(), FREEFORM)


def face_area(face):
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, props)
    return props.Mass()


def edge_length(edge):
    props = GProp_GProps()
    BRepGProp.LinearProperties_s(edge, props)
    return props.Mass()


def face_normal_at(face, u, v):
    """Outward normal of the face at (u, v), honouring face orientation."""
    return surface_normal_at(BRepAdaptor_Surface(face, False), face, u, v)


def surface_normal_at(surf, face, u, v):
    """face_normal_at with the face's surface (its BRepAdaptor_Surface) at
    hand: on a face with thousands of edges it is slow to make."""
    props = BRepLProp_SLProps(surf, u, v, 1, 1e-6)
    if not props.IsNormalDefined():
        return None
    n = gp_Vec(props.Normal().XYZ())
    if face.Orientation() == TopAbs_REVERSED:
        n.Reverse()
    return n


def face_mid_uv(face):
    surf = BRepAdaptor_Surface(face)
    return ((surf.FirstUParameter() + surf.LastUParameter()) / 2,
            (surf.FirstVParameter() + surf.LastVParameter()) / 2)


def edge_points(edge):
    c = BRepAdaptor_Curve(edge)
    t0, t1 = c.FirstParameter(), c.LastParameter()
    return [c.Value(t0 + (t1 - t0) * i / EDGE_SAMPLES) for i in range(EDGE_SAMPLES + 1)]


def boundary_points(face):
    pts = []
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        pts += edge_points(TopoDS.Edge_s(exp.Current()))
        exp.Next()
    return pts


def edge_mid(edge):
    """Midpoint and tangent of an edge (tangent follows the edge's own orientation)."""
    curve = BRepAdaptor_Curve(edge)
    t = (curve.FirstParameter() + curve.LastParameter()) / 2
    p, d = gp_Pnt(), gp_Vec()
    curve.D1(t, p, d)
    if edge.Orientation() == TopAbs_REVERSED:
        d.Reverse()
    return p, d


def normal_at_point(face, pnt):
    """Outward face normal at the projection of a 3D point onto the face's surface."""
    from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf
    proj = GeomAPI_ProjectPointOnSurf(pnt, BRep_Tool.Surface_s(face))
    if proj.NbPoints() == 0:
        return None
    u, v = proj.LowerDistanceParameters()
    return face_normal_at(face, u, v)


def axis_of(face):
    """(location, direction, radius) of a cylinder/cone face axis; None otherwise."""
    surf = BRepAdaptor_Surface(face)
    kind = surf.GetType()
    if kind == GeomAbs_Cylinder:
        c = surf.Cylinder()
        return c.Axis().Location(), c.Axis().Direction(), c.Radius()
    if kind == GeomAbs_Cone:
        c = surf.Cone()
        return c.Axis().Location(), c.Axis().Direction(), c.RefRadius()
    return None


def is_internal(face):
    """True when a cylinder/cone face's material is outside it (a hole wall)."""
    ax = axis_of(face)
    if ax is None:
        return False
    loc, d, _ = ax
    u, v = face_mid_uv(face)
    surf = BRepAdaptor_Surface(face)
    p = surf.Value(u, v)
    n = face_normal_at(face, u, v)
    if n is None:
        return False
    radial = gp_Vec(loc, p)
    dv = gp_Vec(d)
    radial.Subtract(dv.Multiplied(radial.Dot(dv)))
    return radial.Dot(n) < 0


def _curvature_samples(face):
    """(outward normal, smallest and largest curvature) at points spread over
    the face; a curvature is positive where the face curves inwards."""
    surf = BRepAdaptor_Surface(face)
    u0, u1, v0, v1 = surf.FirstUParameter(), surf.LastUParameter(), surf.FirstVParameter(), surf.LastVParameter()
    turn = -1 if face.Orientation() == TopAbs_REVERSED else 1
    out = []
    for a in SAMPLES:
        for b in SAMPLES:
            props = BRepLProp_SLProps(surf, u0 + a * (u1 - u0), v0 + b * (v1 - v0), 2, 1e-6)
            if not props.IsNormalDefined() or not props.IsCurvatureDefined():
                continue
            n = props.Normal()
            curvatures = sorted((turn * props.MinCurvature(), turn * props.MaxCurvature()))
            out.append(((turn * n.X(), turn * n.Y(), turn * n.Z()), *curvatures))
    return out


def sweep(face):
    """For a freeform face that is a curve swept along a straight line:
    (direction, tightest inside curvature, None where it only curves
    outwards); None for any other face."""
    samples = _curvature_samples(face)
    if len(samples) < 3:
        return None
    _, sizes, directions = np.linalg.svd([n for n, _, _ in samples], full_matrices=False)
    # Square to every normal; a face too flat to tell has no direction.
    if sizes[2] > SWEEP_TOL * sizes[0] or sizes[1] < 10 * SWEEP_TOL * sizes[0]:
        return None
    inside = max(high for _, _, high in samples)
    return gp_Vec(*map(float, directions[2])), inside if inside > SWEEP_TOL else None


def rolled(face, radius):
    """Whether a face is the track of a ball of this radius: curved at 1 /
    radius, one way, all over (but for a few points in its corners, where a
    spline strays). "in" for a fillet, "out" for a round, else None."""
    samples = _curvature_samples(face)
    for way, sign in (("in", 1), ("out", -1)):
        off = [min(abs(sign * c * radius - 1) for c in cs) for _, *cs in samples]
        if off and max(off) < ROLL_STRAY and sum(d < ROLL_TOL for d in off) >= 0.75 * len(off):
            return way
    return None


def u_span(face):
    surf = BRepAdaptor_Surface(face)
    return surf.LastUParameter() - surf.FirstUParameter()


def axial_range(shape_points, loc, direction):
    """Min/max projection of points onto an axis."""
    dv = gp_Vec(direction)
    ts = [gp_Vec(loc, p).Dot(dv) for p in shape_points]
    return min(ts), max(ts)


def collinear(ax1, ax2, ang_tol=math.radians(0.5), lin_tol=1e-3):
    (l1, d1, _), (l2, d2, _) = ax1, ax2
    if not d1.IsParallel(d2, ang_tol):
        return False
    v = gp_Vec(l1, l2)
    dv = gp_Vec(d1)
    perp = v.Subtracted(dv.Multiplied(v.Dot(dv)))
    return perp.Magnitude() < lin_tol * max(1.0, v.Magnitude())
