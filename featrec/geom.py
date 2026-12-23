"""Low-level OCCT helpers shared by the recognizers."""
import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import (GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane,
                         GeomAbs_Sphere, GeomAbs_Torus)
from OCP.TopAbs import TopAbs_REVERSED
from OCP.gp import gp_Pnt, gp_Vec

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
    surf = BRepAdaptor_Surface(face)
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
