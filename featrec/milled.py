"""The SDK's milledFaces3Axes: every plane, cylinder and cone of a milled
body outside its holes, with the axes a 3-axis mill can work it along
(end milling along its normals, side milling along the face) and depths
and clearances at sample points (the centres of its mesh triangles)."""
import math

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt, gp_Vec

from . import geom
from .milling import Rays, face_normal, json_dir

QUARTER_TOL = math.radians(1.0)  # a cylinder arc this close to 90 degrees has end axes
KINDS = {geom.PLANE: "plane", geom.CYLINDER: "cylinder", geom.CONE: "cone"}


def recognize(aag, meshes, box, features, hole_faces):
    """milledFaces3Axes for a milled body: features are its milling
    features (for the faces' roles) and box its bounding box."""
    rays = Rays(aag)
    walls, floors = {}, set()
    for pocket in features["prismaticMilling"]:
        for config in pocket["configurations"]:
            listed = {w for b in config["bottomFaces"] for w in b["walls"]}
            for w in config["walls"]:
                axis = gp_Vec(*config["axis"]) if config["axis"] is not None else None
                walls.setdefault(w["faceId"], (axis, w, w["faceId"] in listed))
            floors |= {b["faceId"] for b in config["bottomFaces"]}
    for shoulder in features["shoulders"]:
        floors |= {f["faceId"] for side in ("primary", "secondary") for f in shoulder[side]["faces"]}
    return [_face(aag, meshes[f - 1], box, rays, f, walls.get(f), f in floors)
            for f in aag.ids() if aag.kinds[f] in KINDS and f not in hole_faces]


def _face(aag, mesh, box, rays, fid, wall, floor):
    face = aag.face(fid)
    surf = BRepAdaptor_Surface(face)
    kind = aag.kinds[fid]
    ends, sides, curvature = [], [], None
    if kind == geom.PLANE:
        pos = surf.Plane().Position()
        u, v = gp_Vec(pos.XDirection()), gp_Vec(pos.YDirection())
        ends, sides = [face_normal(aag, fid)], [u, v, u.Reversed(), v.Reversed()]
    else:
        u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
        v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
        if kind == geom.CYLINDER:
            along = gp_Vec(surf.Cylinder().Axis().Direction())
            radius = surf.Cylinder().Radius()
            if abs(u1 - u0 - math.pi / 2) <= QUARTER_TOL:  # (normals at the arc's ends)
                vm = (v0 + v1) / 2
                ends = [geom.face_normal_at(face, u, vm).Normalized() for u in (u0, u1)]
        else:  # a cone: along its generating line at mid angle
            cone = surf.Cone()
            p, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
            surf.D1((u0 + u1) / 2, (v0 + v1) / 2, p, du, dv)
            along = dv.Normalized()
            radius = min(cone.RefRadius() + t * math.sin(cone.SemiAngle()) for t in (v0, v1))
        sides = [along, along.Reversed()]
        if geom.is_internal(face) and radius > 0:
            curvature = 1 / radius
    reach = [rays.reachable(aag, fid, a) for a in ends]
    open_sides = rays.side_axes(aag, fid, sides)
    axes = []
    for a, ok in zip(ends, reach):
        axes.append({"type": "endMilling", "millingAxis": json_dir(a), "isMachinable": ok, "isAccessible": ok})
    for a in sides:
        ok = a in open_sides
        if wall is not None:  # a pocket wall: milled along its pocket's axis (if it has one)
            machinable = ok and wall[0] is not None and a.IsParallel(wall[0], 1e-6) and a.Dot(wall[0]) > 0
        else:  # (floors and shoulder faces are end milled)
            machinable = ok and not floor
        axes.append({"type": "sideMilling", "millingAxis": json_dir(a), "isMachinable": machinable,
                     "isAccessible": ok})
    clearances, depths = _points(mesh, box, rays, [a for a, x in zip(ends + sides, axes) if x["isMachinable"]])
    known = [c for c in clearances if c is not None]
    listed = wall is not None and wall[2]
    surface = BRep_Tool.Surface_s(face)
    trimmed = "rect trimmed on " if surface.DynamicType().Name() == "Geom_RectangularTrimmedSurface" else ""
    return {
        "faceId": fid,
        "surfaceType": trimmed + KINDS[kind],
        "area": geom.face_area(face),
        "totalEdgeLength": _edge_length(face),
        "maxConcaveCurvature": curvature,
        # A wall its pocket's floor meets: its height and length.
        "localDepth": wall[1]["maxHeight"] if listed else None,
        "localLength": wall[1]["contourLength"] if listed else None,
        "clearance": min(known) if known else None,
        "millingAxes": axes,
        "pointClearances": [None if c is None else round(c, 2) for c in clearances],
        "pointDepths": depths,
    }


def _edge_length(face):
    edges = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(face, TopAbs_EDGE, edges)
    return sum(geom.edge_length(TopoDS.Edge_s(edges.FindKey(i))) for i in range(1, edges.Extent() + 1))


def _points(mesh, box, rays, machinable):
    """At each mesh triangle's centre: how far the part leaves room along
    the face's normal there (None: all the way), and how deep it lies in the
    bounding box along the first axis it can be milled along (None: none)."""
    points, normals, triangles = mesh
    if not len(triangles):
        return [], []
    centres = points[triangles].mean(axis=1)
    n = normals[triangles].mean(axis=1)
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-30)[:, None]
    clearances = [rays.distance(gp_Pnt(*c), gp_Vec(*d)) for c, d in zip(centres, n)]
    if not machinable:
        return clearances, [None] * len(centres)
    d = np.array(machinable[0].Coord())
    lo, hi = np.array(box[:3]), np.array(box[3:])
    moving = np.abs(d) > 1e-9
    # Distance along d from each centre to the box side it points at.
    side = np.where(d > 0, hi, lo)
    t = np.where(moving, (side - centres) / np.where(moving, d, 1.0), np.inf).min(axis=1)
    return clearances, [round(float(x), 2) for x in t]
