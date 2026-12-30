"""The body "summary" block: counts, bounding box, lengths, areas, volume."""
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID, TopAbs_VERTEX
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS

from . import export, geom

BBOX_MESH_DEFLECTION = 0.01  # mm


def _count(shape, kind):
    m = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, kind, m)
    return m


def bounding_box(solid):
    """(xmin, ymin, zmin, xmax, ymax, zmax), taken from a fine mesh: it matches
    the reference better than the exact box (which sits slightly outside the
    facets on curved parts) and is about 10x faster on large freeform parts.
    The mesh is made on a copy, so no mesh already on the solid is used, and
    a face meshed with stray nodes is meshed again on its own. Of a plane
    with very many openings only the corners count: its curved edges are on
    the faces it meets."""
    crowded, rest = export.split_crowded(solid)
    copy = BRepBuilderAPI_Copy(rest, True, False).Shape()
    BRepMesh_IncrementalMesh(copy, BBOX_MESH_DEFLECTION, False, 0.5, True)
    box = Bnd_Box()
    faces = _count(copy, TopAbs_FACE)
    for i in range(1, faces.Extent() + 1):
        face = TopoDS.Face_s(faces.FindKey(i))
        if not export.mesh_inside(face, BBOX_MESH_DEFLECTION):
            face = export.mesh_alone(face, BBOX_MESH_DEFLECTION, 0.5)
        BRepBndLib.Add_s(face, box, True)
    for plane in crowded:
        corners = _count(plane, TopAbs_VERTEX)
        for i in range(1, corners.Extent() + 1):
            box.Add(BRep_Tool.Pnt_s(TopoDS.Vertex_s(corners.FindKey(i))))
    box.SetGap(0.0)
    return box.Get()


def compute(solid, aag, box):
    """The summary block; box is the solid's bounding_box."""
    edges = _count(solid, TopAbs_EDGE)
    xmin, ymin, zmin, xmax, ymax, zmax = box
    vol = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid, vol)

    face_areas = [geom.face_area(aag.face(i)) for i in aag.ids()]
    return {
        "numVertices": _count(solid, TopAbs_VERTEX).Extent(),
        "numEdges": edges.Extent(),
        "numFaces": _count(solid, TopAbs_FACE).Extent(),
        "num3dMilledFaces": 0,  # (0 in every SDK output, freeform faces or not)
        "numSolids": _count(solid, TopAbs_SOLID).Extent(),
        "bboxDx": xmax - xmin,
        "bboxDy": ymax - ymin,
        "bboxDz": zmax - zmin,
        "totalEdgeLength": sum(geom.edge_length(edges.FindKey(i))
                               for i in range(1, edges.Extent() + 1)),
        "totalFaceArea": sum(face_areas),
        "total3dFaceArea": 0.0,
        "totalVolume": abs(vol.Mass()),
        "faceAreas": face_areas,
    }
