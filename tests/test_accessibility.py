"""DFM accessibility checks and their warnings, on blocks built in code."""
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakePrism
from OCP.gp import gp_Pnt, gp_Vec

from featrec import dfm
from featrec.aag import AAG
from featrec.loader import extract_solids


def checks(shape):
    return dfm.accessibility(AAG(extract_solids(shape)[0]))


def test_plain_block_has_nothing_inaccessible():
    result, warnings = checks(BRepPrimAPI_MakeBox(40, 20, 20).Shape())
    assert result["edgeAccessibility"] == {"inaccessibleLength": 0, "numInaccessibleEdges": 0}
    assert result["vertexAccessibility"] == {"numInaccessibleVertices": 0}
    assert warnings == []


def test_sharp_closed_pocket_has_impossible_corners():
    block = BRepPrimAPI_MakeBox(40, 20, 20).Shape()
    pocket = BRepPrimAPI_MakeBox(gp_Pnt(10, 5, 10), 20, 10, 20).Shape()
    result, warnings = checks(BRepAlgoAPI_Cut(block, pocket).Shape())
    assert result["vertexAccessibility"]["numInaccessibleVertices"] == 4
    assert result["edgeAccessibility"]["numInaccessibleEdges"] == 0
    (corner,) = warnings
    assert corner["code"] == 2201 and len(corner["vertexIds"]) == 4
    assert len(corner["faceIds"]) == 5  # the floor and the four walls


def test_dovetail_floor_edges_are_inaccessible():
    # A slot through the block, wider at its floor than at its top.
    wire = BRepBuilderAPI_MakePolygon()
    for y, z in [(4, 10), (16, 10), (14, 21), (6, 21), (4, 10)]:
        wire.Add(gp_Pnt(-1, y, z))
    slot = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(), gp_Vec(42, 0, 0)).Shape()
    result, warnings = checks(BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(40, 20, 20).Shape(), slot).Shape())
    assert result["edgeAccessibility"]["numInaccessibleEdges"] == 2
    assert result["edgeAccessibility"]["inaccessibleLength"] == pytest.approx(80)
    (edges,) = warnings
    assert edges["code"] == 2203 and len(edges["edgeIds"]) == 2


def jogged_pocket():
    """A sharp pocket whose wall jogs 0.0005 mm halfway along: the jog's
    concave edges are too short to cut."""
    block = BRepPrimAPI_MakeBox(40, 20, 20).Shape()
    left = BRepPrimAPI_MakeBox(gp_Pnt(10, 5, 10), 10, 10, 20).Shape()
    right = BRepPrimAPI_MakeBox(gp_Pnt(20, 5.0005, 10), 10, 10, 20).Shape()
    return BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(block, left).Shape(), right).Shape()


def test_short_edges_count_once_per_face():
    result, warnings = checks(jogged_pocket())
    (edges,) = [w for w in warnings if w["code"] == 2203]
    assert len(edges["edgeIds"]) == 2
    assert result["edgeAccessibility"]["inaccessibleLength"] == pytest.approx(0.001)
    assert result["edgeAccessibility"]["numInaccessibleEdges"] == 4


def test_dfm_glb_draws_edge_and_vertex_issues(tmp_path):
    import json
    import struct
    from featrec import export
    solid = extract_solids(jogged_pocket())[0]
    meshes = export.face_meshes(solid)
    lines = export.edge_lines(solid)
    _, warnings = dfm.accessibility(AAG(solid))
    groups = export.accessibility_groups(solid, lines, warnings)
    triangles = ("Thickness issues", [meshes[0]])
    export.write_groups_glb(tmp_path / "dfm.glb", "DFM Analysis", groups + [triangles], export.DFM_COLORS)
    data = (tmp_path / "dfm.glb").read_bytes()
    doc = json.loads(data[20:20 + struct.unpack_from("<I", data, 12)[0]])
    assert [n["name"] for n in doc["nodes"]] == ["DFM Analysis", "Edge issues", "Vertex issues", "Thickness issues"]
    edge, vertex, thick = (m["primitives"][0] for m in doc["meshes"])
    (edge_ids,) = [w["edgeIds"] for w in warnings if w["code"] == 2203]
    (vertex_ids,) = [w["vertexIds"] for w in warnings if w["code"] == 2201]
    # Two points a segment, the very last left out (as the SDK writes it).
    segments = sum(len(lines[e]) - 1 for e in edge_ids)
    assert (edge["mode"], doc["accessors"][edge["attributes"]["POSITION"]]["count"]) == (1, 2 * segments - 1)
    assert (vertex["mode"], doc["accessors"][vertex["attributes"]["POSITION"]]["count"]) == (0, len(vertex_ids))
    assert "indices" not in edge and "NORMAL" not in vertex["attributes"] and thick["mode"] == 4
    # Lines and points share a material; triangles of the same red get their own.
    assert edge["material"] == vertex["material"] == 0 and thick["material"] == 1
    assert [m["pbrMetallicRoughness"]["baseColorFactor"] for m in doc["materials"]] == [[1, 0, 0, 1]] * 2
