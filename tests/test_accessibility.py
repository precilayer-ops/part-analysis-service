"""DFM accessibility checks and their warnings, on blocks built in code."""
import math

import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

from featrec import dfm, export, geom, raycast
from featrec.aag import AAG
from featrec.loader import extract_solids
from test_lathe import threaded_shaft


needs_rays = pytest.mark.skipif(not raycast.available, reason="ray caster not built")
UP = gp_Dir(0, 0, 1)


def checks(shape, turned=frozenset()):
    solid = extract_solids(shape)[0]
    return dfm.accessibility(AAG(solid), export.face_meshes(solid), turned)


def cut(shape, *tools):
    for tool in tools:
        shape = BRepAlgoAPI_Cut(shape, tool).Shape()
    return shape


def cylinder(radius, z0, z1):
    """A cylinder up the middle of a 40 x 20 x 20 block."""
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(20, 10, z0), UP), radius, z1 - z0).Shape()


def closed_pocket():
    return cut(BRepPrimAPI_MakeBox(40, 20, 20).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(10, 5, 10), 20, 10, 20).Shape())


def test_plain_block_has_nothing_inaccessible():
    result, warnings = checks(BRepPrimAPI_MakeBox(40, 20, 20).Shape())
    assert result["edgeAccessibility"] == {"inaccessibleLength": 0, "numInaccessibleEdges": 0}
    assert result["vertexAccessibility"] == {"numInaccessibleVertices": 0}
    assert warnings == []


def test_sharp_closed_pocket_has_impossible_corners_and_edges():
    result, warnings = checks(closed_pocket())
    assert result["vertexAccessibility"]["numInaccessibleVertices"] == 4
    # The four upright edges between walls (the floor's are cut from above),
    # each counted once for each of its two walls.
    assert result["edgeAccessibility"] == {"inaccessibleLength": pytest.approx(40), "numInaccessibleEdges": 8}
    corner, edges = warnings
    assert corner["code"] == 2201 and len(corner["vertexIds"]) == 4
    assert len(corner["faceIds"]) == 5  # the floor and the four walls
    assert edges["code"] == 2203 and len(edges["edgeIds"]) == 4


def test_step_and_slot_edges_are_cut_from_a_side():
    block = BRepPrimAPI_MakeBox(40, 20, 20).Shape()
    slot = BRepPrimAPI_MakeBox(gp_Pnt(-1, 5, 10), 42, 6, 20).Shape()
    step = BRepPrimAPI_MakeBox(gp_Pnt(-1, 16, 15), 42, 10, 20).Shape()
    assert checks(cut(block, slot, step))[1] == []


def test_drill_tips_and_counterbores_are_cut_along_the_hole():
    block = BRepPrimAPI_MakeBox(40, 20, 20).Shape()
    tip = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(20, 10, 5), gp_Dir(0, 0, -1)), 3, 0, 1.8).Shape()
    assert checks(cut(block, cylinder(3, 5, 21), tip, cylinder(5, 15, 21)))[1] == []


def test_keyway_corners_along_a_bore_are_inaccessible():
    block = BRepPrimAPI_MakeBox(40, 20, 20).Shape()
    key = BRepPrimAPI_MakeBox(gp_Pnt(20, 8, -1), 8, 4, 22).Shape()
    result, warnings = checks(cut(block, cylinder(5, -1, 21), key))
    assert result["edgeAccessibility"] == {"inaccessibleLength": pytest.approx(40), "numInaccessibleEdges": 4}
    assert [w["code"] for w in warnings] == [2203]


def grooved_bore():
    """A bore of 10 mm through a block, with a groove of 14 mm in its middle."""
    return cut(BRepPrimAPI_MakeBox(40, 20, 20).Shape(), cylinder(5, -1, 21), cylinder(7, 9, 11))


@needs_rays
def test_groove_in_a_bore_is_out_of_reach():
    result, warnings = checks(grooved_bore())
    face, edge = warnings
    assert face["code"] == 2202 and len(face["faceIds"]) == 3  # its floor and two walls, touching
    assert result["faceAccessibility"] == {
        "inaccessibleArea": pytest.approx(math.pi * (2 * 7 * 2 + 2 * (7 ** 2 - 5 ** 2))), "numInaccessibleFaces": 3}
    assert edge["code"] == 2203 and result["edgeAccessibility"]["numInaccessibleEdges"] == 4


def test_turned_faces_need_no_mill():
    shape = grooved_bore()
    result, warnings = checks(shape, turned=set(AAG(extract_solids(shape)[0]).ids()))
    assert result["edgeAccessibility"]["numInaccessibleEdges"] == 0 and warnings == []


def test_modelled_threads_need_no_mill():
    shaft = threaded_shaft()
    aag = AAG(extract_solids(shaft)[0])
    freeform = {f for f in aag.ids() if aag.kinds[f] == geom.FREEFORM}
    assert freeform and freeform <= dfm._threads(aag)
    assert checks(shaft)[0]["edgeAccessibility"]["numInaccessibleEdges"] == 0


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


def test_dfm_glb_draws_edge_and_vertex_issues(tmp_path):
    import json
    import struct
    solid = extract_solids(closed_pocket())[0]
    meshes = export.face_meshes(solid)
    lines = export.edge_lines(solid)
    _, warnings = dfm.accessibility(AAG(solid), meshes)
    groups = export.accessibility_groups(solid, meshes, lines, warnings)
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


@needs_rays
def test_dfm_glb_draws_the_faces_out_of_reach():
    solid = extract_solids(grooved_bore())[0]
    meshes = export.face_meshes(solid)
    _, warnings = dfm.accessibility(AAG(solid), meshes)
    (name, [(_, _, triangles)]), (edges, _) = export.accessibility_groups(
        solid, meshes, export.edge_lines(solid), warnings)
    assert (name, edges) == ("Face issues", "Edge issues")
    assert len(triangles) == sum(len(meshes[f - 1][2]) for f in warnings[0]["faceIds"])
