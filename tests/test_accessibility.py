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
