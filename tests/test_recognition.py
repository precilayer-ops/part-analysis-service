"""Recognition on solids built in code, where the true features are known."""
import math

import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone,
                             BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeSphere)
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

from featrec.loader import extract_solids
from featrec.pipeline import inspect_body

DOWN = gp_Dir(0, 0, -1)


def box(dx=60, dy=40, dz=20):
    return BRepPrimAPI_MakeBox(dx, dy, dz).Shape()


def cut(a, b):
    return BRepAlgoAPI_Cut(a, b).Shape()


def drill(x, y, top, radius, depth):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, top + 1), DOWN), radius, depth + 1).Shape()


def body(shape):
    return inspect_body(extract_solids(shape)[0])[1]


def all_edges(shape):
    exp, out = TopExp_Explorer(shape, TopAbs_EDGE), []
    while exp.More():
        out.append(TopoDS.Edge_s(exp.Current()))
        exp.Next()
    return out


def test_plain_box_has_no_features():
    res = body(box())
    assert res["features"]["holes"] == []
    assert res["features"]["filletChains"] == []
    assert res["features"]["chamferChains"] == []
    s = res["summary"]
    assert (s["numFaces"], s["numEdges"], s["numVertices"]) == (6, 12, 8)
    assert s["totalVolume"] == pytest.approx(60 * 40 * 20, rel=1e-6)
    assert s["bboxDx"] == pytest.approx(60, abs=1e-3)
    assert s["totalFaceArea"] == pytest.approx(2 * (60 * 40 + 60 * 20 + 40 * 20), rel=1e-6)


def test_through_hole():
    res = body(cut(box(), drill(30, 20, 20, 5, 25)))
    (hole,) = res["features"]["holes"]
    assert hole["totalDepth"] == pytest.approx(20, abs=1e-3)
    (bore,) = hole["bores"]
    assert bore["faceIds"] == hole["faceIds"]
    assert bore["diameter"] == pytest.approx(10) and bore["depth"] == pytest.approx(20, abs=1e-3)
    assert hole["bottom"] is None and hole["counterbores"] == [] and hole["countersinks"] == []
    assert hole["fullyRecognized"]


def test_blind_hole_with_flat_bottom():
    res = body(cut(box(), drill(30, 20, 20, 4, 12)))
    (hole,) = res["features"]["holes"]
    (bore,) = hole["bores"]
    assert bore["diameter"] == pytest.approx(8) and bore["depth"] == pytest.approx(12, abs=1e-3)
    assert bore["axis"] == pytest.approx([0, 0, 1])  # out of the hole
    assert len(hole["faceIds"]) == 2  # wall + flat bottom
    bottom = hole["bottom"]
    assert bottom["faceIds"] == [f for f in hole["faceIds"] if f not in bore["faceIds"]]
    assert (bottom["bottomAngle"], bottom["depth"]) == (180, 0)


def test_drilled_hole_ends_in_its_point():
    # A 118-degree drill point is the bottom and does not count in the depth.
    tip = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 8), DOWN), 4, 0, 4 / math.tan(math.radians(59))).Shape()
    shape = cut(cut(box(), drill(30, 20, 20, 4, 12)), tip)
    (hole,) = body(shape)["features"]["holes"]
    assert hole["totalDepth"] == pytest.approx(12, abs=1e-3)
    assert hole["bottom"]["bottomAngle"] == pytest.approx(118)
    assert hole["bottom"]["depth"] == pytest.approx(4 / math.tan(math.radians(59)))
    assert hole["countersinks"] == []


def test_counterbored_hole():
    shape = cut(cut(box(), drill(30, 20, 20, 3, 25)), drill(30, 20, 20, 5.5, 6))
    (hole,) = body(shape)["features"]["holes"]
    assert hole["bores"][0]["diameter"] == pytest.approx(6)
    (cbore,) = hole["counterbores"]
    assert cbore["diameter"] == pytest.approx(11) and cbore["depth"] == pytest.approx(6, abs=1e-3)
    assert len(cbore["faceIds"]) == 2 and len(cbore["bores"]) == 1  # wall and floor; the wall
    assert cbore["axis"] == pytest.approx([0, 0, 1])
    assert hole["totalDepth"] == pytest.approx(20, abs=1e-3)


def test_counterbored_from_both_sides():
    # Same-size counterbores at both ends are two counterbores, each facing
    # out of its own end.
    shape = cut(box(), drill(30, 20, 20, 3, 25))
    shape = cut(shape, drill(30, 20, 20, 5.5, 2))
    shape = cut(shape, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, -1), gp_Dir(0, 0, 1)), 5.5, 3).Shape())
    (hole,) = body(shape)["features"]["holes"]
    cbores = hole["counterbores"]
    assert [c["depth"] for c in cbores] == pytest.approx([2, 2], abs=1e-3)
    assert sorted(c["axis"][2] for c in cbores) == pytest.approx([-1, 1])
    assert hole["bores"][0]["depth"] == pytest.approx(16, abs=1e-3)


def test_countersunk_hole():
    # 90-degree countersink: cone radius 6 at the top face down to radius 3.
    cone = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 23), DOWN), 9, 0, 9).Shape()
    shape = cut(cut(box(), drill(30, 20, 20, 3, 25)), cone)
    (hole,) = body(shape)["features"]["holes"]
    (csk,) = hole["countersinks"]
    assert csk["angle"] == pytest.approx(90, abs=0.1)
    assert csk["diameter"] == pytest.approx(12, abs=1e-3)
    assert hole["bores"][0]["diameter"] == pytest.approx(6)


def test_two_separate_holes():
    shape = cut(cut(box(), drill(15, 20, 20, 3, 25)), drill(45, 20, 20, 4, 25))
    holes = body(shape)["features"]["holes"]
    assert sorted(h["bores"][0]["diameter"] for h in holes) == pytest.approx([6, 8])


def test_shaft_is_not_a_hole():
    boss = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, 20), gp_Dir(0, 0, 1)), 5, 10).Shape()
    res = body(BRepAlgoAPI_Fuse(box(), boss).Shape())
    assert res["features"]["holes"] == []


def test_filleted_box_edges():
    shape = box()
    mk = BRepFilletAPI_MakeFillet(shape)
    for e in all_edges(shape):
        mk.Add(2.0, e)
    res = body(mk.Shape())
    chains = res["features"]["filletChains"]
    assert chains, "expected fillet chains"
    assert all(c["radius"] == pytest.approx(2.0) for c in chains)
    assert all(c["convex"] in (True, None) for c in chains)
    assert res["features"]["holes"] == []
    assert res["features"]["chamferChains"] == []


def test_single_edge_fillet_length():
    shape = box()
    edge = next(e for e in all_edges(shape) if _is_x_edge_at(e, y=0, z=20))
    mk = BRepFilletAPI_MakeFillet(shape)
    mk.Add(3.0, edge)
    (chain,) = body(mk.Shape())["features"]["filletChains"]
    assert chain["radius"] == pytest.approx(3.0)
    assert chain["totalLength"] == pytest.approx(60, abs=1e-3)


def test_single_edge_chamfer():
    shape = box()
    edge = next(e for e in all_edges(shape) if _is_x_edge_at(e, y=0, z=20))
    mk = BRepFilletAPI_MakeChamfer(shape)
    mk.Add(2.0, edge)
    res = body(mk.Shape())
    (chain,) = res["features"]["chamferChains"]
    assert chain["maxWidth"] == pytest.approx(2.0 * math.sqrt(2), abs=1e-3)
    assert chain["totalLength"] == pytest.approx(60, abs=1e-3)
    assert res["features"]["filletChains"] == []


def test_chamfered_corners_of_a_bar():
    # A tall 10 x 10 bar with 1 mm chamfers on its long edges: the sides
    # between the chamfers also meet their neighbours at 45 degrees along
    # their long edges, but the narrow faces are the chamfers.
    shape = box(10, 10, 60)
    mk = BRepFilletAPI_MakeChamfer(shape)
    for e in all_edges(shape):
        if _is_z_edge(e):
            mk.Add(1.0, e)
    chains = body(mk.Shape())["features"]["chamferChains"]
    assert len(chains) == 4
    assert all(c["maxWidth"] == pytest.approx(math.sqrt(2), abs=1e-3) for c in chains)


def test_uneven_bevel():
    # A 10 degree bevel across a short block: its longest sides are the block's
    # ends, so it is found by its two parallel rails (10 + 80 = 90 degrees).
    tan = math.tan(math.radians(10))
    pts = [(0, 0), (40, 0), (40, 20), (15, 20), (0, 20 - 15 * tan)]
    wire = BRepBuilderAPI_MakePolygon()
    for y, z in pts + pts[:1]:
        wire.Add(gp_Pnt(0, y, z))
    profile = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    res = body(BRepPrimAPI_MakePrism(profile, gp_Vec(10, 0, 0)).Shape())
    (chain,) = res["features"]["chamferChains"]
    # As the SDK measures: length along the longest side, width across.
    assert chain["totalLength"] == pytest.approx(15 / math.cos(math.radians(10)), abs=1e-3)
    assert chain["maxWidth"] == pytest.approx(10, abs=1e-3)


def test_chamfer_width_across_its_ends():
    # A 2 mm chamfer on a block extruded at a slant: the chamfer face is a
    # parallelogram. The SDK measures the width across its end (2 * sqrt(2),
    # the profile's chamfer), not square to its long edges.
    pts = [(0, 0), (10, 0), (10, 8), (8, 10), (0, 10)]
    wire = BRepBuilderAPI_MakePolygon()
    for y, z in pts + pts[:1]:
        wire.Add(gp_Pnt(0, y, z))
    profile = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    res = body(BRepPrimAPI_MakePrism(profile, gp_Vec(40, 10, 0)).Shape())
    (chain,) = res["features"]["chamferChains"]
    assert chain["maxWidth"] == pytest.approx(2 * math.sqrt(2), abs=1e-6)
    assert chain["totalLength"] == pytest.approx(math.hypot(40, 10), abs=1e-6)


def test_squat_bevel_is_a_flat():
    # A 45 degree bevel 3 mm deep on a 5 mm tall corner (4.24 wide, 5 long):
    # too short for its width, the SDK lists it as a free flat, not a chamfer.
    shape = box(10, 10, 5)
    mk = BRepFilletAPI_MakeChamfer(shape)
    mk.Add(3.0, next(e for e in all_edges(shape) if _is_z_edge(e)))
    f = body(mk.Shape())["features"]
    assert f["chamferChains"] == []
    assert len(f["freeFlat"]) == 7 and not any(x["isChamfer"] for x in f["freeFlat"])


def test_strips_of_a_faceted_wall_are_no_chamfers():
    # A pocket round an island whose wall is 60 flat strips (turning 6
    # degrees at each edge, as a curve exported as facets): the strips are
    # walls of the pocket, not chamfers.
    poly = BRepBuilderAPI_MakePolygon()
    for k in range(60):
        a = 2 * math.pi * k / 60
        poly.Add(gp_Pnt(30 + 6 * math.cos(a), 20 + 6 * math.sin(a), 10))
    poly.Close()
    island = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, 11)).Shape()
    pocket = cut(BRepPrimAPI_MakeBox(gp_Pnt(10, 5, 10), 40, 30, 11).Shape(), island)
    f = body(cut(box(), pocket))["features"]
    assert f["chamferChains"] == []
    (milled,) = f["prismaticMilling"]
    assert len(milled["faceIds"]) == 1 + 4 + 60  # floor, outer walls, strips


def test_crossing_slots_with_rounded_floor_corners_are_a_pocket():
    # The floor runs smoothly into every wall and the walls share no
    # direction with it: a pocket all the same, not a bevel.
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    cross = BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(gp_Pnt(-1, 15, 10), 62, 10, 11).Shape(),
                             BRepPrimAPI_MakeBox(gp_Pnt(25, -1, 10), 10, 42, 11).Shape())
    cross.SimplifyResult()
    fillet = BRepFilletAPI_MakeFillet(cross.Shape())
    for edge in all_edges(cross.Shape()):
        c = BRepAdaptor_Curve(edge)
        a, b = c.Value(c.FirstParameter()), c.Value(c.LastParameter())
        at_end = all(p.X() in (-1, 61) for p in (a, b)) or all(p.Y() in (-1, 41) for p in (a, b))
        if a.Z() < 10.01 and b.Z() < 10.01 and not at_end:
            fillet.Add(2, edge)
    res = body(cut(box(), fillet.Shape()))
    (pocket,) = res["features"]["prismaticMilling"]
    assert len(pocket["faceIds"]) >= 1 + 8 + 8  # floor, walls, rounded corners
    assert res["features"]["endMilling"] == []
    assert res["unrecognized"] == []


def test_ball_standing_on_a_face_is_unrecognized():
    # A shallow dome in two halves: they run smoothly into each other only, so it
    # blends nothing and needs a ball end mill. It goes for review.
    def half(sign):
        axes = gp_Ax2(gp_Pnt(30, 20, 17), gp_Dir(0, 0, 1), gp_Dir(sign, 0, 0))
        return BRepPrimAPI_MakeSphere(axes, 5, math.pi).Shape()
    dome = BRepAlgoAPI_Fuse(half(1), half(-1)).Shape()
    res = body(BRepAlgoAPI_Fuse(box(), dome).Shape())
    assert res["features"]["filletChains"] == []
    assert len(res["unrecognized"]) == 2


def _is_z_edge(edge):
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    c = BRepAdaptor_Curve(edge)
    a, b = c.Value(c.FirstParameter()), c.Value(c.LastParameter())
    return abs(a.X() - b.X()) < 1e-9 and abs(a.Y() - b.Y()) < 1e-9


def _is_x_edge_at(edge, y, z):
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    c = BRepAdaptor_Curve(edge)
    a, b = c.Value(c.FirstParameter()), c.Value(c.LastParameter())
    return all(abs(p.Y() - y) < 1e-6 and abs(p.Z() - z) < 1e-6 for p in (a, b))
