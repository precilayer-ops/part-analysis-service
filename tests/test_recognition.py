"""Recognition on solids built in code, where the true features are known."""
import math

import pytest
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
                                BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeWire,
                                BRepBuilderAPI_NurbsConvert)
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone,
                             BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeSphere)
from OCP.GeomAPI import GeomAPI_PointsToBSpline
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Circ, gp_Dir, gp_Pnt, gp_Vec

from featrec import geom
from featrec.aag import AAG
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


def test_tapered_hole():
    # Cones only: a hole, with no bore and no bottom.
    taper = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 20), DOWN), 6, 4, 20).Shape()
    (hole,) = body(cut(box(), taper))["features"]["holes"]
    assert hole["bores"] == [] and hole["bottom"] is None and not hole["fullyRecognized"]
    (sink,) = hole["countersinks"]
    assert sink["diameter"] == pytest.approx(12, abs=1e-3) and sink["depth"] == pytest.approx(20, abs=1e-3)


def test_touching_cones_are_one_countersink():
    # Two tapers meeting at a waist, the upper one wider at its mouth.
    top = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 20), DOWN), 9, 4, 5).Shape()
    low = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 15), DOWN), 4, 6, 15).Shape()
    (hole,) = body(cut(cut(box(), top), low))["features"]["holes"]
    (sink,) = hole["countersinks"]
    assert sink["faceIds"] == hole["faceIds"] and len(sink["faceIds"]) == 2
    assert sink["diameter"] == pytest.approx(18, abs=1e-3) and sink["angle"] == pytest.approx(90, abs=0.1)


def test_tapered_nose_round_a_hole_is_not_part_of_it():
    # A boss tapering towards its bored end: the ring between is no floor.
    nose = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 20), gp_Dir(0, 0, 1)), 8, 6, 15).Shape()
    shape = cut(BRepAlgoAPI_Fuse(box(), nose).Shape(), drill(30, 20, 35, 3, 40))
    (hole,) = body(shape)["features"]["holes"]
    assert len(hole["faceIds"]) == 1 and hole["bottom"] is None
    assert hole["totalDepth"] == pytest.approx(35, abs=1e-3)


def test_two_separate_holes():
    shape = cut(cut(box(), drill(15, 20, 20, 3, 25)), drill(45, 20, 20, 4, 25))
    holes = body(shape)["features"]["holes"]
    assert sorted(h["bores"][0]["diameter"] for h in holes) == pytest.approx([6, 8])


def test_hole_across_a_crossing_bore_is_one_hole():
    crossing = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-1, 20, 10), gp_Dir(1, 0, 0)), 5, 62).Shape()
    holes = body(cut(cut(box(), crossing), drill(30, 20, 20, 2, 25)))["features"]["holes"]
    assert sorted(len(h["faceIds"]) for h in holes) == [1, 2]
    (bore,) = next(h["bores"] for h in holes if len(h["faceIds"]) == 2)
    assert bore["diameter"] == pytest.approx(4) and bore["depth"] == pytest.approx(20, abs=1e-3)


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


def bevelled_block(width, degrees):
    """A 40 x 20 mm block with a bevel 15 mm long across its top corner."""
    pts = [(0, 0), (40, 0), (40, 20), (15, 20), (0, 20 - 15 * math.tan(math.radians(degrees)))]
    wire = BRepBuilderAPI_MakePolygon()
    for y, z in pts + pts[:1]:
        wire.Add(gp_Pnt(0, y, z))
    profile = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    return BRepPrimAPI_MakePrism(profile, gp_Vec(width, 0, 0)).Shape()


def test_uneven_bevel():
    # A 10 degree bevel across a short block: its longest sides are the block's
    # ends, so it is found by its two parallel rails (10 + 80 = 90 degrees).
    res = body(bevelled_block(10, 10))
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


@pytest.mark.parametrize("width, degrees", [(14, 10), (10, 4)])
def test_squat_or_slight_uneven_bevel_is_a_flat(width, degrees):
    f = body(bevelled_block(width, degrees))["features"]
    assert f["chamferChains"] == []
    assert len(f["freeFlat"]) == 7


def test_flat_cut_on_a_round_end_is_no_chamfer():
    # A block's round end (15 mm radius) cut to a flat on the bounding box:
    # the flat meets the round at 37 degrees on both sides.
    end = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(40, 15, 0), gp_Dir(0, 0, 1)), 15, 60).Shape()
    lug = BRepAlgoAPI_Fuse(box(40, 30, 60), end).Shape()
    f = body(cut(lug, BRepPrimAPI_MakeBox(gp_Pnt(52, -1, -1), 10, 32, 62).Shape()))["features"]
    assert f["chamferChains"] == []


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


def rounded(shape, radius, wanted):
    """The shape with the edges whose ends both satisfy `wanted` rounded."""
    fillet = BRepFilletAPI_MakeFillet(shape)
    for edge in all_edges(shape):
        c = BRepAdaptor_Curve(edge)
        if wanted(c.Value(c.FirstParameter()), c.Value(c.LastParameter())):
            fillet.Add(radius, edge)
    return fillet.Shape()


def test_rounded_tooth_tip_is_one_pocket():
    # Two slots through a plate with a tooth between them, its tip two
    # quarter rounds that meet: milled as one, not as fillets.
    def p(x, y):
        return gp_Pnt(x, y, 0)
    path = [p(28, 38), p(28, 20), p(18, 20), p(18, 40), p(0, 40), p(0, 0), p(60, 0), p(60, 40), p(42, 40),
            p(42, 20), p(32, 20), p(32, 38)]
    wire = BRepBuilderAPI_MakeWire()
    for a, b in zip(path, path[1:]):
        wire.Add(BRepBuilderAPI_MakeEdge(a, b).Edge())
    for a, b in (((32, 38), (30, 40)), ((30, 40), (28, 38))):
        axes = gp_Ax2(p(30, 38), gp_Dir(0, 0, 1))
        wire.Add(BRepBuilderAPI_MakeEdge(gp_Circ(axes, 2), p(*a), p(*b)).Edge())
    face = BRepBuilderAPI_MakeFace(wire.Wire()).Face()
    res = body(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, 10)).Shape())
    f = res["features"]
    assert f["filletChains"] == [] and f["sideMilling"] == []
    assert sorted(len(p["faceIds"]) for p in f["prismaticMilling"]) == [2, 3, 3]


def test_round_between_two_steps_joins_them():
    # A plate's corner cut back in two steps, every corner rounded: one
    # outline, cut in one go.
    plate = cut(box(60, 40, 10), BRepPrimAPI_MakeBox(gp_Pnt(20, 28, -1), 41, 13, 12).Shape())
    plate = cut(plate, BRepPrimAPI_MakeBox(gp_Pnt(40, 14, -1), 21, 15, 12).Shape())
    f = body(rounded(plate, 3, lambda a, b: _is_vertical(a, b) and any(
        abs(a.X() - x) + abs(a.Y() - y) < 1e-6 for x, y in ((20, 28), (40, 28), (40, 14)))))["features"]
    assert f["filletChains"] == [] and f["sideMilling"] == []
    assert [len(p["faceIds"]) for p in f["prismaticMilling"]] == [4 + 3]


def _slotted_plate(open_side):
    """A plate with a slot through it, 10 wide with round ends or open at
    one side, the edges of its mouth on the top face rounded."""
    y = 21 if open_side else 10
    slot = BRepPrimAPI_MakeBox(gp_Pnt(25, 20, -1), 10, y, 12).Shape()
    slot = rounded(slot, 4, lambda a, b: _is_vertical(a, b) and (not open_side or a.Y() < 21))
    plate = cut(box(60, 40, 10), slot)
    return rounded(plate, 1, lambda a, b: min(a.Z(), b.Z()) > 9.99 and all(
        24 < p.X() < 36 and p.Y() > 19 for p in (a, b)) and not (a.Y() > 39.9 and b.Y() > 39.9))


def test_rounded_mouth_of_an_open_slot_goes_with_it():
    f = body(_slotted_plate(open_side=True))["features"]
    (slot,) = f["prismaticMilling"]
    assert f["sideMilling"] == []
    assert len(slot["faceIds"]) == 5 + 3  # walls and corners, and the round along each wall
    assert [len(c["faceIds"]) for c in slot["configurations"][-3:]] == [2, 2, 2]  # each wall with its round


def test_rounded_mouth_of_a_closed_opening_is_fillets():
    f = body(_slotted_plate(open_side=False))["features"]
    (slot,) = f["prismaticMilling"]
    assert len(slot["faceIds"]) == 8
    assert len(f["filletChains"]) == 8  # four along the walls, four round the corners
    assert f["sideMilling"] == []  # (no tool passes along them)


def test_chamfer_that_stops_short_makes_a_step():
    # A chamfer along half an edge ends in a small face square to it.
    wedge = BRepBuilderAPI_MakePolygon(gp_Pnt(-1, -1, 21), gp_Pnt(-1, 4, 21), gp_Pnt(-1, -1, 16), True)
    wedge = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wedge.Wire()).Face(), gp_Vec(31, 0, 0)).Shape()
    res = body(cut(box(), wedge))
    f = res["features"]
    assert len(f["chamferChains"]) == 1
    (step,) = f["shoulders"]
    assert [s["faceId"] for s in step["primary"]["faces"]] == f["chamferChains"][0]["faceIds"]
    assert len(step["secondary"]["faces"]) == 1
    assert res["unrecognized"] == []


def _wavy(z, height, scale=1.0):
    """A prism whose outline is three straight sides and a spline, 24 x 14;
    with a scale other than 1 its top is that much smaller."""
    def outline(z, k):
        def p(x, y):
            return gp_Pnt(30 + k * (x - 30), 20 + k * (y - 20), z)
        points = TColgp_Array1OfPnt(1, 5)
        for i, (x, y) in enumerate(((18, 27), (24, 25), (30, 28), (36, 25), (42, 27)), 1):
            points.SetValue(i, p(x, y))
        wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(points).Curve()).Edge())
        for a, b in (((42, 27), (42, 13)), ((42, 13), (18, 13)), ((18, 13), (18, 27))):
            wire.Add(BRepBuilderAPI_MakeEdge(p(*a), p(*b)).Edge())
        return wire.Wire()
    if scale == 1.0:
        return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline(z, 1)).Face(), gp_Vec(0, 0, height)).Shape()
    loft = BRepOffsetAPI_ThruSections(True, True)
    loft.AddWire(outline(z, 1))
    loft.AddWire(outline(z + height, scale))
    return loft.Shape()


def test_spline_wall_of_a_pocket():
    res = body(cut(box(), _wavy(10, 11)))
    (pocket,) = res["features"]["prismaticMilling"]
    assert len(pocket["faceIds"]) == 5
    (config,) = pocket["configurations"]
    assert len(config["walls"]) == 4
    (spline,) = [w for w in config["walls"] if w["maxConcaveCurvature"] is not None]
    assert spline["accessibleSideMillingAxes"] == [[0, 0, 1]] and spline["maxHeight"] == pytest.approx(10)
    assert res["unrecognized"] == []
    assert res["summary"]["num3dMilledFaces"] == 0


def test_pocket_with_a_tapering_spline_wall_goes_for_review():
    # No straight cut makes the wall.
    res = body(cut(box(), _wavy(10, 11, 1.2)))
    assert res["unrecognized"] != []


def test_spline_side_of_a_plate_is_side_milled():
    res = body(_wavy(0, 10))
    assert len(res["features"]["sideMilling"]) == 1
    assert res["unrecognized"] == []


def test_chamfered_rim_of_a_boss():
    boss = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, 20), gp_Dir(0, 0, 1)), 6, 8).Shape()
    rim = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(30, 20, 28), gp_Dir(0, 0, 1)), 6, 5, 1).Shape()
    res = body(BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(box(), boss).Shape(), rim).Shape())
    (chain,) = res["features"]["chamferChains"]
    assert chain["maxWidth"] == pytest.approx(math.sqrt(2), abs=1e-3)
    assert chain["totalLength"] == pytest.approx(2 * math.pi * 6, abs=1e-3)
    assert res["unrecognized"] == []


def test_overlapping_counterbores_are_one_pocket():
    bores = BRepAlgoAPI_Fuse(drill(25, 20, 20, 6, 5), drill(35, 20, 20, 6, 5))
    bores.SimplifyResult()
    shape = cut(box(), bores.Shape())
    for x in (25, 35):
        shape = cut(shape, drill(x, 20, 20, 2.5, 25))
    res = body(shape)
    assert [len(h["faceIds"]) for h in res["features"]["holes"]] == [1, 1]
    (pocket,) = res["features"]["prismaticMilling"]
    assert [len(c["bottomFaces"]) for c in pocket["configurations"]] == [1]
    assert res["unrecognized"] == []


def test_spline_patch_rolled_with_a_ball():
    # The rounded rim of a disc as a spline: the track of a 2 mm ball, not
    # of a 3 mm one.
    disc = BRepPrimAPI_MakeCylinder(10, 8).Shape()
    fillet = BRepFilletAPI_MakeFillet(disc)
    for edge in all_edges(disc):
        if BRepAdaptor_Curve(edge).IsClosed():
            fillet.Add(2, edge)
    solid = extract_solids(fillet.Shape())[0]
    aag = AAG(solid)
    rim = next(aag.face(f) for f in aag.ids() if aag.kinds[f] == geom.TORUS)
    patch = TopoDS.Face_s(BRepBuilderAPI_NurbsConvert(rim).Shape())
    assert geom.surface_kind(patch) == geom.FREEFORM
    assert geom.rolled(patch, 2) == "out"
    assert geom.rolled(patch, 3) is None


def _is_vertical(a, b):
    return abs(a.X() - b.X()) < 1e-9 and abs(a.Y() - b.Y()) < 1e-9


def _is_z_edge(edge):
    c = BRepAdaptor_Curve(edge)
    return _is_vertical(c.Value(c.FirstParameter()), c.Value(c.LastParameter()))


def _is_x_edge_at(edge, y, z):
    c = BRepAdaptor_Curve(edge)
    a, b = c.Value(c.FirstParameter()), c.Value(c.LastParameter())
    return all(abs(p.Y() - y) < 1e-6 and abs(p.Z() - z) < 1e-6 for p in (a, b))
