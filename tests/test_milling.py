"""Milling faces on blocks built in code."""
import math
from types import SimpleNamespace

import pytest
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_NurbsConvert
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder,
                             BRepPrimAPI_MakePrism)
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec

from featrec import blends, export, geom, milled, milling, summary
from featrec.aag import AAG
from featrec.loader import extract_solids
from featrec.pipeline import inspect_body


def box(x, y, z, dx, dy, dz):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()


def features(shape):
    return inspect_body(extract_solids(shape)[0])[1]["features"]


def test_plain_block_is_six_free_flats():
    f = features(box(0, 0, 0, 60, 40, 10))
    assert len(f["freeFlat"]) == 6
    assert f["prismaticMilling"] == [] and f["shoulders"] == []


def test_free_flat_contour_and_access():
    # A 60 x 40 platform top with a 20 x 10 pocket in it; across a slot on
    # its -x side a wall rises above it and blocks side milling along -x only.
    base = BRepAlgoAPI_Fuse(box(-10, 0, -5, 70, 40, 5), box(0, 0, 0, 60, 40, 10)).Shape()
    block = BRepAlgoAPI_Fuse(base, box(-10, 0, 0, 5, 40, 20)).Shape()
    f = features(BRepAlgoAPI_Cut(block, box(20, 15, 5, 20, 10, 10)).Shape())
    (top,) = [x for x in f["freeFlat"] if x["normalAxis"] == [0, 0, 1] and x["area"] > 2000]
    assert top["area"] == pytest.approx(60 * 40 - 20 * 10)
    assert top["outerContourArea"] == pytest.approx(60 * 40)  # the pocket's opening filled
    assert top["outerContourLength"] == pytest.approx(200)
    assert sorted([top["uLength"], top["vLength"]]) == [pytest.approx(40), pytest.approx(60)]
    assert top["endMillingAccessible"]
    axes = top["accessibleSideMillingAxes"]
    assert [-1, 0, 0] not in axes and len(axes) == 3


def test_ring_face_is_reached():
    # The 3 x 3 sample grid falls in the ring's hole: a finer one finds it.
    tube = BRepAlgoAPI_Cut(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 20, 10).Shape(),
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 18, 12).Shape()).Shape()
    plate = box(-30, -30, -5, 60, 60, 5)
    f = features(BRepAlgoAPI_Fuse(plate, tube).Shape())
    (ring,) = [x for x in f["freeFlat"] if x["normalAxis"] == [0, 0, 1] and x["area"] < 300]
    assert ring["endMillingAccessible"]


def test_side_milling_face():
    # A quarter round on a vertical edge of the block.
    block = box(0, 0, 0, 60, 40, 10)
    mk = BRepFilletAPI_MakeFillet(block)
    exp = TopExp_Explorer(block, TopAbs_EDGE)
    while exp.More():
        e = TopoDS.Edge_s(exp.Current())
        c = BRep_Tool.Curve_s(e, 0, 1)
        a, b = c.Value(0).Coord(), c.Value(1).Coord()
        if a[:2] == (60.0, 40.0) and b[:2] == (60.0, 40.0):
            mk.Add(5, e)
        exp.Next()
    (side,) = features(mk.Shape())["sideMilling"]
    assert side["contourLength"] == pytest.approx(5 * math.pi / 2)
    assert side["maxHeight"] == pytest.approx(10)
    assert sorted(side["accessibleSideMillingAxes"]) == [[0, 0, -1], [0, 0, 1]]


def test_closed_pocket():
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(10, 10, 4, 30, 20, 10)).Shape())
    (pocket,) = f["prismaticMilling"]
    (config,) = pocket["configurations"]
    assert config["axis"] == [0, 0, 1]
    assert config["depth"] == pytest.approx(6)
    (bottom,) = config["bottomFaces"]
    assert bottom["area"] == pytest.approx(600)
    assert (bottom["maxLength"], bottom["maxWidth"]) == (pytest.approx(30), pytest.approx(20))
    assert sum(w["area"] for w in config["walls"]) == pytest.approx(2 * (30 + 20) * 6)
    assert len(f["freeFlat"]) == 6  # the top keeps its plane, now with a hole in it
    # Each wall looks at the opposite one, 30 or 20 away (less the SDK's 0.05).
    walls = sorted((w["contourLength"], w["maxHeight"], w["oppositeFaceDistance"])
                   for w in config["walls"])
    assert walls == [(pytest.approx(20), pytest.approx(6), pytest.approx(29.95))] * 2 + [
        (pytest.approx(30), pytest.approx(6), pytest.approx(19.95))] * 2
    assert config["clearance"] == pytest.approx(19.95)
    assert bottom["outerContourLength"] == pytest.approx(100)
    assert len(bottom["walls"]) == 4 and bottom["maxConcaveCurvature"] is None
    assert config["filletChains"] == []


def test_open_step_is_a_shoulder():
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(-1, 30, 5, 62, 11, 6)).Shape())
    (shoulder,) = f["shoulders"]
    areas = sorted([shoulder["primary"]["faces"][0]["area"], shoulder["secondary"]["faces"][0]["area"]])
    assert areas == [pytest.approx(60 * 5), pytest.approx(60 * 10)]
    assert f["prismaticMilling"] == []


def test_through_slot_has_floor_axis():
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(-1, 15, 4, 62, 10, 7)).Shape())
    (pocket,) = f["prismaticMilling"]
    assert [c["axis"] for c in pocket["configurations"]] == [[0, 0, 1]]
    assert [b["area"] for b in pocket["configurations"][0]["bottomFaces"]] == [pytest.approx(600)]


def test_boss_on_a_plate_is_a_shaft():
    boss = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(20, 20, 10), gp_Dir(0, 0, 1)), 6, 15).Shape()
    (shaft,) = features(BRepAlgoAPI_Fuse(box(0, 0, 0, 60, 40, 10), boss).Shape())["shafts"]
    assert shaft["diameter"] == pytest.approx(12)
    assert shaft["length"] == pytest.approx(15)
    assert shaft["axis"] == pytest.approx([0, 0, 1])


def test_milled_faces_three_axes():
    # A block with a pocket and a drilled hole: every plane is listed, the
    # hole's faces are not.
    block = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(10, 10, 4, 30, 20, 10)).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 20, -1), gp_Dir(0, 0, 1)), 3, 12).Shape()
    f = features(BRepAlgoAPI_Cut(block, hole).Shape())
    faces = {x["faceId"]: x for x in f["milledFaces3Axes"]}
    (hole_feature,) = f["holes"]
    assert not set(hole_feature["faceIds"]) & set(faces)
    assert len(faces) == 11 and all(x["surfaceType"] == "plane" for x in faces.values())
    (bottom,) = f["prismaticMilling"][0]["configurations"][0]["bottomFaces"]
    floor = faces[bottom["faceId"]]
    assert [a["type"] for a in floor["millingAxes"]] == ["endMilling"] + ["sideMilling"] * 4
    assert floor["millingAxes"][0] == {"type": "endMilling", "millingAxis": [0, 0, 1],
                                       "isMachinable": True, "isAccessible": True}
    assert not any(a["isMachinable"] for a in floor["millingAxes"][1:])  # a floor is end milled
    assert floor["clearance"] is None and set(floor["pointDepths"]) == {6.0}
    wall = faces[bottom["walls"][0]]
    assert wall["localDepth"] == pytest.approx(6)
    assert round(wall["clearance"], 6) in (20, 30)  # the opposite wall


def test_configuration_without_an_axis():
    # A pocket with no plane or cylinder has no tool axis (seen on a 24,000
    # face part): its walls get no height or length rather than failing.
    solid = extract_solids(box(0, 0, 0, 60, 40, 10))[0]
    aag = AAG(solid)
    config = milling._configuration(aag, milling.Rays(aag), set(aag.ids()), None, False)
    assert config["axis"] is None and config["bottomFaces"] == [] and config["depth"] == 0
    assert [(w["maxHeight"], w["contourLength"]) for w in config["walls"]] == [(0, 0)] * 6
    # Its walls are milled along no side axis.
    found = {"prismaticMilling": [{"faceIds": sorted(aag.ids()), "configurations": [config]}], "shoulders": []}
    faces = milled.recognize(aag, export.face_meshes(solid), summary.bounding_box(solid), found, set())
    assert len(faces) == 6 and not any(a["isMachinable"] for f in faces for a in f["millingAxes"]
                                       if a["type"] == "sideMilling")


def chamfer(shape, distance, pick):
    """The shape with every edge whose two end points satisfy pick chamfered."""
    mk = BRepFilletAPI_MakeChamfer(shape)
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        ends = [BRep_Tool.Pnt_s(v) for v in (TopExp.FirstVertex_s(edge), TopExp.LastVertex_s(edge))]
        if all(pick(p) for p in ends):
            mk.Add(distance, edge)
        exp.Next()
    return mk.Shape()


def test_chamfer_round_a_pocket_opening_is_no_free_flat():
    # A 20 x 10 pocket with rounded corners and its rim chamfered, and one
    # outer top edge chamfered: the rim's flat chamfers have no concave edge,
    # but only the outer chamfer is a free flat (as in the SDK).
    block = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(20, 15, 5, 20, 10, 10)).Shape()
    rounded = BRepFilletAPI_MakeFillet(block)
    exp = TopExp_Explorer(block, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        a, b = (BRep_Tool.Pnt_s(v) for v in (TopExp.FirstVertex_s(edge), TopExp.LastVertex_s(edge)))
        if abs(a.X() - b.X()) < 1e-6 and abs(a.Y() - b.Y()) < 1e-6 and min(a.Z(), b.Z()) > 4.99:
            rounded.Add(2, edge)  # the pocket's four corners
        exp.Next()
    rim = chamfer(rounded.Shape(), 1, lambda p: p.Z() > 9.99 and 19.99 < p.X() < 40.01 and 14.99 < p.Y() < 25.01)
    f = features(chamfer(rim, 1, lambda p: p.Z() > 9.99 and p.Y() < 0.01))
    chamfers = {i for c in f["chamferChains"] for i in c["faceIds"]}
    flats = [x for x in f["freeFlat"] if x["faceId"] in chamfers]
    assert len(flats) == 1 and flats[0]["isChamfer"]
    assert flats[0]["normalAxis"][1] < 0  # the outer one, on the -y side


def test_narrow_slit_mouth_joins_its_pocket():
    # A plate slit from its +x edge: a 2 mm wide mouth (no tool reaches its
    # walls along their normals) with chamfered outer edges, opening into a
    # 6 mm slot with a rounded end. The mouth's walls and chamfers belong to
    # the slot's pocket, not to the free flats (as in the SDK).
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(50, 19, -1, 11, 2, 12)).Shape()
    plate = BRepAlgoAPI_Cut(plate, box(35, 17, -1, 15, 6, 12)).Shape()
    end = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(35, 20, -1), gp_Dir(0, 0, 1)), 3, 12).Shape()
    slit = chamfer(BRepAlgoAPI_Cut(plate, end).Shape(), 0.5,
                   lambda p: p.X() > 59.99 and 18.99 < p.Y() < 21.01)
    f = features(slit)
    (pocket,) = f["prismaticMilling"]
    # the round end, two slot walls, two shoulders, two mouth walls, two chamfers
    assert len(pocket["faceIds"]) == 9
    # The plate's six sides, its +x side cut in two by the slit.
    assert sorted(x["normalAxis"] for x in f["freeFlat"]) == sorted(
        [[1, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])


def test_chamfer_joins_an_open_cut_beside_its_shorter_wall():
    # A round-ended slot open at the +x side, one wall 30 mm long and the
    # other 20, both mouths chamfered: the SDK cuts only the shorter wall's
    # chamfer with it.
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), box(50, 20, -1, 11, 21, 12)).Shape()
    plate = BRepAlgoAPI_Cut(plate, stadium(30, 70, 20, 4, -1, 11)).Shape()
    f = features(chamfer(plate, 1, lambda p: p.X() > 49.99 and 15.99 < p.Y() < 24.01))
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == 4  # the round end, two walls and a chamfer
    (flat,) = [x for x in f["freeFlat"] if x["isChamfer"]]
    assert flat["normalAxis"][1] > 0  # the longer wall's, below the slot
    assert flat["faceId"] not in pocket["faceIds"]


@pytest.mark.parametrize("size, in_pocket", [(5, True), (8, False)])
def test_blunt_bevel_beside_an_open_cut(size, in_pocket):
    # A round-ended slot through a 4 mm plate, its walls 10 mm long and its
    # mouth bevelled by flats too wide for chamfers: cut with it, unless they
    # dwarf what is left of its walls.
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 60, 4), stadium(50, 70, 30, 5, -1, 5)).Shape()
    f = features(chamfer(plate, size, lambda p: p.X() > 59.99 and 24.99 < p.Y() < 35.01))
    assert f["chamferChains"] == []
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == (5 if in_pocket else 3)
    assert len(f["freeFlat"]) == (7 if in_pocket else 9)


def test_round_end_is_a_fillet_and_side_milling():
    bar = BRepAlgoAPI_Fuse(box(0, -5, 0, 40, 10, 6), BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(40, 0, 0), gp_Dir(0, 0, 1), gp_Dir(0, -1, 0)), 5, 6, math.pi).Shape()).Shape()
    unify = ShapeUpgrade_UnifySameDomain(bar)
    unify.Build()
    f = features(unify.Shape())
    (end,), (fillet,) = f["sideMilling"], f["filletChains"]
    assert fillet["faceIds"] == [end["faceId"]] and fillet["convex"]
    assert fillet["contourLength"] == pytest.approx(5 * math.pi)


def test_chamfers_round_an_inside_corner_are_no_free_flats():
    # An L-shaped plate with its inside corner rounded and chamfered.
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 40, 40, 10), box(20, 20, -1, 21, 21, 12)).Shape()
    plate = round_edges(plate, 3, lambda p: abs(p.X() - 20) < 0.01 and abs(p.Y() - 20) < 0.01)
    f = features(chamfer(plate, 1, lambda p: p.Z() > 9.99 and p.X() > 19.99 and p.Y() > 19.99))
    assert len(f["chamferChains"]) == 3
    assert not any(x["isChamfer"] for x in f["freeFlat"])


def prism(points, along):
    """A polygon of points swept along a vector."""
    wire = BRepBuilderAPI_MakePolygon()
    for p in points:
        wire.Add(gp_Pnt(*p))
    wire.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(wire.Wire()).Face(), gp_Vec(*along)).Shape()


def test_notch_with_bevelled_inside_corners_is_one_pocket():
    notch = prism([(20, -1, 21), (20, -1, 9), (21, -1, 8), (39, -1, 8), (40, -1, 9), (40, -1, 21)], (0, 42, 0))
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 20), notch).Shape())
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == 3  # the floor and the two walls
    assert len(f["chamferChains"]) == 2 and f["endMilling"] == []


def test_corner_where_three_chamfers_end_is_a_chamfer():
    links = {1: [2, 3, 4, 5]}
    aag = SimpleNamespace(kinds={1: geom.PLANE}, neighbors=lambda f: dict.fromkeys(links[f]))
    ends = {f: {"sides": [8, 9]} for f in (2, 3, 4)}
    assert blends._mitre(aag, 1, ends)
    assert not blends._mitre(aag, 1, {**ends, 4: {"sides": [1, 9]}})  # a face one of them bevels
    assert not blends._mitre(aag, 1, {f: ends[f] for f in (2, 3)})


def test_flats_beside_a_round_notch_go_with_it():
    mouth = prism([(27, 8, -1), (33, 8, -1), (42, -1, -1), (18, -1, -1)], (0, 0, 10))
    notch = BRepAlgoAPI_Fuse(mouth, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 8, -1), gp_Dir(0, 0, 1)), 3, 10).Shape())
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 7.5), notch.Shape()).Shape())
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == 3  # the arc and the two flats at its mouth
    assert f["sideMilling"] == [] and len(f["freeFlat"]) == 7


def test_recess_running_smoothly_into_a_pocket_stays_apart():
    # A deep slot whose side goes on, above, as the round wall of a shallower pocket.
    shallow = BRepAlgoAPI_Common(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, -8, 12), gp_Dir(0, 0, 1)), 13, 10).Shape(),
        box(10, -30, 12, 30, 60, 10)).Shape()
    block = BRepAlgoAPI_Cut(box(-30, -30, 0, 70, 50, 20), stadium(-10, 10, 0, 5, 5, 21)).Shape()
    merged = ShapeUpgrade_UnifySameDomain(BRepAlgoAPI_Cut(block, shallow).Shape())
    merged.Build()
    f = features(merged.Shape())
    deep, wide = sorted(f["prismaticMilling"], key=lambda p: -len(p["faceIds"]))
    assert not set(deep["faceIds"]) & set(wide["faceIds"])
    assert [len(p["configurations"][0]["bottomFaces"]) for p in (deep, wide)] == [1, 1]


def stadium(x0, x1, y, r, z0, z1):
    """A slot with round ends (centres x0 and x1, half width r) from z0 to z1."""
    body = box(x0, y - r, z0, x1 - x0, 2 * r, z1 - z0)
    for x, inward in ((x0, 1), (x1, -1)):  # (seams inside the box)
        end = gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1), gp_Dir(inward, 0, 0))
        body = BRepAlgoAPI_Fuse(body, BRepPrimAPI_MakeCylinder(end, r, z1 - z0).Shape()).Shape()
    return body


def bore(x, y, r, z0, z1):
    axis = gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1), gp_Dir(1 if x < 30 else -1, 0, 0))
    return BRepPrimAPI_MakeCylinder(axis, r, z1 - z0).Shape()


def test_slot_across_a_bore_is_one_pocket():
    # A 4 mm slot through a plate, crossing a 16 mm bore: the bore's two arcs
    # each meet both ends of the slot, and the SDK cuts it all as one pocket.
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), bore(30, 20, 8, -1, 11)).Shape()
    f = features(BRepAlgoAPI_Cut(plate, stadium(15, 45, 20, 2, -1, 11)).Shape())
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == 8  # two arcs, and each end's two walls and round
    assert len(f["freeFlat"]) == 6


def test_clamp_bore_with_relief_slot_stays_apart():
    # A bore slit to the plate's -x edge (2 mm, its walls out of a tool's
    # reach) with a 1 mm relief slot opposite: each half of the bore takes the
    # slit wall next to it, and the relief is a pocket of its own (as in the SDK).
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 12), bore(30, 20, 5, -1, 13)).Shape()
    plate = BRepAlgoAPI_Cut(plate, box(-1, 19, -1, 31, 2, 14)).Shape()
    f = features(BRepAlgoAPI_Cut(plate, box(30, 19.5, -1, 6, 1, 14)).Shape())
    assert sorted(len(p["faceIds"]) for p in f["prismaticMilling"]) == [2, 2, 3]


def test_bevel_between_two_slots_is_end_milling():
    # An 8 mm slot from below whose top narrows at 45 degrees into a 4 mm
    # slot through the rest of the plate. The bevel meets the wide slot's
    # walls in 45-degree concave edges: it is no part of either pocket, and
    # its two flat sides are end milled (as in the SDK).
    outline = BRepBuilderAPI_MakePolygon()
    for y, z in ((16, -1), (24, -1), (24, 5), (22, 7), (18, 7), (16, 5)):
        outline.Add(gp_Pnt(20, y, z))
    outline.Close()
    wide = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(), gp_Vec(20, 0, 0)).Shape()
    for x, inward in ((20, 1), (40, -1)):
        wide = BRepAlgoAPI_Fuse(wide, bore(x, 20, 4, -1, 5)).Shape()
        cone = gp_Ax2(gp_Pnt(x, 20, 5), gp_Dir(0, 0, 1), gp_Dir(inward, 0, 0))
        wide = BRepAlgoAPI_Fuse(wide, BRepPrimAPI_MakeCone(cone, 4, 2, 2).Shape()).Shape()
    plate = BRepAlgoAPI_Cut(box(0, 0, 0, 60, 40, 10), wide).Shape()
    f = features(BRepAlgoAPI_Cut(plate, stadium(20, 40, 20, 2, 6, 11)).Shape())
    assert sorted(len(p["faceIds"]) for p in f["prismaticMilling"]) == [4, 4]
    assert [e["area"] for e in f["endMilling"]] == [pytest.approx(20 * 2 * math.sqrt(2))] * 2


def flared_slot(fillet):
    """A slot along x open at the plate's +x end, its floor ramping down 10
    degrees there and its walls flaring out 10 degrees towards the end (as
    on 085DAP1020); with fillet, its walls are rounded at the floor."""
    tan = math.tan(math.radians(10))
    plate = BRepAlgoAPI_Cut(box(0, 0, -7, 100, 74, 13), box(11.3, 6.5, 0, 100, 61, 7)).Shape()
    outline = BRepBuilderAPI_MakePolygon()  # the flared end, from x = 77.3
    for x, y in ((77.3, 6.5), (77.3, 67.5), (101, 67.5 + 23.7 * tan), (101, 6.5 - 23.7 * tan)):
        outline.Add(gp_Pnt(x, y, -3))
    outline.Close()
    flare = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(), gp_Vec(0, 0, 10)).Shape()
    plate = BRepAlgoAPI_Cut(plate, BRepAlgoAPI_Common(flare, box(76, -20, 0, 40, 120, 7)).Shape()).Shape()
    ramp = BRepBuilderAPI_MakePolygon()
    for x, z in ((88.7, 0), (101, 0), (101, -12.3 * tan)):
        ramp.Add(gp_Pnt(x, -20, z))
    ramp.Close()
    wedge = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(ramp.Wire()).Face(), gp_Vec(0, 120, 0)).Shape()
    plate = BRepAlgoAPI_Cut(plate, BRepAlgoAPI_Common(wedge, flare).Shape()).Shape()
    unify = ShapeUpgrade_UnifySameDomain(plate, True, True, False)
    unify.Build()
    plate = unify.Shape()
    if fillet:
        mk = BRepFilletAPI_MakeFillet(plate)
        exp = TopExp_Explorer(plate, TopAbs_EDGE)
        while exp.More():
            edge = TopoDS.Edge_s(exp.Current())
            a, b = (BRep_Tool.Pnt_s(v) for v in (TopExp.FirstVertex_s(edge), TopExp.LastVertex_s(edge)))
            if (abs(a.Z()) < 1e-6 and abs(b.Z()) < 1e-6 and abs(a.Y() - b.Y()) < 1e-6
                    and min(abs(a.Y() - 6.5), abs(a.Y() - 67.5)) < 1e-6 and min(a.X(), b.X()) > 11):
                mk.Add(0.3, edge)
            exp.Next()
        plate = mk.Shape()
    return plate


def test_flares_at_an_open_end():
    # As the SDK takes them: plain flares are unsized chamfers outside the
    # pocket; where the walls are rounded at the floor they are pocket walls.
    f = features(flared_slot(False))
    unsized = [c["faceIds"][0] for c in f["chamferChains"] if c["totalLength"] is None]
    assert len(unsized) == 2
    (pocket,) = f["prismaticMilling"]
    assert not set(unsized) & set(pocket["faceIds"])
    f = features(flared_slot(True))
    assert all(c["totalLength"] is not None for c in f["chamferChains"])  # the ramp only
    (pocket,) = f["prismaticMilling"]
    assert len(pocket["faceIds"]) == 8  # floor, end, two walls, two rounds, two flares


def test_faceted_round_is_not_chamfers():
    # A corner rounded by 45 flat strips (2 degrees each, as an exported mesh
    # of an arc): the SDK takes none of the strips as chamfers.
    outline = BRepBuilderAPI_MakePolygon()
    outline.Add(gp_Pnt(0, 0, 0))
    outline.Add(gp_Pnt(30, 0, 0))
    for i in range(46):
        a = math.radians(2 * i)
        outline.Add(gp_Pnt(20 + 10 * math.cos(a), 10 + 10 * math.sin(a), 0))  # from (30, 10) to (20, 20)
    outline.Add(gp_Pnt(0, 20, 0))
    outline.Close()
    plate = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(), gp_Vec(0, 0, 5)).Shape()
    assert features(plate)["chamferChains"] == []


def test_half_hole_through_the_side_is_side_milling():
    # A concave arc wall right through a block with no floor (as the image
    # takes it on a test part and on 085DAP985): side milling, no pocket.
    cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(15, 0, -1), gp_Dir(0, 0, 1)), 5, 12).Shape()
    f = features(BRepAlgoAPI_Cut(box(0, 0, 0, 30, 20, 10), cyl).Shape())
    assert f["prismaticMilling"] == []
    assert len(f["sideMilling"]) == 1


def round_edges(shape, radius, pick):
    """The shape with every edge whose two end points satisfy pick rounded."""
    mk = BRepFilletAPI_MakeFillet(shape)
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        ends = [BRep_Tool.Pnt_s(v) for v in (TopExp.FirstVertex_s(edge), TopExp.LastVertex_s(edge))]
        if all(pick(p) for p in ends):
            mk.Add(radius, edge)
        exp.Next()
    return mk.Shape()


def test_wall_no_tool_can_come_along_goes_for_review():
    # A round-bottomed groove along a bar's side is side milled. Between two
    # slots, the bar's ends stand in the way of any tool running along it.
    groove = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 15), gp_Dir(1, 0, 0)), 5, 100).Shape()
    bar = BRepAlgoAPI_Cut(box(0, 0, 0, 100, 40, 30), groove).Shape()
    body = inspect_body(extract_solids(bar)[0])[1]
    assert len(body["features"]["sideMilling"]) == 1 and body["unrecognized"] == []
    for x in (0, 90):
        bar = BRepAlgoAPI_Fuse(bar, box(x, 0, 0, 10, 40, 30)).Shape()
    for x in (10, 80):
        bar = BRepAlgoAPI_Cut(bar, box(x, -1, -1, 10, 21, 32)).Shape()
    body = inspect_body(extract_solids(bar)[0])[1]
    (wall,) = body["features"]["sideMilling"]
    assert wall["accessibleSideMillingAxes"] == [] and body["unrecognized"] == [wall["faceId"]]


def test_round_where_a_groove_floor_meets_the_end_is_a_fillet():
    # A groove whose floor rounds off into the part's end face: the round
    # meets the groove's walls in concave edges but lies across its axis
    # (as on 085DAP127): a fillet, not a groove face.
    block = BRepAlgoAPI_Cut(box(0, 0, 0, 40, 26, 30), box(-1, 20, 10, 42, 10, 10)).Shape()
    f = features(round_edges(block, 8, lambda p: p.X() > 39.9 and abs(p.Y() - 20) < 1e-6))
    (groove,) = f["prismaticMilling"]
    rounds = [c for c in f["filletChains"] if c["convex"]]
    assert len(rounds) == 1 and rounds[0]["faceIds"][0] not in groove["faceIds"]


def test_pocket_with_a_freeform_wall_counts_but_is_unrecognized():
    block = box(0, 0, 0, 60, 40, 20)
    tool = BRepPrimAPI_MakeBox(gp_Pnt(15, 10, 10), 30, 20, 15).Shape()
    plain = inspect_body(extract_solids(BRepAlgoAPI_Cut(block, tool).Shape())[0])[1]
    assert len(plain["features"]["prismaticMilling"]) == 1 and plain["unrecognized"] == []
    # The same pocket with its walls as B-spline surfaces.
    freeform = inspect_body(extract_solids(BRepAlgoAPI_Cut(block, BRepBuilderAPI_NurbsConvert(tool).Shape()).Shape())[0])[1]
    (pocket,) = freeform["features"]["prismaticMilling"]
    assert set(pocket["faceIds"]) <= set(freeform["unrecognized"])
