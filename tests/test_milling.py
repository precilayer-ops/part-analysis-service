"""Milling faces on blocks built in code."""
import math

import pytest
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from featrec import export, milled, milling, summary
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
