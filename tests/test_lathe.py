"""Lathe detection on turned solids built in code."""
import math

import pytest
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
                                BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeWire)
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepLib import BRepLib
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism, BRepPrimAPI_MakeRevol
from OCP.GCE2d import GCE2d_MakeSegment
from OCP.Geom import Geom_CylindricalSurface
from OCP.GeomAbs import GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec

from featrec import geom
from featrec.loader import extract_solids
from featrec.pipeline import inspect_body

X = gp_Dir(1, 0, 0)


def cyl(x0, radius, length):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x0, 0, 0), X), radius, length).Shape()


def stepped_shaft_with_bore():
    """Two diameters (20 and 12 mm) along X with a 6 mm blind bore from x=0."""
    shaft = BRepAlgoAPI_Fuse(cyl(0, 10, 30), cyl(30, 6, 20)).Shape()
    return BRepAlgoAPI_Cut(shaft, cyl(-1, 3, 16)).Shape()


def split_shaft():
    """A 20 mm shaft, 30 long, along X, its round in two 180-degree faces."""
    def half(y):
        return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), X, gp_Dir(0, y, 0)), 10, 30, math.pi).Shape()
    return BRepAlgoAPI_Fuse(half(1), half(-1)).Shape()


def threaded_shaft():
    """A 20 mm shaft, 40 long, along X, with a V thread of four turns cut in
    the middle (a freeform helix, as modelled threads come)."""
    helix = BRepBuilderAPI_MakeEdge(
        GCE2d_MakeSegment(gp_Pnt2d(0, 10), gp_Pnt2d(8 * math.pi, 26)).Value(),
        Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 0), X, gp_Dir(0, 1, 0)), 10)).Edge()
    BRepLib.BuildCurves3d_s(helix)
    vee = BRepBuilderAPI_MakePolygon()
    for x, y in ((8.8, 10.2), (11.2, 10.2), (10, 8.5)):
        vee.Add(gp_Pnt(x, y, 0))
    vee.Close()
    sweep = BRepOffsetAPI_MakePipeShell(BRepBuilderAPI_MakeWire(helix).Wire())
    sweep.SetMode(gp_Dir(1, 0, 0))
    sweep.Add(vee.Wire())
    sweep.Build()
    sweep.MakeSolid()
    return BRepAlgoAPI_Cut(cyl(0, 10, 40), sweep.Shape()).Shape()


def body(shape):
    return inspect_body(extract_solids(shape)[0])[1]


def test_pure_turned_part():
    res = body(stepped_shaft_with_bore())
    f = res["features"]
    assert res["type"] == "CNC_LATHE"
    assert len(f["turnDiameters"]) == 2
    assert len(f["turnFaces"]) == 3  # two end faces and the step
    assert f["maximumTurnedState"]["maxDiameter"] == pytest.approx(20, abs=1e-3)
    assert f["maximumTurnedState"]["length"] == pytest.approx(50, abs=1e-3)
    (bore,) = f["bores"]
    assert bore["maximumState"]["maxDiameter"] == pytest.approx(6, abs=1e-3)
    assert bore["maximumState"]["length"] == pytest.approx(15, abs=1e-3)
    assert bore["bottom"]["bottomAngle"] == 180
    assert f["holes"] == []  # the axial bore is not a milled hole
    assert res["unrecognized"] == []


def test_maximum_states():
    f = body(stepped_shaft_with_bore())["features"]
    # 100 stations along the axis (as first found, +x); a run of one
    # diameter keeps its ends, and the step falls between two stations.
    step = 50 / 99
    turned = f["maximumTurnedState"]
    assert sum(turned["contourPointsXZ"], []) == pytest.approx(
        [20, 0, 20, 59 * step, 12, 60 * step, 12, 50])
    ramp = math.hypot(4, step)
    assert turned["contourLength"] == pytest.approx(10 + 59 * step + ramp + 39 * step + 6)
    volume = (math.pi * 100 * 59 * step + math.pi * step * (100 + 60 + 36) / 3
              + math.pi * 36 * 39 * step)
    assert turned["volume"] == pytest.approx(volume)
    (bore,) = f["bores"]
    state = bore["maximumState"]
    assert sum(state["contourPointsXZ"], []) == pytest.approx([6, 0, 6, 15], abs=1e-6)
    assert state["volume"] == pytest.approx(math.pi * 9 * 15)
    assert state["contourLength"] == pytest.approx(3 + 15 + 3)
    assert state["centerOfMassZ"] == pytest.approx(7.5)


def cells(nv):
    return sorted((kind, c["basicPosition"], round(c["volume"], 2))
                  for kind in ("nvSteps", "nvGrooves", "nvBores") for c in nv[kind])


def test_turning_profile():
    f = body(stepped_shaft_with_bore())["features"]
    # The front is the end whose end face reaches the smaller radius (x = 50).
    assert f["mainTurningAxis"] == pytest.approx([1, 0, 0])
    nv = f["nvFeatures"]
    assert [s["surfaceLineType"] for s in nv["segments"]] == [
        "straightVertical", "straightHorizontal", "straightVertical", "straightHorizontal",
        "straightVertical", "straightHorizontal", "straightVertical", "straightHorizontal"]
    (axis,) = [s for s in nv["segments"] if s["R1"] == s["R2"] == 0]
    assert "faceId" not in axis and axis["L2"] - axis["L1"] == pytest.approx(35)
    assert all("faceId" in s for s in nv["segments"] if s is not axis)
    assert cells(nv) == [
        ("nvBores", ["back", "inner"], round(math.pi * 3 ** 2 * 15, 2)),
        ("nvSteps", ["front", "lateral"], round(math.pi * (10 ** 2 - 6 ** 2) * 20, 2))]


def test_turning_groove_and_cross_hole():
    shaft = BRepAlgoAPI_Cut(cyl(0, 10, 50), BRepAlgoAPI_Cut(cyl(20, 11, 5), cyl(19, 8, 7)).Shape()).Shape()
    # A hole across the axis is milled: the profile goes straight past it.
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(40, -11, 0), gp_Dir(0, 1, 0)), 2, 22).Shape()
    f = body(BRepAlgoAPI_Cut(shaft, hole).Shape())["features"]
    (groove,) = f["nvFeatures"]["nvGrooves"]
    assert groove["basicPosition"] == ["lateral"]
    assert groove["volume"] == pytest.approx(math.pi * (10 ** 2 - 8 ** 2) * 5)
    assert (groove["minDiameter"], groove["maxDiameter"]) == pytest.approx((16, 20))
    assert f["nvFeatures"]["nvSteps"] == f["nvFeatures"]["nvBores"] == []


def test_dovetail_groove_in_a_bore_counts_with_it():
    # A tube (bore 20 mm) with a dovetail groove inside: the groove's two
    # cones face away from the axis, but they meet nothing but bore walls,
    # and the SDK counts them with the bore, not as turned tapers.
    outline = BRepBuilderAPI_MakePolygon()
    for r, x in ((10, 0), (20, 0), (20, 30), (10, 30), (10, 20), (14, 21), (14, 9), (10, 10)):
        outline.Add(gp_Pnt(x, r, 0))
    outline.Close()
    profile = BRepBuilderAPI_MakeFace(outline.Wire()).Face()
    tube = BRepPrimAPI_MakeRevol(profile, gp_Ax1(gp_Pnt(0, 0, 0), X)).Shape()
    f = body(tube)["features"]
    assert f["turnTapers"] == []
    bored = {i for b in f["bores"] for k in ("boreDiameters", "boreTapers") for i in b[k]}
    assert len(bored) == 5  # two bore walls, the groove floor and its two cones


def test_stepped_pin_in_a_face_groove_counts_with_the_bore():
    # A 40 mm shaft with a 20 mm counterbore in its end, a grooved 8 mm pin
    # standing in it and out of the shaft: as the SDK takes them, the pin's
    # faces are the bore's.
    outline = BRepBuilderAPI_MakePolygon()
    for r, x in ((0, -10), (4, -10), (4, -8), (3, -8), (3, -7), (4, -7), (4, 10), (10, 10), (10, 0),
                 (20, 0), (20, 30), (0, 30)):
        outline.Add(gp_Pnt(x, r, 0))
    outline.Close()
    profile = BRepBuilderAPI_MakeFace(outline.Wire()).Face()
    f = body(BRepPrimAPI_MakeRevol(profile, gp_Ax1(gp_Pnt(0, 0, 0), X)).Shape())["features"]
    assert len(f["turnDiameters"]) == 1
    assert len(f["turnFaces"]) == 2  # the shaft's two ends
    (bore,) = f["bores"]
    assert len(bore["boreDiameters"]) == 4 and len(bore["boreFaces"]) == 4


def test_turned_part_with_milled_flat():
    flat = BRepPrimAPI_MakeBox(gp_Pnt(5, 8, -20), 20, 10, 40).Shape()
    res = body(BRepAlgoAPI_Cut(stepped_shaft_with_bore(), flat).Shape())
    assert res["type"] == "CNC_LATHE_MILLING"


def test_shaft_split_into_halves_is_turned():
    # Every surface in two 180-degree faces (as some CAD exports write
    # them): together they go all the way round, so the shaft is turned.
    res = body(split_shaft())
    assert res["type"] == "CNC_LATHE"
    assert len(res["features"]["turnDiameters"]) == 2  # each half listed, as the image does


def test_round_pin_with_flats_is_turned():
    # A 10 mm pin with two flats along its whole length: 212 degrees of the
    # round are left. Cut down to half the round, it is a milled bar.
    def flat(y, sign):
        return BRepPrimAPI_MakeBox(gp_Pnt(-1, min(y, y + sign * 10), -10), 32, 10, 20).Shape()
    pin = cyl(0, 5, 30)
    res = body(BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(pin, flat(4, 1)).Shape(), flat(-4, -1)).Shape())
    assert res["type"] == "CNC_LATHE_MILLING"
    assert len(res["features"]["turnDiameters"]) == 3  # the model's seam splits one side
    assert res["features"]["maximumTurnedState"]["maxDiameter"] == pytest.approx(10, abs=1e-3)
    assert body(BRepAlgoAPI_Cut(pin, flat(0, 1)).Shape())["type"] == "CNC_MILLING"


def test_lug_with_a_round_end_is_milled():
    # The round end covers more than half the circle, but it runs smoothly
    # into the flanks: a milled profile, not a turned diameter.
    a = math.radians(20)  # the flanks close towards the tail
    outline = BRepBuilderAPI_MakePolygon()
    for y, z in ((10 * math.sin(a), 10 * math.cos(a)), (15, 10 / math.cos(a) - 15 * math.tan(a)),
                 (15, 15 * math.tan(a) - 10 / math.cos(a)), (10 * math.sin(a), -10 * math.cos(a))):
        outline.Add(gp_Pnt(0, y, z))
    outline.Close()
    tail = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(outline.Wire()).Face(), gp_Vec(12, 0, 0)).Shape()
    lug = BRepAlgoAPI_Cut(BRepAlgoAPI_Fuse(cyl(0, 10, 12), tail).Shape(), cyl(-1, 4, 14)).Shape()
    assert body(lug)["type"] == "CNC_MILLING"


def rounded(shape, radius, wanted):
    """The shape with its straight edges whose middle is `wanted` rounded."""
    fillet = BRepFilletAPI_MakeFillet(shape)
    edges = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_EDGE, edges)
    for i in range(1, edges.Extent() + 1):
        edge = TopoDS.Edge_s(edges.FindKey(i))
        if BRepAdaptor_Curve(edge).GetType() == GeomAbs_Line and wanted(geom.edge_mid(edge)[0]):
            fillet.Add(radius, edge)
    return fillet.Shape()


def test_split_shaft_with_rounded_slots_stays_turned():
    # Two slots along the shaft, their mouths rounded: each half runs
    # smoothly into the rounds, but together they are nearly the whole
    # round. The rounds are cut with the slots.
    shaft = split_shaft()
    for z in (5, -15):
        shaft = BRepAlgoAPI_Cut(shaft, BRepPrimAPI_MakeBox(gp_Pnt(-1, -1, z), 32, 2, 10).Shape()).Shape()
    res = body(rounded(shaft, 0.5, lambda p: abs(p.Y()) > 0.9 and abs(p.Z()) > 9))
    f = res["features"]
    assert res["type"] == "CNC_LATHE_MILLING"
    assert f["maximumTurnedState"]["maxDiameter"] == pytest.approx(20, abs=1e-3)
    assert len(f["prismaticMilling"]) == 2
    assert [len(p["faceIds"]) for p in f["prismaticMilling"]] == [5, 5]  # floor, walls, rounds
    assert f["filletChains"] == [] and f["sideMilling"] == []
    assert res["unrecognized"] == []


def test_slot_floor_rounded_into_its_walls_is_not_turned():
    # A slot across the shaft's end, its floor corners rounded: the floor
    # faces along the axis, but it is the slot's, not a turned face.
    tool = rounded(BRepPrimAPI_MakeBox(gp_Pnt(25, -3, -15), 10, 6, 30).Shape(), 1,
                   lambda p: p.X() < 25.1 and abs(p.Y()) > 2.9)
    f = body(BRepAlgoAPI_Cut(cyl(0, 10, 30), tool).Shape())["features"]
    (slot,) = f["prismaticMilling"]
    assert len(slot["faceIds"]) == 5  # floor, two corners, two walls
    assert not set(slot["faceIds"]) & set(f["turnFaces"])
    assert len(f["turnFaces"]) == 3  # the far end, and what is left of the near one


def test_end_of_a_hexagon_is_a_flat():
    # A hexagon head on a round shaft, bored through: its end face meets the
    # bore only at the rim and is milled flat; the shaft's end is turned.
    head = BRepBuilderAPI_MakePolygon()
    for k in range(6):
        head.Add(gp_Pnt(0, 11 * math.cos(k * math.pi / 3), 11 * math.sin(k * math.pi / 3)))
    head.Close()
    head = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(head.Wire()).Face(), gp_Vec(8, 0, 0)).Shape()
    f = body(BRepAlgoAPI_Cut(BRepAlgoAPI_Fuse(head, cyl(8, 9, 20)).Shape(), cyl(-1, 3, 30)).Shape())["features"]
    (bore,) = f["bores"]
    assert bore["boreFaces"] == [] and len(f["turnFaces"]) == 1 + 1  # the shaft's end, the head's back
    (end,) = [x for x in f["freeFlat"] if x["normalAxis"] == [-1, 0, 0]]
    assert end["area"] == pytest.approx(11 * 11 * 1.5 * math.sqrt(3) - 9 * math.pi)


def test_plate_with_holes_is_milling():
    plate = BRepPrimAPI_MakeBox(60, 40, 10).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, -1), gp_Dir(0, 0, 1)), 5, 12).Shape()
    res = body(BRepAlgoAPI_Cut(plate, hole).Shape())
    assert res["type"] == "CNC_MILLING"
    assert "turnDiameters" not in res["features"]
    assert "nvFeatures" not in res["features"]  # the SDK writes it for turned bodies only
    assert len(res["features"]["holes"]) == 1


def test_thin_disk_is_lathe():
    # A 76 mm disk 12.7 mm thick with a centre bore, alone and with a hole
    # off the axis: thin, but turned (as the image types them).
    disk = BRepAlgoAPI_Cut(cyl(0, 38.1, 12.7), cyl(-1, 11.1, 15)).Shape()
    assert body(disk)["type"] == "CNC_LATHE"
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-1, 25, 0), X), 3, 15).Shape()
    res = body(BRepAlgoAPI_Cut(disk, hole).Shape())
    assert res["type"] == "CNC_LATHE_MILLING"
    assert len(res["features"]["turnDiameters"]) == len(res["features"]["holes"]) == 1


@pytest.mark.parametrize("radius, kind", [(13, "CNC_MILLING"), (15, "CNC_LATHE_MILLING")])
def test_boss_on_a_plate(radius, kind):
    # A round boss on a square plate reaching 25 mm from its axis: the part
    # is turned only when the boss reaches far enough out.
    half = 25 / math.sqrt(2)
    plate = BRepPrimAPI_MakeBox(gp_Pnt(0, -half, -half), 5, 2 * half, 2 * half).Shape()
    assert body(BRepAlgoAPI_Fuse(plate, cyl(5, radius, 10)).Shape())["type"] == kind


def test_toothed_wheel_is_milled():
    # Twenty teeth: their tips cover 240 degrees together, 12 each. The same
    # disc with two slots keeps most of its rim in one piece and is turned.
    def slotted(angles, width):
        disc = BRepAlgoAPI_Cut(cyl(0, 30, 6), cyl(-1, 5, 8)).Shape()
        for angle in angles:
            slot = BRepPrimAPI_MakeBox(gp_Pnt(-1, 25, -width / 2), 8, 10, width).Shape()
            turn = gp_Trsf()
            turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), X), math.radians(angle))
            disc = BRepAlgoAPI_Cut(disc, slot.Moved(TopLoc_Location(turn))).Shape()
        return disc
    teeth = slotted(range(0, 360, 18), 2 * 30 * math.sin(math.radians(3)))
    assert body(teeth)["type"] == "CNC_MILLING"
    assert body(slotted((0, 180), 8))["type"] == "CNC_LATHE_MILLING"


def test_threaded_part_is_cut_once(monkeypatch):
    # Every half-plane crosses a modelled thread, so looking for one that
    # does not is no use: one cut, clear of the cross hole.
    from featrec import turning
    calls, section = [], turning._section

    def counted(*args):
        calls.append(section(*args))
        return calls[-1]
    monkeypatch.setattr(turning, "_section", counted)
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5, 0, -11), gp_Dir(0, 0, 1)), 1, 22).Shape()
    f = body(BRepAlgoAPI_Cut(threaded_shaft(), hole).Shape())["features"]
    (cut,), (drilled,) = calls, f["holes"]
    assert not any(s.face in drilled["faceIds"] for s in cut[1])
    assert f["nvFeatures"]["nvGrooves"]


def test_sections_capped_on_large_bodies(monkeypatch):
    # A slot right across the shaft: every half-plane crosses it, so several
    # are tried; a body with SECTION_FACES / 2 faces gets two per
    # orientation, and still a profile.
    from featrec import turning
    from featrec.aag import AAG
    slot = BRepPrimAPI_MakeBox(gp_Pnt(20, -20, -2), 5, 40, 4).Shape()
    solid = extract_solids(BRepAlgoAPI_Cut(cyl(0, 10, 50), slot).Shape())[0]
    calls, section = [], turning._section
    monkeypatch.setattr(turning, "_section", lambda *a: calls.append(a[3]) or section(*a))
    inspect_body(solid)
    assert len(calls) > 4
    monkeypatch.setattr(turning, "SECTION_FACES", 2 * AAG(solid).n)
    calls.clear()
    f = inspect_body(solid)[1]["features"]
    assert len(calls) in (2, 4)  # (twice more when the axis is turned round)
    assert f["nvFeatures"]["segments"]


def test_lathe_obstructions():
    # A rib along the side of a shaft: its walls meet the diameter in
    # concave edges 10 mm long; the end faces are turned faces.
    rib = BRepPrimAPI_MakeBox(gp_Pnt(20, -1, 0), 10, 2, 14).Shape()
    res = body(BRepAlgoAPI_Fuse(cyl(0, 10, 50), rib).Shape())
    assert res["type"] == "CNC_LATHE_MILLING"
    (obstruction,) = res["extras"]["latheObstructions"]
    assert obstruction["length"] == pytest.approx(10)
    assert body(stepped_shaft_with_bore())["extras"]["latheObstructions"] == []
