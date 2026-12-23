"""Milling faces on blocks built in code."""
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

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
