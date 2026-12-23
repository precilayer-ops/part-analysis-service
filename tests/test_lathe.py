"""Lathe detection on turned solids built in code."""
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from featrec.loader import extract_solids
from featrec.pipeline import inspect_body

X = gp_Dir(1, 0, 0)


def cyl(x0, radius, length):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x0, 0, 0), X), radius, length).Shape()


def stepped_shaft_with_bore():
    """Two diameters (20 and 12 mm) along X with a 6 mm blind bore from x=0."""
    shaft = BRepAlgoAPI_Fuse(cyl(0, 10, 30), cyl(30, 6, 20)).Shape()
    return BRepAlgoAPI_Cut(shaft, cyl(-1, 3, 16)).Shape()


def body(shape):
    return inspect_body(extract_solids(shape)[0])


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
    # Turned bodies carry the SDK's nvFeatures block (not built yet: empty).
    assert f["nvFeatures"] == {"segments": [], "nvSteps": [], "nvBores": [], "nvGrooves": []}
    assert res["unrecognized"] == []


def test_turned_part_with_milled_flat():
    flat = BRepPrimAPI_MakeBox(gp_Pnt(5, 8, -20), 20, 10, 40).Shape()
    res = body(BRepAlgoAPI_Cut(stepped_shaft_with_bore(), flat).Shape())
    assert res["type"] == "CNC_LATHE_MILLING"


def test_plate_with_holes_is_milling():
    plate = BRepPrimAPI_MakeBox(60, 40, 10).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, -1), gp_Dir(0, 0, 1)), 5, 12).Shape()
    res = body(BRepAlgoAPI_Cut(plate, hole).Shape())
    assert res["type"] == "CNC_MILLING"
    assert "turnDiameters" not in res["features"]
    assert "nvFeatures" not in res["features"]  # the SDK writes it for turned bodies only
    assert len(res["features"]["holes"]) == 1
