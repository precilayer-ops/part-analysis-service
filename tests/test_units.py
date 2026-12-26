"""unitScaleFactor: millimetres per unit of the STEP file."""
import pytest
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

from featrec.pipeline import inspect_file


# An inch or foot file keeps its own spelling ('INCH' as written here; the
# SDK says 'inch' for a file that writes 'inch').
@pytest.mark.parametrize("unit, name, scale", [("MM", "millimetre", 1), ("INCH", "INCH", 25.4),
                                                ("FT", "FOOT", 304.8), ("M", "metre", 1000)])
def test_unit_scale_factor(tmp_path, unit, name, scale):
    Interface_Static.SetCVal_s("write.step.unit", unit)
    try:
        writer = STEPControl_Writer()
        writer.Transfer(BRepPrimAPI_MakeBox(25.4, 10, 5).Shape(), STEPControl_AsIs)
        writer.Write(str(tmp_path / "box.stp"))
    finally:
        Interface_Static.SetCVal_s("write.step.unit", "MM")
    doc = inspect_file(str(tmp_path / "box.stp"))
    assert (doc["originalUnitString"], doc["unitScaleFactor"]) == (name, scale)
    # Geometry is always reported in millimetres.
    assert doc["parts"][0]["bodies"][0]["summary"]["bboxDx"] == pytest.approx(25.4, abs=1e-3)
