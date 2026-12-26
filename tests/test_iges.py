"""An IGES file is read as the SDK reads it: one part, no unit string."""
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pnt
from OCP.IGESControl import IGESControl_Writer

from featrec.pipeline import inspect_file


# Mode 0 writes loose trimmed surfaces, as most CAD systems export IGES;
# mode 1 writes a solid. Either way the geometry comes back in millimetres.
@pytest.mark.parametrize("unit,mode", [("MM", 0), ("IN", 0), ("MM", 1), ("IN", 1)])
def test_iges_block_with_a_pocket(tmp_path, unit, mode):
    block = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(60, 40, 20).Shape(),
                            BRepPrimAPI_MakeBox(gp_Pnt(15, 10, 10), 30, 20, 15).Shape()).Shape()
    writer = IGESControl_Writer(unit, mode)
    writer.AddShape(block)
    writer.ComputeModel()
    path = tmp_path / "part.igs"
    assert writer.Write(str(path))
    doc = inspect_file(str(path))
    assert (doc["originalUnitString"], doc["unitScaleFactor"]) == ("", 1)
    (part,) = doc["parts"]
    assert (part["id"], part["name"]) == ("0:1:1:1", "SOLID")
    (body,) = part["bodies"]
    assert [body["summary"][k] for k in ("bboxDx", "bboxDy", "bboxDz")] == pytest.approx([60, 40, 20], abs=1e-3)
    assert len(body["features"]["prismaticMilling"]) == 1 and body["unrecognized"] == []
