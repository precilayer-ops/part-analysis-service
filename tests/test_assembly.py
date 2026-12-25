"""An assembly gives one part per distinct component, as the SDK gives it."""
import glob

import pytest
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from featrec.pipeline import inspect_file


def write_assembly(path):
    """A 40x10x5 bar used twice (the second turned 90 degrees about Z and
    moved) and a 30x30x2 plate."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    assembly = tool.NewShape()
    TDataStd_Name.Set_s(assembly, TCollection_ExtendedString("ASSY"))
    bar = tool.AddShape(BRepPrimAPI_MakeBox(40, 10, 5).Shape(), False)
    TDataStd_Name.Set_s(bar, TCollection_ExtendedString("BAR"))
    plate = tool.AddShape(BRepPrimAPI_MakeBox(30, 30, 2).Shape(), False)
    TDataStd_Name.Set_s(plate, TCollection_ExtendedString("PLATE"))
    turned = gp_Trsf()
    turned.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 3.141592653589793 / 2)
    moved = gp_Trsf()
    moved.SetTranslation(gp_Vec(100, 0, 0))
    for label, trsf in ((bar, gp_Trsf()), (bar, moved.Multiplied(turned)), (plate, gp_Trsf())):
        tool.AddComponent(assembly, label, TopLoc_Location(trsf))
    tool.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    writer.Transfer(doc, STEPControl_AsIs)
    writer.Write(str(path))


def test_one_part_per_component_in_its_own_frame(tmp_path):
    write_assembly(tmp_path / "asm.stp")
    doc = inspect_file(str(tmp_path / "asm.stp"), str(tmp_path / "asm"), image=True, gltf=True)
    parts = {p["name"]: p for p in doc["parts"]}
    assert sorted(parts) == ["BAR", "PLATE"]
    assert (parts["BAR"]["numOccurrences"], parts["PLATE"]["numOccurrences"]) == (2, 1)
    (bar,) = parts["BAR"]["bodies"]
    # Measured in the bar's own frame, not where its turned copy sits.
    assert [bar["summary"][k] for k in ("bboxDx", "bboxDy", "bboxDz")] == pytest.approx([40, 10, 5], abs=1e-3)
    # One set of files per component, not per copy.
    assert len(glob.glob(str(tmp_path / "asm_*_1.glb"))) == 2
    assert (tmp_path / "asm.png").exists()
