"""Reads a STEP file into parts (with names and XDE label ids) and solid bodies."""
import re

from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence, TDF_Tool
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.ShapeFix import ShapeFix_Solid

_UNIT_RE = re.compile(r"SI_UNIT\s*\(\s*(?:\.(\w+)\.|\$)\s*,\s*\.METRE\.\s*\)", re.I)
_PREFIX = {None: "metre", "MILLI": "millimetre", "CENTI": "centimetre",
           "MICRO": "micrometre", "KILO": "kilometre", "DECI": "decimetre"}
_CONV_RE = re.compile(r"CONVERSION_BASED_UNIT\s*\(\s*'(\w+)'", re.I)
# Millimetres per file unit (the document's unitScaleFactor; geometry is
# always read in millimetres).
UNIT_SCALE = {"millimetre": 1, "inch": 25.4, "foot": 304.8, "metre": 1000,
              "centimetre": 10, "decimetre": 100, "micrometre": 0.001, "kilometre": 1e6}


def original_unit(path):
    with open(path, "r", errors="ignore") as fh:
        text = fh.read()
    conv = _CONV_RE.search(text)
    if conv and conv.group(1).upper() in ("INCH", "FOOT"):
        return conv.group(1).lower()
    m = _UNIT_RE.search(text)
    if m:
        return _PREFIX.get(m.group(1) and m.group(1).upper(), "metre")
    return "millimetre"


def _label_name(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def _entry(label):
    s = TCollection_AsciiString()
    TDF_Tool.Entry_s(label, s)
    return s.ToCString()


def extract_solids(shape):
    """All solids in a shape; closed shells without a solid are turned into solids."""
    solids = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solids.append(TopoDS.Solid_s(exp.Current()))
        exp.Next()
    if solids:
        return solids
    exp = TopExp_Explorer(shape, TopAbs_SHELL)
    while exp.More():
        shell = TopoDS.Shell_s(exp.Current())
        if shell.Closed():
            fix = ShapeFix_Solid()
            solids.append(fix.SolidFromShell(shell))
        exp.Next()
    return solids


def read_step(path):
    """Returns a list of parts: {"id", "name", "shape", "solids"}."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"Unrecognized file format: {path}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels = TDF_LabelSequence()
    tool.GetFreeShapes(labels)
    parts = []
    for i in range(1, labels.Length() + 1):
        label = labels.Value(i)
        shape = tool.GetShape_s(label)
        parts.append({
            "id": _entry(label),
            "name": _label_name(label),
            "shape": shape,
            "solids": extract_solids(shape),
        })
    return parts
