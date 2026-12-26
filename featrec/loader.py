"""Reads a STEP or IGES file into parts (with names and XDE label ids) and solid bodies."""
import re

from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing
from OCP.gp import gp_Trsf
from OCP.IFSelect import IFSelect_RetDone
from OCP.IGESControl import IGESControl_Reader
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.ShapeFix import ShapeFix_Solid

_UNIT_RE = re.compile(r"SI_UNIT\s*\(\s*(?:\.(\w+)\.|\$)\s*,\s*\.METRE\.\s*\)", re.I)
_PREFIX = {None: "metre", "MILLI": "millimetre", "CENTI": "centimetre",
           "MICRO": "micrometre", "KILO": "kilometre", "DECI": "decimetre"}
_CONV_RE = re.compile(r"CONVERSION_BASED_UNIT\s*\(\s*'(\w+)'", re.I)
# Millimetres per file unit (the document's unitScaleFactor; geometry is
# always read in millimetres; IGES has no unit string, as the SDK reports it).
UNIT_SCALE = {"": 1, "millimetre": 1, "inch": 25.4, "foot": 304.8, "metre": 1000,
              "centimetre": 10, "decimetre": 100, "micrometre": 0.001, "kilometre": 1e6}


def original_unit(path):
    with open(path, "r", errors="ignore") as fh:
        text = fh.read()
    conv = _CONV_RE.search(text)
    if conv and conv.group(1).upper() in ("INCH", "FOOT"):
        return conv.group(1)  # spelled as in the file, as the SDK reports it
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


def _sequence(seq):
    return [seq.Value(i) for i in range(1, seq.Length() + 1)]


def read_step(path):
    """Returns a list of parts: {"id", "name", "solids", "placements"}. An
    assembly gives one part per distinct component, its solids in the
    component's own frame, with a gp_Trsf placing each use of it."""
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"Unrecognized file format: {path}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    parts = {}

    def add(label, place):
        if tool.IsAssembly_s(label):
            components = TDF_LabelSequence()
            tool.GetComponents_s(label, components, False)
            for component in _sequence(components):
                referred = TDF_Label()
                tool.GetReferredShape_s(component, referred)
                add(referred, place.Multiplied(tool.GetLocation_s(component)))
            return
        entry = _entry(label)
        if entry not in parts:
            parts[entry] = {"id": entry, "name": _label_name(label),
                            "solids": extract_solids(tool.GetShape_s(label)), "placements": []}
        parts[entry]["placements"].append(place.Transformation())

    labels = TDF_LabelSequence()
    tool.GetFreeShapes(labels)
    for label in _sequence(labels):
        add(label, TopLoc_Location())
    return list(parts.values())


def read_iges(path):
    """An IGES file as one part, as the SDK gives it. Most CAD systems
    export IGES as loose trimmed surfaces: these are sewn into solids,
    closing gaps up to 0.01 mm (far below any machined feature)."""
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(f"Not a readable STEP or IGES file: {path}")
    shape = reader.OneShape()
    solids = extract_solids(shape)
    if not solids:
        sewing = BRepBuilderAPI_Sewing(0.01)
        sewing.Add(shape)
        sewing.Perform()
        solids = extract_solids(sewing.SewedShape())
    return [{"id": "0:1:1:1", "name": "SOLID", "solids": solids, "placements": [gp_Trsf()]}]


def read(path):
    """(original unit string, parts) for a STEP file, or else an IGES file:
    the SDK goes by the content, not the extension."""
    try:
        return original_unit(path), read_step(path)
    except ValueError:
        return "", read_iges(path)
