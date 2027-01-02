"""The tables beyond the old app's, built from the analysis JSON."""
import json

from bson import ObjectId
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt

from featrec.loader import extract_solids
from featrec.pipeline import inspect_body
from service import details

URL = "https://outputs/part.json"
COMMON = {"_id", "__v", "createdAt", "updatedAt", "stagingPartsDataId"}


def _build(body):
    """The tables for the body, as read back from its JSON."""
    parent = ObjectId()
    tables = details.build(json.loads(json.dumps({"parts": [{"bodies": [body] if body else []}]})), parent, URL)
    for row in (row for rows in tables.values() for row in rows):
        assert COMMON <= set(row) and row["stagingPartsDataId"] == parent
    return {table: [{k: v for k, v in row.items() if k not in COMMON} for row in rows]
            for table, rows in tables.items()}


def test_a_pocket_with_round_corners():
    """A 30 x 20 mm pocket, 12 mm deep, with 3 mm corners in a block."""
    tool = BRepPrimAPI_MakeBox(gp_Pnt(10, 10, 8), 30, 20, 20).Shape()
    rounded, edges = BRepFilletAPI_MakeFillet(tool), TopExp_Explorer(tool, TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        curve = BRepAdaptor_Curve(edge)
        if abs(curve.Value(curve.FirstParameter()).Z() - curve.Value(curve.LastParameter()).Z()) > 1:
            rounded.Add(3, edge)
        edges.Next()
    shape = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(50, 40, 20).Shape(), rounded.Shape()).Shape()
    body = inspect_body(extract_solids(shape)[0])[1]
    [pocket] = _build(body)["pockets"]
    assert len(pocket.pop("faceIds")) == 9 and len(pocket.pop("floorFaceIds")) == 1
    assert [abs(x) for x in pocket.pop("axis")] == [0, 0, 1]
    assert pocket == {"pocket_depth": 12, "pocket_clearance": 19.95,  # (the JSON's, 0.05 mm short of the 20)
                      "pocket_corner_radius": 3, "pocket_depth_ratio": 2}


def _body(**changes):
    return {"unrecognized": [], "dfm": {},
            "features": {"prismaticMilling": [], "filletChains": [], "chamferChains": []}, **changes}


def test_rows_from_the_json():
    wall = {"maxConcaveCurvature": None}
    tables = _build(_body(
        unrecognized=[4, 9],
        features={
            "prismaticMilling": [{"faceIds": [1, 2], "configurations": [
                {"walls": [wall, wall], "bottomFaces": [], "axis": None, "depth": 5.006, "clearance": None}]}],
            "filletChains": [{"faceIds": [3], "radius": 1.5, "totalLength": 10.256, "convex": True}],
            "chamferChains": [{"faceIds": [5, 6], "maxWidth": 0.5, "totalLength": 62.832}]},
        semanticCodes={"warnings": [{"code": 2203, "label": "x", "edgeIds": [7, 8]},
                                    {"code": 2204, "label": "y"}]},
        dfm={"thinnestWall": {"value": 0.456, "faceIds": [1, 2]}}))
    assert tables == {
        "pockets": [{"faceIds": [1, 2], "floorFaceIds": [], "pocket_depth": 5.01}],  # (nothing round, nothing across)
        "fillets": [{"faceIds": [3], "fillet_radius": 1.5, "fillet_length": 10.26, "fillet_convex": True}],
        "chamfers": [{"faceIds": [5, 6], "chamfer_width": 0.5, "chamfer_length": 62.83}],
        "details": [{"jsonFileUrl": URL, "unrecognizedFaceIds": [4, 9], "blockedEdgeIds": [7, 8],
                     "thinnestWall_value": 0.46, "thinnestWall_faceIds": [1, 2]}]}


def test_a_part_without_a_body_keeps_its_link():
    assert _build(None) == {"details": [{"jsonFileUrl": URL}]}
