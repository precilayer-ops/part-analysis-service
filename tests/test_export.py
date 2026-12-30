"""Output files written by the command line, for a block with a hole."""
import json
import struct

import numpy as np
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopTools import TopTools_ListOfShape
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from PIL import Image

from featrec import export, summary
from featrec.__main__ import main
from featrec.export import CELL_COLORS, COLORS, GRAY
from featrec.loader import extract_solids


def read_glb(path):
    data = open(path, "rb").read()
    magic, version, length = struct.unpack("<III", data[:12])
    assert (magic, version, length) == (0x46546C67, 2, len(data))
    size = struct.unpack("<I", data[12:16])[0]
    return json.loads(data[20:20 + size])


def test_command_line_writes_all_files(tmp_path):
    block = BRepPrimAPI_MakeBox(60, 40, 10).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30, 20, -1), gp_Dir(0, 0, 1)), 5, 12).Shape()
    writer = STEPControl_Writer()
    writer.Transfer(BRepAlgoAPI_Cut(block, hole).Shape(), STEPControl_AsIs)
    writer.Write(str(tmp_path / "part.stp"))

    out = tmp_path / "part.json"
    assert main([str(tmp_path / "part.stp"), str(out),
                 "-image", "-gltf", "-gltfWithColors", "-nv", "-tx", "0.5"]) == 0
    doc = json.load(open(out))
    stem = f"part_{doc['parts'][0]['id'].replace(':', '-')}_1"

    plain = read_glb(tmp_path / f"{stem}.glb")
    assert len(plain["meshes"][0]["primitives"]) == 7  # one per face
    assert "materials" not in plain
    top = max(plain["accessors"][:7], key=lambda a: a["max"][1])
    assert top["max"][1] == 10  # Z up becomes Y up

    colored = read_glb(tmp_path / f"{stem}_colored.glb")
    colors = {tuple(round(c * 255) for c in m["pbrMetallicRoughness"]["baseColorFactor"][:3])
              for m in colored["materials"]}
    assert colors == {COLORS["flat"], COLORS["hole"]}
    assert GRAY not in colors

    assert read_glb(tmp_path / f"{stem}_dfm.glb")["meshes"] == []
    assert not (tmp_path / f"{stem}_turning.glb").exists()  # not a turned part

    image = np.array(Image.open(tmp_path / "part.png").convert("L"))
    assert image.shape == (600, 600)
    assert image[0, 0] == 255 and image[300, 300] < 255  # white background, part centred


def _perforated_angle():
    """An angle 100 long with two legs, 40 wide and 2 thick, each with a
    5 x 12 grid of holes."""
    angle = BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(100, 40, 2).Shape(), BRepPrimAPI_MakeBox(100, 2, 40).Shape()).Shape()
    drills = TopTools_ListOfShape()
    for i in range(12):
        for j in range(5):
            x, at = 6 + 8 * i, 6 + 7 * j
            for origin, along in ((gp_Pnt(x, at, -1), gp_Dir(0, 0, 1)), (gp_Pnt(x, -1, at), gp_Dir(0, 1, 0))):
                drills.Append(BRepPrimAPI_MakeCylinder(gp_Ax2(origin, along), 1.5, 4).Shape())
    faces, cut = TopTools_ListOfShape(), BRepAlgoAPI_Cut()
    faces.Append(angle)
    cut.SetArguments(faces)
    cut.SetTools(drills)
    cut.Build()
    return extract_solids(cut.Shape())[0]


def test_plane_with_many_openings_is_meshed_in_tiles(monkeypatch):
    solid = _perforated_angle()
    whole, box = export.face_meshes(solid), summary.bounding_box(solid)
    lines = export.edge_lines(solid)
    monkeypatch.setattr(export, "CROWDED", 50)
    monkeypatch.setattr(export, "TILE_OPENINGS", 10)
    assert len(export.split_crowded(solid)[0]) == 4  # both sides of both legs
    tiled = export.face_meshes(solid)
    assert sum(len(p) for p, _, _ in tiled) > sum(len(p) for p, _, _ in whole)  # (the nodes along the cuts)
    assert len(tiled) == len(whole)
    for (p, n, t), (q, m, u) in zip(tiled, whole):
        def area(points, tris):  # (with its direction: the way the face looks)
            a, b, c = (points[tris[:, k]] for k in range(3))
            return (np.cross(b - a, c - a) / 2).sum(axis=0)
        assert area(p, t) == pytest.approx(area(q, u), abs=0.2)
        assert n.mean(axis=0) == pytest.approx(m.mean(axis=0), abs=1e-6)
        assert p.min(axis=0) == pytest.approx(q.min(axis=0)) and p.max(axis=0) == pytest.approx(q.max(axis=0))
    assert summary.bounding_box(solid) == pytest.approx(box)
    assert export.edge_lines(solid).keys() == lines.keys()  # the edges between two such planes too


def test_turning_glb(tmp_path):
    shaft = BRepAlgoAPI_Fuse(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10, 30).Shape(),
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1)), 6, 20).Shape()).Shape()
    writer = STEPControl_Writer()
    writer.Transfer(shaft, STEPControl_AsIs)
    writer.Write(str(tmp_path / "shaft.stp"))
    out = tmp_path / "shaft.json"
    assert main([str(tmp_path / "shaft.stp"), str(out), "-gltf"]) == 0
    doc = json.load(open(out))
    turning = read_glb(tmp_path / f"shaft_{doc['parts'][0]['id'].replace(':', '-')}_1_turning.glb")
    assert turning["nodes"][0] == {"children": [1, 2], "name": "cells"}
    assert [m["name"] for m in turning["meshes"]] == ["profile", "nvStep"]
    assert [m["pbrMetallicRoughness"]["baseColorFactor"] for m in turning["materials"]] == [
        list(CELL_COLORS["profile"]) + [1.0], list(CELL_COLORS["nvStep"]) + [1.0]]


def _stray_node(shape):
    """Meshes the shape and moves one node of its first face 1 m away, as
    the mesher does on some faces of invalid solids. Returns that face."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    BRepMesh_IncrementalMesh(shape, 0.005, False, 0.5, False)  # (finer than any mesh we make)
    face = TopoDS.Face_s(TopExp_Explorer(shape, TopAbs_FACE).Current())
    BRep_Tool.Triangulation_s(face, TopLoc_Location()).SetNode(1, gp_Pnt(1000, 0, 0))
    return face


def test_stray_mesh_node_is_meshed_again():
    face = _stray_node(BRepPrimAPI_MakeBox(10, 20, 30).Shape())
    assert not export.mesh_inside(face, 0.1)
    assert export.mesh_inside(export.mesh_alone(face, 0.1, 0.5), 0.1)


def test_bounding_box_uses_no_mesh_on_the_solid():
    solid = BRepPrimAPI_MakeBox(10, 20, 30).Shape()
    _stray_node(solid)
    box = summary.bounding_box(solid)
    assert [box[k + 3] - box[k] for k in range(3)] == [pytest.approx(10), pytest.approx(20), pytest.approx(30)]
