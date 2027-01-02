"""DFM thickness and clearance (needs the compiled ray caster; the Docker
image builds it, see featrec/raycast.c)."""
import json
import struct

import numpy as np
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeWedge
from OCP.gp import gp_Pnt

from featrec import dfm, export, raycast

pytestmark = pytest.mark.skipif(not raycast.available, reason="ray caster not built")


def test_nearest_hits_on_a_cube():
    v = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
                  [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
    faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (2, 3, 7), (2, 7, 6), (1, 2, 6), (1, 6, 5), (0, 4, 7), (0, 7, 3)]
    origins = np.array([[0.5, 0.5, 1.0], [0.5, 0.5, 1.0], [0.25, 0.5, 0.5]])
    dirs = np.array([[0, 0, -1.0], [0, 0, 1.0], [1, 0, 0.0]])
    dist, tri = raycast.nearest_hits(v[np.array(faces)], origins, dirs, 1e-9)
    assert dist[0] == pytest.approx(1) and tri[0] in (0, 1)  # top face down to the bottom
    assert np.isinf(dist[1]) and tri[1] == -1  # up from the top: nothing
    assert dist[2] == pytest.approx(0.75) and tri[2] in (8, 9)


def test_slotted_block():
    """20 mm cube with an 8 mm slot down to a 5 mm floor: walls 6 mm."""
    block = BRepPrimAPI_MakeBox(20, 20, 20).Shape()
    slot = BRepPrimAPI_MakeBox(gp_Pnt(6, -1, 5), 8, 22, 16).Shape()
    shape = BRepAlgoAPI_Cut(block, slot).Shape()
    res, issues = dfm.analyze(shape, export.face_meshes(shape))
    t, c = res["thicknessAnalysis"], res["clearanceAnalysis"]
    assert t["minThickness"] == pytest.approx(5, abs=1e-6)
    assert t["maxThickness"] == pytest.approx(20, abs=1e-6)
    assert (t["refThickness"], t["area"]) == (dfm.REF_THICKNESS, 0)
    assert c["minClearance"] == pytest.approx(8, abs=1e-6)  # wall to wall across the slot
    assert c["maxClearance"] == pytest.approx(8, abs=1e-6)
    assert c["area"] == 0
    assert dfm.warnings(res) == [] and issues == []
    # The floor is the thinnest wall, the slot's walls the smallest gap.
    for key, size in (("thinnestWall", 5), ("smallestGap", 8)):
        assert res[key]["value"] == pytest.approx(size, abs=1e-6) and len(res[key]["faceIds"]) == 2
    assert _normals(shape, res["thinnestWall"]["faceIds"]) == [(0, 0, -1), (0, 0, 1)]
    assert _normals(shape, res["smallestGap"]["faceIds"]) == [(-1, 0, 0), (1, 0, 0)]


def _normals(shape, face_ids):
    """The outward normals of plane faces, sorted."""
    meshes = export.face_meshes(shape)
    return sorted(tuple(int(round(x)) for x in meshes[f - 1][1][0]) for f in face_ids)


def test_a_sharp_edge_is_no_thin_wall():
    """A wedge thins out to nothing at its edge, where its two long faces
    meet: no wall, while the thickness measured there is small."""
    wedge = BRepPrimAPI_MakeWedge(20, 10, 20, 0).Shape()  # 10 mm high at one end, 0 at the other
    res, _ = dfm.analyze(wedge, export.face_meshes(wedge))
    assert res["thicknessAnalysis"]["minThickness"] < 0.5
    assert res["thinnestWall"]["value"] == pytest.approx(20, abs=1e-6)  # from side to side
    assert "smallestGap" not in res  # nothing on it faces another face


def test_thin_wall_and_narrow_gap_warn():
    """20 mm cube with a 0.6 mm slot leaving a 0.3 mm floor."""
    block = BRepPrimAPI_MakeBox(20, 20, 20).Shape()
    slot = BRepPrimAPI_MakeBox(gp_Pnt(10, -1, 0.3), 0.6, 22, 20).Shape()
    shape = BRepAlgoAPI_Cut(block, slot).Shape()
    res, issues = dfm.analyze(shape, export.face_meshes(shape))
    assert res["thicknessAnalysis"]["minThickness"] == pytest.approx(0.3, abs=1e-6)
    assert res["clearanceAnalysis"]["minClearance"] == pytest.approx(0.6, abs=1e-6)
    assert [w["code"] for w in dfm.warnings(res)] == [2204, 2205]
    # Drawn where the samples counted are: the floor under the slot (0.6 x
    # 20 mm, top and bottom; the block's bottom is one face, drawn in pieces
    # about 0.5 mm across) and the slot's two walls (20 x 19.7 mm).
    assert [name for name, _ in issues] == ["Thickness issues", "Clearance issues"]
    for (name, [(pos, _, tri)]), key, exact in zip(issues, ("thicknessAnalysis", "clearanceAnalysis"),
                                                   (2 * 0.6 * 20, 2 * 20 * 19.7)):
        t = pos[tri]
        drawn = 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1).sum()
        assert drawn == pytest.approx(exact, rel=0.25) and res[key]["area"] == pytest.approx(exact, rel=0.25)

def test_dfm_glb(tmp_path):
    block = BRepPrimAPI_MakeBox(20, 20, 20).Shape()
    slot = BRepPrimAPI_MakeBox(gp_Pnt(10, -1, 0.3), 0.6, 22, 20).Shape()
    shape = BRepAlgoAPI_Cut(block, slot).Shape()
    _, issues = dfm.analyze(shape, export.face_meshes(shape))
    export.write_groups_glb(tmp_path / "a_dfm.glb", "DFM Analysis", issues, export.DFM_COLORS)
    export.write_groups_glb(tmp_path / "b_dfm.glb", "DFM Analysis", [], export.DFM_COLORS)
    docs = []
    for name in ("a_dfm.glb", "b_dfm.glb"):
        data = (tmp_path / name).read_bytes()
        docs.append(json.loads(data[20:20 + struct.unpack_from("<I", data, 12)[0]]))
    assert docs[0]["nodes"] == [{"children": [1, 2], "name": "DFM Analysis"},
                                {"mesh": 0, "name": "Thickness issues"}, {"mesh": 1, "name": "Clearance issues"}]
    assert [m["pbrMetallicRoughness"]["baseColorFactor"] for m in docs[0]["materials"]] == [[1.0, 0.0, 0.0, 1.0]]
    assert docs[1]["nodes"] == [{"name": "DFM Analysis"}] and docs[1]["meshes"] == []


def test_one_sample_in_each_piece():
    points = np.array([[0, 0, 0], [10, 0, 0], [0, 4, 0], [10, 4, 0]], float)
    normals = np.tile([0, 0, 1.0], (4, 1))
    corners, centres, dirs, area, sources = dfm.samples(points, normals, np.array([[0, 1, 2], [1, 3, 2]]), 0.5)
    assert len(area) == 2 * 9 ** 2 and area.sum() == pytest.approx(40)  # k = ceil(sqrt(20) / 0.5)
    d = 0.5 * np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    assert np.allclose(d[:, 2], area)  # the pieces tile the triangles, turned as they are
    for (a, b, c), p in zip(corners[:, :, :2], centres[:, :2]):
        m = np.linalg.solve(np.array([b - a, c - a]).T, p - a)
        assert (m >= -1e-9).all() and m.sum() <= 1 + 1e-9  # each sample in its own piece
    assert np.allclose(dirs, [0, 0, 1])
    assert (sources == np.repeat([0, 1], 9 ** 2)).all()
