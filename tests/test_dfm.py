"""DFM thickness and clearance (needs the compiled ray caster; the Docker
image builds it, see featrec/raycast.c)."""
import numpy as np
import pytest
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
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
    res = dfm.analyze(export.face_meshes(BRepAlgoAPI_Cut(block, slot).Shape()))
    t, c = res["thicknessAnalysis"], res["clearanceAnalysis"]
    assert t["minThickness"] == pytest.approx(5, abs=1e-6)
    assert t["maxThickness"] == pytest.approx(20, abs=1e-6)
    assert (t["refThickness"], t["area"]) == (dfm.REF_THICKNESS, 0)
    assert c["minClearance"] == pytest.approx(8, abs=1e-6)  # wall to wall across the slot
    assert c["maxClearance"] == pytest.approx(8, abs=1e-6)
    assert c["area"] == 0
    assert dfm.warnings(res) == []


def test_thin_wall_and_narrow_gap_warn():
    """20 mm cube with a 0.6 mm slot leaving a 0.3 mm floor."""
    block = BRepPrimAPI_MakeBox(20, 20, 20).Shape()
    slot = BRepPrimAPI_MakeBox(gp_Pnt(10, -1, 0.3), 0.6, 22, 20).Shape()
    res = dfm.analyze(export.face_meshes(BRepAlgoAPI_Cut(block, slot).Shape()))
    assert res["thicknessAnalysis"]["minThickness"] == pytest.approx(0.3, abs=1e-6)
    assert res["clearanceAnalysis"]["minClearance"] == pytest.approx(0.6, abs=1e-6)
    assert [w["code"] for w in dfm.warnings(res)] == [2204, 2205]
