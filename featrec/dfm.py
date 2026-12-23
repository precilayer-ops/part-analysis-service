"""DFM thickness and clearance, as the SDK reports them in body["dfm"].

The body's mesh (the one written to the GLB files) is sampled about every
SAMPLE_FRACTION of its bounding-box diagonal (the SDK meshes elements of
1/1000 to 1/100 of the diagonal), at least once per mesh triangle. From
every sample a ray goes inward (thickness: distance to the other side of the
material) and outward (clearance: distance to the next
wall of the part); min and max are taken over the samples that hit, and
"area" is the area of the samples below the reference value."""
import numpy as np

from . import raycast

REF_THICKNESS = 0.5  # mm, the app's -tx
REF_CLEARANCE = 1.0  # mm, the app's -cx
SAMPLE_FRACTION = 1e-2  # sample spacing, as a fraction of the diagonal
RAY_EPS = 1e-7  # hits closer than this fraction of the diagonal are the start face
R2_A, R2_B = 0.7548776662466927, 0.5698402909980532  # R2 low-discrepancy sequence


def _merge(meshes):
    meshes = [m for m in meshes if len(m[2])]
    offsets = np.cumsum([0] + [len(p) for p, _, _ in meshes])[:-1]
    points = np.concatenate([p for p, _, _ in meshes])
    normals = np.concatenate([n for _, n, _ in meshes])
    triangles = np.concatenate([t.astype(np.int64) + o for (_, _, t), o in zip(meshes, offsets)])
    return points, normals, triangles


def samples(points, normals, triangles, spacing):
    """Sample points spread over the mesh, about one per spacing x spacing
    of area and at least one per triangle (the centroid). Points inside a
    triangle follow a low-discrepancy sequence. Returns positions, unit
    normals (interpolated from the vertex normals) and the area each stands for."""
    a, b, c = (points[triangles[:, i]] for i in range(3))
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    count = np.maximum(np.ceil(area / spacing ** 2), 1).astype(np.int64)
    tri = np.repeat(np.arange(len(triangles)), count)
    j = np.arange(len(tri)) - np.repeat(np.cumsum(count) - count, count)
    # R2 sequence mapped uniformly onto the triangle; one sample = centroid.
    r1, r2 = ((j + 0.5) * R2_A) % 1.0, ((j + 0.5) * R2_B) % 1.0
    root = np.sqrt(r1)
    w = np.stack([1 - root, root * (1 - r2), root * r2], axis=1)
    w[count[tri] == 1] = 1 / 3
    centres = sum(w[:, [i]] * (a, b, c)[i][tri] for i in range(3))
    n = sum(w[:, [i]] * normals[triangles[tri, i]] for i in range(3))
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-30)[:, None]
    return centres, n, (area / count)[tri]


def _summary(dist, area, ref, kind):
    hit = np.isfinite(dist)
    d = dist[hit]
    return {
        f"max{kind}": float(d.max()) if len(d) else 0.0,
        f"min{kind}": float(d.min()) if len(d) else 0.0,
        f"ref{kind}": ref,
        "area": float(area[hit][d < ref].sum()),
    }


def analyze(meshes):
    """{"thicknessAnalysis": ..., "clearanceAnalysis": ...} for a body, from
    its face meshes (export.face_meshes)."""
    points, normals, triangles = _merge(meshes)
    if not len(triangles):
        return {"thicknessAnalysis": _summary(np.zeros(0), np.zeros(0), REF_THICKNESS, "Thickness"),
                "clearanceAnalysis": _summary(np.zeros(0), np.zeros(0), REF_CLEARANCE, "Clearance")}
    diag = float(np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
    centres, dirs, area = samples(points, normals, triangles, SAMPLE_FRACTION * diag)
    dist, _ = raycast.nearest_hits(points[triangles], np.concatenate([centres, centres]),
                                   np.concatenate([-dirs, dirs]), RAY_EPS * diag)
    n = len(centres)
    return {
        "thicknessAnalysis": _summary(dist[:n], area, REF_THICKNESS, "Thickness"),
        "clearanceAnalysis": _summary(dist[n:], area, REF_CLEARANCE, "Clearance"),
    }


def warnings(result):
    """The image's semantic warnings for a DFM result: a thickness issue when
    some area is thinner than the reference thickness, a clearance issue when
    some is closer than the reference clearance (both without face ids)."""
    out = []
    if result["thicknessAnalysis"]["area"] > 0:
        out.append({"code": 2204, "label": "cncCode_PartBody_Warn_ThicknessIssue"})
    if result["clearanceAnalysis"]["area"] > 0:
        out.append({"code": 2205, "label": "cncCode_PartBody_Warn_ClearanceIssue"})
    return out
