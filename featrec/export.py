"""Output files next to the JSON, named as the Quaoar SDK names them:
<name>.png (snapshot), <name>_<part>_<body>.glb (mesh, one primitive per
face), <name>_<part>_<body>_colored.glb (faces colored by feature) and
<name>_<part>_<body>_dfm.glb (the DFM thickness and clearance issues)."""
import json
import math
import struct

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Splitter
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy, BRepBuilderAPI_MakeFace
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Plane
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_VERTEX, TopAbs_WIRE
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopTools import TopTools_IndexedMapOfShape, TopTools_ListOfShape
from OCP.TopoDS import TopoDS, TopoDS_Compound
from PIL import Image

from . import geom

MESH_DEFLECTION = 0.1  # mm
MESH_ANGLE = 0.5  # rad
# The mesher needs about 1 GB for a plane with 1,400 openings (a cooling
# plate): a plane with more than CROWDED openings (reference parts: to 136) is
# cut into tiles of about TILE_OPENINGS each, meshed one by one.
CROWDED = 300
TILE_OPENINGS = 100
GENERATOR = "8xParts Feature Recognition"

# Face colors of the colored GLB (sRGB 0-255), by feature, as the SDK uses them.
GRAY = (180, 180, 180)  # not part of any feature
COLORS = {
    "chamfer": (20, 100, 250),
    "sideMilling": (30, 150, 80),
    "prismaticMilling": (20, 100, 40),
    "shoulder": (160, 200, 50),
    "hole": (150, 250, 50),
    "flat": (60, 160, 30),  # free flats and end milling
    "turnFaces": (15, 215, 190),
    "turnDiameters": (0, 160, 230),
    "turnTapers": (0, 100, 200),
    "turnContours": (100, 160, 230),
    "boreFaces": (160, 60, 250),
    "boreDiameters": (230, 60, 230),
    "boreTapers": (200, 60, 220),
    # Assumption: no reference part has a bore contour; shown like diameters.
    "boreContours": (230, 60, 230),
    "fillet": (180, 180, 110),
}

IMAGE_SIZE = 600
IMAGE_MARGIN = 0.045  # fraction of the image left free on each side
VIEW = np.array([1.0, -1.0, 1.0]) / np.sqrt(3.0)  # towards the eye (isometric)
# Gray level = SHADE_AMBIENT + SHADE_DIFFUSE * |normal . VIEW| (a headlight),
# fitted to the reference snapshots; face boundaries are drawn EDGE_GRAY.
SHADE_AMBIENT = 106.6
SHADE_DIFFUSE = 125.5
EDGE_GRAY = 229
EDGE_DEPTH_TOL = 0.5  # mm: edges show through this much of the surface in front


def face_colors(features):
    """{face id: color}; where features share a face the first rule wins."""
    rules = [
        ("chamfer", [f for c in features.get("chamferChains", []) for f in c["faceIds"]]),
        ("sideMilling", [x["faceId"] for x in features.get("sideMilling", [])]),
        ("prismaticMilling", [f for p in features.get("prismaticMilling", []) for f in p["faceIds"]]),
        ("shoulder", [x["faceId"] for s in features.get("shoulders", [])
                      for x in s["primary"]["faces"] + s["secondary"]["faces"]]),
        ("hole", [f for h in features.get("holes", []) for f in h["faceIds"]]),
        ("flat", [x["faceId"] for k in ("freeFlat", "endMilling") for x in features.get(k, [])]),
    ]
    rules += [(k, features.get(k, [])) for k in
              ("turnFaces", "turnDiameters", "turnTapers", "turnContours")]
    rules += [(k, [f for b in features.get("bores", []) for f in b[k]]) for k in
              ("boreFaces", "boreDiameters", "boreTapers", "boreContours")]
    rules.append(("fillet", [f for c in features.get("filletChains", []) for f in c["faceIds"]]))
    colors = {}
    for name, faces in rules:
        for f in faces:
            colors.setdefault(f, COLORS[name])
    return colors


def _gltf_axes(a):
    """OCCT is Z-up, glTF is Y-up: (x, y, z) -> (x, z, -y)."""
    return np.stack([a[:, 0], a[:, 2], -a[:, 1]], axis=1)


def mesh_inside(face, deflection):
    """False when the face's mesh has a node further outside the face's own
    box than the box is wide: on some faces of invalid solids the mesher
    leaves a node it never set, anywhere in space. (Sound meshes of cones,
    tori and freeform faces do reach a little past that box.)"""
    exact, meshed = Bnd_Box(), Bnd_Box()
    BRepBndLib.Add_s(face, exact, False)
    BRepBndLib.Add_s(face, meshed, True)
    e = exact.Get()
    exact.Enlarge(max(max(e[k + 3] - e[k] for k in range(3)), deflection))
    lo, hi = exact.Get()[:3], exact.Get()[3:]
    m = meshed.Get()
    return all(lo[k] <= m[k] and m[k + 3] <= hi[k] for k in range(3))


def mesh_alone(face, deflection, angle):
    """A copy of the face meshed on its own (its solid left as it is)."""
    alone = TopoDS.Face_s(BRepBuilderAPI_Copy(face, True, False).Shape())
    BRepMesh_IncrementalMesh(alone, deflection, False, angle, False)
    return alone


def _mapped(shape, kind):
    """The shape's distinct subshapes of a kind, in id order."""
    found = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, kind, found)
    return [found.FindKey(i) for i in range(1, found.Extent() + 1)]


def split_crowded(solid):
    """(the solid's planes with more than CROWDED openings, what is left of
    it to mesh: the solid itself when there are none)."""
    crowded, rest = [], TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(rest)
    for shape in _mapped(solid, TopAbs_FACE):
        face = TopoDS.Face_s(shape)
        if (BRepAdaptor_Surface(face, False).GetType() == GeomAbs_Plane
                and len(_mapped(face, TopAbs_WIRE)) - 1 > CROWDED):
            crowded.append(face)
        else:
            builder.Add(rest, face)
    return crowded, rest if crowded else solid


def _tiles(face):
    """The plane cut into a grid of tiles (as it is where the cut fails)."""
    n = math.ceil(math.sqrt(len(_mapped(face, TopAbs_WIRE)) / TILE_OPENINGS))
    pos = BRepAdaptor_Surface(face).Plane().Position()
    origin = gp_Vec(pos.Location().XYZ())
    x, y = gp_Vec(pos.XDirection()), gp_Vec(pos.YDirection())
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face)
    size = u1 - u0 + v1 - v0
    faces, cuts = TopTools_ListOfShape(), TopTools_ListOfShape()
    faces.Append(face)
    for start, end, along, middle in ((u0, u1, x, y * ((v0 + v1) / 2)), (v0, v1, y, x * ((u0 + u1) / 2))):
        for i in range(1, n):
            at = origin + middle + along * (start + (end - start) * i / n)
            plane = gp_Pln(gp_Pnt(at.XYZ()), gp_Dir(along))
            cuts.Append(BRepBuilderAPI_MakeFace(plane, -size, size, -size, size).Face())
    splitter = BRepAlgoAPI_Splitter()
    splitter.SetArguments(faces)
    splitter.SetTools(cuts)
    splitter.Build()
    return splitter.Shape() if splitter.IsDone() else face


def _face_mesh(face):
    """The mesh already on a face: see face_meshes."""
    loc = TopLoc_Location()
    tri = BRep_Tool.Triangulation_s(face, loc)
    if tri is not None and not mesh_inside(face, MESH_DEFLECTION):
        face = mesh_alone(face, MESH_DEFLECTION, MESH_ANGLE)
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
    if tri is None:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), dtype=np.uint32)
    BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
    trsf = loc.Transformation()
    pts, nrm = [], []
    for k in range(1, tri.NbNodes() + 1):
        pts.append(tri.Node(k).Transformed(trsf).Coord())
        nrm.append(tri.Normal(k).Transformed(trsf).Coord())
    tris = np.array([tri.Triangle(k).Get() for k in range(1, tri.NbTriangles() + 1)],
                    dtype=np.uint32) - 1
    nrm = np.array(nrm)
    if face.Orientation() == TopAbs_REVERSED:
        tris = tris[:, ::-1]
        nrm = -nrm
    return np.array(pts), nrm, np.ascontiguousarray(tris)


def _tiled_mesh(face):
    """The mesh of a crowded plane, made tile by tile."""
    tiles = _tiles(face)
    BRepMesh_IncrementalMesh(tiles, MESH_DEFLECTION, False, MESH_ANGLE, True)
    return merged([_face_mesh(TopoDS.Face_s(t)) for t in _mapped(tiles, TopAbs_FACE)])


def merged(meshes):
    """One mesh of several (positions, normals, triangles)."""
    meshes = [m for m in meshes if len(m[2])]
    starts = np.cumsum([0] + [len(p) for p, _, _ in meshes])
    return (np.concatenate([p for p, _, _ in meshes]), np.concatenate([n for _, n, _ in meshes]),
            np.concatenate([t + int(k) for (_, _, t), k in zip(meshes, starts)]).astype(np.uint32))


def face_meshes(solid):
    """Per face (in face-id order): positions, normals (both N x 3, OCCT
    axes) and triangles (M x 3 indices, counter-clockwise seen from outside).
    Replaces any finer mesh already on the solid. A face meshed with stray
    nodes is meshed again on its own; a crowded plane is meshed in tiles, and
    gets no mesh on the solid."""
    BRepTools.Clean_s(solid)
    crowded, rest = split_crowded(solid)
    BRepMesh_IncrementalMesh(rest, MESH_DEFLECTION, False, MESH_ANGLE, True)
    return [_tiled_mesh(f) if any(f.IsSame(c) for c in crowded) else _face_mesh(f)
            for f in map(TopoDS.Face_s, _mapped(solid, TopAbs_FACE))]


def _pad4(b, fill=b"\0"):
    return b + fill * (-len(b) % 4)


def _buffers(meshes):
    """Buffer data for meshes [(positions, normals, triangles)] in OCCT axes
    (normals and triangles None for lines and points): (accessors,
    bufferViews, body, [primitive without material or mode]). Accessors run
    as the SDK writes them: every mesh's positions, then the normals, then
    the indices."""
    pos = [_gltf_axes(np.asarray(p, float)).astype(np.float32) if len(p) else np.zeros((0, 3), np.float32)
           for p, _, _ in meshes]
    nrm = [None if v is None else _gltf_axes(np.asarray(v, float)).astype(np.float32) if len(v)
           else np.zeros((0, 3), np.float32) for _, v, _ in meshes]
    idx = []
    for p, (_, _, t) in zip(pos, meshes):
        kind = np.uint16 if len(p) < 65536 else np.uint32
        idx.append(None if t is None else np.asarray(t).astype(kind).ravel())
    pos_bytes = b"".join(p.tobytes() for p in pos)
    nrm_bytes = b"".join(n.tobytes() for n in nrm if n is not None)
    idx_parts, offsets, at = [], [], 0
    for i in idx:
        offsets.append(at)
        if i is not None:
            data = _pad4(i.tobytes())
            idx_parts.append(data)
            at += len(data)
    idx_bytes = b"".join(idx_parts)
    accessors, prims, p_off = [], [], 0
    for p in pos:
        acc = {"bufferView": 0, "byteOffset": p_off, "componentType": 5126,
               "count": len(p), "type": "VEC3"}
        if len(p):
            acc["min"] = p.min(axis=0).tolist()
            acc["max"] = p.max(axis=0).tolist()
        prims.append({"attributes": {"POSITION": len(accessors)}})
        accessors.append(acc)
        p_off += p.nbytes
    n_off = 0
    for prim, v in zip(prims, nrm):
        if v is not None:
            prim["attributes"]["NORMAL"] = len(accessors)
            accessors.append({"bufferView": 1, "byteOffset": n_off, "componentType": 5126,
                              "count": len(v), "type": "VEC3"})
            n_off += v.nbytes
    for prim, i, off in zip(prims, idx, offsets):
        if i is not None:
            prim["indices"] = len(accessors)
            accessors.append({"bufferView": 2, "byteOffset": off,
                              "componentType": 5123 if i.dtype == np.uint16 else 5125,
                              "count": len(i), "type": "SCALAR"})
    views = [
        {"buffer": 0, "byteOffset": 0, "byteLength": len(pos_bytes), "byteStride": 12,
         "target": 34962},
        {"buffer": 0, "byteOffset": len(pos_bytes), "byteLength": len(nrm_bytes),
         "byteStride": 12, "target": 34962},
        {"buffer": 0, "byteOffset": len(pos_bytes) + len(nrm_bytes),
         "byteLength": len(idx_bytes), "target": 34963},
    ]
    for prim in prims:
        prim["attributes"] = dict(sorted(prim["attributes"].items()))
    return accessors, views, pos_bytes + nrm_bytes + idx_bytes, prims


def _material(rgb, index):
    return {"name": f"mat_{index}", "doubleSided": True,
            "pbrMetallicRoughness": {"baseColorFactor": list(rgb) + [1.0]}}


def write_glb(path, meshes, name, colors=None):
    """One mesh, one triangle primitive per face. With colors ({face id:
    rgb}), each primitive gets the material of its color and is named
    Face_<id>."""
    accessors, views, body, primitives = _buffers(meshes)
    materials, material_of = [], {}
    for k, prim in enumerate(primitives):
        prim["mode"] = 4
        if colors is not None:
            rgb = colors.get(k + 1, GRAY)
            if rgb not in material_of:
                material_of[rgb] = len(materials)
                materials.append(_material([c / 255 for c in rgb], len(materials)))
            prim["material"] = material_of[rgb]
            prim["name"] = f"Face_{k + 1}"
    doc = {
        "asset": {"generator": GENERATOR, "version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": name}],
        "meshes": [{"name": name, "primitives": primitives}],
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(body)}],
    }
    if materials:
        doc["materials"] = materials
    _write_glb_file(path, doc, body)


# Turning cell colors and DFM issue colors, as the SDK draws them.
CELL_COLORS = {"profile": (1.0, 1.0, 1.0), "nvStep": (0.451, 0.569, 0.745),
               "nvGroove": (0.784, 0.353, 0.980), "nvHole": (1.0, 0.667, 0.784)}
DFM_COLORS = {"Face issues": (1.0, 0.0, 0.0), "Edge issues": (1.0, 0.0, 0.0), "Vertex issues": (1.0, 0.0, 0.0),
              "Thickness issues": (1.0, 0.0, 0.0), "Clearance issues": (1.0, 0.0, 0.0)}
GROUP_MODES = {"Edge issues": 1, "Vertex issues": 0}  # glTF LINES and POINTS (triangles otherwise)


def accessibility_groups(solid, meshes, lines, warnings):
    """The DFM GLB's "Face issues", "Edge issues" and "Vertex issues" groups
    for a body's inaccessible-face (2202), inaccessible-edge (2203) and
    impossible-corner (2201) warnings; meshes are its face_meshes and lines
    its edge_lines. An edge is drawn as its segments; the SDK leaves the last
    point out (so the last segment is not drawn), and so do we."""
    found = {w["code"]: w for w in warnings}
    groups = []
    if 2202 in found:  # (one warning for each group of faces)
        groups.append(("Face issues", [merged([meshes[f - 1] for w in warnings if w["code"] == 2202
                                               for f in w["faceIds"]])]))
    if 2203 in found:
        points = [p for e in found[2203]["edgeIds"] if e in lines
                  for a, b in zip(lines[e][:-1], lines[e][1:]) for p in (a, b)]
        groups.append(("Edge issues", [(np.array(points[:-1]), None, None)]))
    if 2201 in found:
        vertices = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(solid, TopAbs_VERTEX, vertices)
        points = [BRep_Tool.Pnt_s(TopoDS.Vertex_s(vertices.FindKey(v))).Coord() for v in found[2201]["vertexIds"]]
        groups.append(("Vertex issues", [(np.array(points), None, None)]))
    return groups


def write_groups_glb(path, root, groups, colors):
    """A node root with one mesh per group [(name, [(positions, normals,
    triangles)])] under it, each in the material of its color (colors:
    {name: rgb}). Groups in GROUP_MODES are lines or points (normals and
    triangles None). Groups of one color share a material, but lines and
    points get one apart from triangles, as the SDK writes them. No groups:
    the root alone. The turning GLB (root "cells") and the DFM GLB (root
    "DFM Analysis")."""
    if not groups:
        doc = {"asset": {"generator": GENERATOR, "version": "2.0"}, "scene": 0,
               "scenes": [{"nodes": [0]}], "nodes": [{"name": root}], "meshes": [],
               "accessors": [], "bufferViews": [], "buffers": [{"byteLength": 0}]}
        _write_glb_file(path, doc, b"")
        return
    accessors, views, body, primitives = _buffers([m for _, meshes in groups for m in meshes])
    meshes, materials, material_of, at = [], [], {}, 0
    for name, group in groups:
        mode = GROUP_MODES.get(name, 4)
        key = (colors[name], mode == 4)
        if key not in material_of:
            material_of[key] = len(materials)
            materials.append(_material(colors[name], len(materials)))
        for prim in primitives[at:at + len(group)]:
            prim["material"] = material_of[key]
            prim["mode"] = mode
        meshes.append({"name": name, "primitives": primitives[at:at + len(group)]})
        at += len(group)
    doc = {
        "asset": {"generator": GENERATOR, "version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"children": list(range(1, len(groups) + 1)), "name": root}]
        + [{"mesh": k, "name": name} for k, (name, _) in enumerate(groups)],
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(body)}],
    }
    _write_glb_file(path, doc, body)


def _write_glb_file(path, doc, body):
    js = _pad4(json.dumps(doc, separators=(",", ":")).encode(), b" ")
    chunks = struct.pack("<II", len(js), 0x4E4F534A) + js
    if body:
        body = _pad4(body)
        chunks += struct.pack("<II", len(body), 0x004E4942) + body
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + len(chunks)) + chunks)


def edge_lines(solid):
    """{edge id: polyline} of the face boundary edges on the solid's current
    mesh (OCCT axes). Take them right after face_meshes: meshing another
    body that shares edges with this one replaces their polylines."""
    lines = {}
    edges = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(solid, TopAbs_EDGE, edges)
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(solid, TopAbs_FACE, faces)
    for i in range(1, faces.Extent() + 1):
        face = meshed = TopoDS.Face_s(faces.FindKey(i))
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None and not mesh_inside(face, MESH_DEFLECTION):
            meshed = mesh_alone(face, MESH_DEFLECTION, MESH_ANGLE)  # (as face_meshes does)
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(meshed, loc)
        if tri is None:
            continue
        trsf = loc.Transformation()
        own, drawn = TopTools_IndexedMapOfShape(), TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(face, TopAbs_EDGE, own)
        TopExp.MapShapes_s(meshed, TopAbs_EDGE, drawn)
        for j in range(1, own.Extent() + 1):
            eid = edges.FindIndex(own.FindKey(j))
            if eid in lines:
                continue
            poly = BRep_Tool.PolygonOnTriangulation_s(TopoDS.Edge_s(drawn.FindKey(j)), tri, loc)
            if poly is None:
                continue
            nodes = poly.Nodes()
            lines[eid] = np.array([tri.Node(nodes.Value(k)).Transformed(trsf).Coord()
                                   for k in range(nodes.Lower(), nodes.Upper() + 1)])
    for plane in split_crowded(solid)[0]:
        for edge in _mapped(plane, TopAbs_EDGE):
            if edges.FindIndex(edge) not in lines:  # (straight, between two crowded planes)
                lines[edges.FindIndex(edge)] = np.array([p.Coord() for p in geom.edge_points(TopoDS.Edge_s(edge))])
    return lines


def _view_basis():
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(up, VIEW)
    right /= np.linalg.norm(right)
    return right, np.cross(VIEW, right)


def _shade(normals):
    """Gray level of a surface with the given unit normals (rows)."""
    return np.clip(SHADE_AMBIENT + SHADE_DIFFUSE * np.abs(normals @ VIEW), 0, 255)




def placed(meshes, lines, trsf):
    """A body's face meshes and edge lines moved by trsf (a gp_Trsf), where
    the assembly puts it."""
    m = np.array([[trsf.Value(r, c) for c in range(1, 5)] for r in range(1, 4)])
    rot, move = m[:, :3], m[:, 3]

    def normals(n):
        n = n @ rot.T
        return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)

    return ([(p @ rot.T + move, normals(n), t) for p, n, t in meshes],
            {k: v @ rot.T + move for k, v in lines.items()})


def render_png(path, bodies):
    """Isometric gray snapshot of the bodies ([(face_meshes, edge_lines)]),
    face boundaries drawn as thin lines."""
    right, up = _view_basis()
    # Framing: the corners of the bodies' bounding box, centred, fill the
    # image up to the margin (the silhouette is usually a little smaller).
    pts = np.concatenate([p for meshes, _ in bodies for p, _, _ in meshes if len(p)] or
                         [np.zeros((1, 3))])
    (x0, y0, z0), (x1, y1, z1) = pts.min(axis=0), pts.max(axis=0)
    corners = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    sx, sy = corners @ right, corners @ up
    span = max(sx.max() - sx.min(), sy.max() - sy.min(), 1e-9)
    scale = IMAGE_SIZE * (1 - 2 * IMAGE_MARGIN) / span
    cx, cy = (sx.max() + sx.min()) / 2, (sy.max() + sy.min()) / 2

    def project(p):
        return np.stack([(p @ right - cx) * scale + IMAGE_SIZE / 2,
                         IMAGE_SIZE / 2 - (p @ up - cy) * scale,
                         p @ VIEW], axis=1)

    tris, shades = [], []
    for meshes, _ in bodies:
        for p, n, t in meshes:
            if len(t):
                tris.append(project(p)[t])
                shades.append(_shade(n)[t])
    image, depth = _rasterize(np.concatenate(tris) if tris else np.zeros((0, 3, 3)),
                              np.concatenate(shades) if shades else np.zeros((0, 3)))
    lines = [project(line) for _, body_lines in bodies for line in body_lines.values()]
    _draw_lines(image, depth, lines)
    Image.fromarray(image.reshape(IMAGE_SIZE, IMAGE_SIZE).astype(np.uint8)).convert("RGB").save(path)


RASTER_CHUNK = 1_000_000  # pixel samples evaluated per numpy batch (bounds memory)


def _rasterize(tris, shades):
    """Z-buffered, Gouraud-shaded triangles (T x 3 vertices of screen x, y
    and depth; T x 3 vertex grays): every triangle is cut into the pixel
    spans it covers on each row, so only covered pixels are evaluated, in
    batches of about RASTER_CHUNK pixels. Returns the flat image and depth
    buffers."""
    size = IMAGE_SIZE
    image = np.full(size * size, 255.0)
    depth = np.full(size * size, -np.inf)
    x, y = tris[:, :, 0], tris[:, :, 1]
    area = (x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0]) - (y[:, 1] - y[:, 0]) * (x[:, 2] - x[:, 0])
    ok = (np.abs(area) > 1e-12) & np.isfinite(tris).all(axis=(1, 2)) & np.isfinite(shades).all(axis=1)
    tris, shades, area, x, y = tris[ok], shades[ok], area[ok], x[ok], y[ok]
    # Rows whose pixel centres (r + 0.5) the triangle can cover.
    r0 = np.clip(np.ceil(y.min(axis=1) - 0.5), 0, size).astype(int)
    r1 = np.clip(np.floor(y.max(axis=1) - 0.5), -1, size - 1).astype(int)
    nrows = np.maximum(r1 - r0 + 1, 0)
    tri = np.repeat(np.arange(len(tris)), nrows)
    if not len(tri):
        return image, depth
    row = r0[tri] + np.arange(len(tri)) - np.repeat(np.cumsum(nrows) - nrows, nrows)
    yc = row + 0.5
    # Where the row crosses each of the three edges.
    xmin = np.full(len(tri), np.inf)
    xmax = np.full(len(tri), -np.inf)
    for i, j in ((0, 1), (1, 2), (2, 0)):
        px, py = x[tri, i], y[tri, i]
        qx, qy = x[tri, j], y[tri, j]
        crosses = ((py - yc) * (qy - yc) <= 0) & (py != qy)
        xs = px + (yc - py) * (qx - px) / np.where(crosses, qy - py, 1)
        xmin = np.where(crosses, np.minimum(xmin, xs), xmin)
        xmax = np.where(crosses, np.maximum(xmax, xs), xmax)
    c0 = np.clip(np.ceil(xmin - 0.5), 0, size).astype(int)
    c1 = np.clip(np.floor(xmax - 0.5), -1, size - 1).astype(int)
    width = np.maximum(c1 - c0 + 1, 0)
    # Batches of whole row spans, in triangle order.
    batch = np.cumsum(width) // RASTER_CHUNK
    for b in np.unique(batch):
        rows = np.nonzero(batch == b)[0]
        w = width[rows]
        span = np.repeat(rows, w)
        col = c0[span] + np.arange(len(span)) - np.repeat(np.cumsum(w) - w, w)
        t = tri[span]
        cx, cy = col + 0.5, row[span] + 0.5
        ax, ay, bx, by, qx, qy = x[t, 0], y[t, 0], x[t, 1], y[t, 1], x[t, 2], y[t, 2]
        w0 = ((bx - cx) * (qy - cy) - (by - cy) * (qx - cx)) / area[t]
        w1 = ((qx - cx) * (ay - cy) - (qy - cy) * (ax - cx)) / area[t]
        w2 = 1 - w0 - w1
        zs = w0 * tris[t, 0, 2] + w1 * tris[t, 1, 2] + w2 * tris[t, 2, 2]
        grays = w0 * shades[t, 0] + w1 * shades[t, 1] + w2 * shades[t, 2]
        idx = row[span] * size + col
        # Per pixel keep the nearest sample (on ties, the first triangle:
        # earlier batches hold earlier triangles, so they win ties too).
        sort = np.lexsort((-t, zs, idx))
        idx, zs, grays = idx[sort], zs[sort], grays[sort]
        last = np.r_[idx[1:] != idx[:-1], True]
        idx, zs, grays = idx[last], zs[last], grays[last]
        nearer = zs > depth[idx]
        image[idx[nearer]] = grays[nearer]
        depth[idx[nearer]] = zs[nearer]
    return image, depth


def _draw_lines(image, depth, lines):
    """Polylines (screen x, y, depth) as one-pixel lines where they are not
    hidden behind the surface by more than EDGE_DEPTH_TOL."""
    segments = [np.stack([s[:-1], s[1:]], axis=1) for s in lines if len(s) > 1]
    if not segments:
        return
    seg = np.concatenate(segments)
    seg = seg[np.isfinite(seg).all(axis=(1, 2))]
    # Segments longer than the image are clipped to it in steps (not pixels).
    steps = np.minimum(np.maximum(np.abs(seg[:, 1, 0] - seg[:, 0, 0]),
                                  np.abs(seg[:, 1, 1] - seg[:, 0, 1])), 4 * IMAGE_SIZE) + 1
    steps = steps.astype(int)
    batch = np.cumsum(steps + 1) // RASTER_CHUNK
    for k in np.unique(batch):
        part = batch == k
        a, b, n = seg[part, 0], seg[part, 1], steps[part]
        which = np.repeat(np.arange(len(n)), n + 1)
        t = (np.arange(len(which)) - np.repeat(np.cumsum(n + 1) - (n + 1), n + 1)) \
            / np.repeat(n, n + 1)
        p = a[which] + (b[which] - a[which]) * t[:, None]
        ok = (p[:, 0] >= 0) & (p[:, 1] >= 0) & (p[:, 0] < IMAGE_SIZE) & (p[:, 1] < IMAGE_SIZE)
        p = p[ok]
        flat = p[:, 1].astype(int) * IMAGE_SIZE + p[:, 0].astype(int)
        visible = p[:, 2] >= depth[flat] - EDGE_DEPTH_TOL
        image[flat[visible]] = EDGE_GRAY


def body_file_stem(json_stem, part_id, body_index):
    return f"{json_stem}_{part_id.replace(':', '-')}_{body_index}"
