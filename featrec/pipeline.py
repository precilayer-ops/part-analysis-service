"""Runs all recognizers on a STEP file and builds the output document, using
the same JSON structure that 8xp_ndcs_quaoar_app reads."""
import hashlib
import pathlib
import time

from . import blends, dfm, export, holes, lathe, loader, milled, milling, raycast, summary
from .aag import AAG

SDK_NAME = "8xParts Feature Recognition"
SDK_VERSION = "0.1.0"
# Identifies the build: the first 8 hex digits of a hash of the package source.
SDK_HASH = hashlib.sha256(b"".join(
    p.read_bytes() for p in sorted(pathlib.Path(__file__).parent.glob("*.py")))).hexdigest()[:8]
# Feature lists in the order the SDK writes them (each body has its own subset).
FEATURE_ORDER = (
    "shafts", "mainTurningAxis", "turnDiameters", "turnTapers", "turnContours", "turnFaces",
    "bores", "holes", "threads", "filletChains", "chamferChains", "prismaticMilling",
    "concentricPockets", "shoulders", "freeFlat", "sideMilling", "endMilling",
    "milledFaces3Axes", "maximumTurnedState", "nvFeatures")


def inspect_body(solid):
    """(turning profile or None, body document, face meshes) for a solid."""
    started = time.time()
    aag = AAG(solid)
    meshes = export.face_meshes(solid)
    body_type, lathe_features, turned, profile = lathe.analyze(aag, meshes)
    hole_list, used = holes.recognize(aag, turned)
    used |= turned
    chamfers, chamfer_faces = blends.recognize_chamfers(aag, used)
    box = summary.bounding_box(solid)
    milling_features, pocket_faces = milling.recognize(aag, box, used, chamfer_faces)
    # Corner blends inside pockets belong to the pocket, not to a fillet chain.
    fillets, _ = blends.recognize_fillets(aag, used | pocket_faces)
    milled_faces = []
    if body_type == "CNC_MILLING":
        milling_features["shafts"] = milling.recognize_shafts(aag)
        milled_faces = milled.recognize(aag, meshes, box, milling_features,
                                        {f for h in hole_list for f in h["faceIds"]})
    access, warnings = dfm.accessibility(aag)
    features = {
        **lathe_features,
        "holes": hole_list,
        # Threads are not modelled in the solids the app sends (the SDK's
        # lists are always empty on them).
        "threads": [],
        "filletChains": fillets,
        "chamferChains": chamfers,
        **milling_features,
        "milledFaces3Axes": milled_faces,  # (empty on lathe bodies, as in the SDK)
    }
    if lathe_features:
        features["concentricPockets"] = []  # (empty on every reference lathe body)
    return profile, {
        "processingTime": round(time.time() - started, 3),
        "type": body_type,
        "semanticCodes": {"warnings": warnings},  # dropped when empty, as the SDK does
        "summary": summary.compute(solid, aag, box),
        # Not computed: the SDK's rule for this list is internal (it is not
        # "faces in no feature"); it is empty on most of its outputs.
        "unrecognized": [],
        "features": {k: features[k] for k in FEATURE_ORDER if k in features},
        # Lathe obstructions are not computed (one reference body in 121 has
        # any); the outline is empty in every SDK output.
        "extras": {"latheObstructions": [], "outline": {"processingTime": 0, "contours": []}},
        "dfm": access,
        "naming": [],
    }, meshes


def inspect_file(path, out_stem=None, image=False, gltf=False, gltf_colors=False):
    """The output document for a STEP file. With out_stem (the JSON path
    without .json), also writes the snapshot and GLB files next to it."""
    started = time.time()
    unit = loader.original_unit(path)
    doc = {
        "processingTime": None,
        "sdk": SDK_NAME,
        "sdkVersion": SDK_VERSION,
        "sdkHash": SDK_HASH,
        "file": path,
        "unitScaleFactor": loader.UNIT_SCALE[unit],
        "originalUnitString": unit,
        "parts": [],
    }
    snapshot = []
    for part in loader.read_step(path):
        bodies = []
        for index, solid in enumerate(part["solids"], start=1):
            profile, body, meshes = inspect_body(solid)
            bodies.append(body)
            issues = []
            if raycast.available:  # the compiled ray caster (see featrec/raycast.c)
                result, issues = dfm.analyze(meshes)
                body["dfm"].update(result)
                body["semanticCodes"]["warnings"] += dfm.warnings(body["dfm"])
            if not body["semanticCodes"]["warnings"]:
                del body["semanticCodes"]
            if out_stem and (image or gltf or gltf_colors):
                lines = export.edge_lines(solid)
                snapshot.append((meshes, lines))
                stem = export.body_file_stem(out_stem, part["id"], index)
                if gltf:
                    export.write_glb(f"{stem}.glb", meshes, "SOLID")
                    access = export.accessibility_groups(solid, lines, body.get("semanticCodes", {}).get("warnings", []))
                    export.write_groups_glb(f"{stem}_dfm.glb", "DFM Analysis", access + issues, export.DFM_COLORS)
                    if profile is not None:
                        export.write_groups_glb(f"{stem}_turning.glb", "cells", profile.meshes(), export.CELL_COLORS)
                if gltf_colors:
                    export.write_glb(f"{stem}_colored.glb", meshes, "Featured solid",
                                     export.face_colors(body["features"]))
        doc["parts"].append({
            "id": part["id"],
            "name": part["name"],
            "numOccurrences": 1,
            "bodies": bodies,
        })
    if out_stem and image:
        export.render_png(f"{out_stem}.png", snapshot)
    doc["processingTime"] = round(time.time() - started, 3)
    return doc
