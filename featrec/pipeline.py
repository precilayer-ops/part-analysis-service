"""Runs all recognizers on a STEP file and builds the output document, using
the same JSON structure that 8xp_ndcs_quaoar_app reads."""
import hashlib
import pathlib
import time

from . import blends, dfm, export, geom, holes, lathe, loader, milled, milling, raycast, summary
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
# Keys under which a feature lists face ids.
FACE_KEYS = {"faceId", "faceIds", "turnDiameters", "turnFaces", "turnTapers", "turnContours",
             "boreDiameters", "boreFaces", "boreTapers", "boreContours"}


def _listed_faces(doc, key=None):
    """The face ids a features document lists."""
    if isinstance(doc, dict):
        return set().union(*(_listed_faces(v, k) for k, v in doc.items()))
    if isinstance(doc, list):
        return set().union(*(_listed_faces(v, key) for v in doc))
    return {doc} if key in FACE_KEYS and isinstance(doc, int) else set()


def inspect_body(solid):
    """(turning profile or None, body document, face meshes) for a solid."""
    started = time.time()
    aag = AAG(solid)
    meshes = export.face_meshes(solid)
    body_type, lathe_features, turned, profile, obstructions = lathe.analyze(aag, meshes)
    hole_list, used = holes.recognize(aag, turned)
    used |= turned
    box = summary.bounding_box(solid)
    stock = {f for f in aag.ids() if aag.kinds[f] == geom.PLANE and milling.on_box(aag, f, box)}
    chamfers, chamfer_faces = blends.recognize_chamfers(aag, used, stock)
    milling_features, pocket_faces = milling.recognize(aag, box, used, chamfer_faces,
                                                       lathe_features.get("mainTurningAxis"))
    # Corner blends inside pockets belong to the pocket, not to a fillet chain.
    fillets, _ = blends.recognize_fillets(aag, used | pocket_faces)
    # A pocket with a freeform face no straight cut makes is beyond 2.5-axis
    # pocket recognition: it still counts, but its faces are also
    # unrecognized, so the app sends the part for review (as it does when the
    # SDK gives up on a pocket).
    uncertain = {f for p in milling_features["prismaticMilling"]
                 if milling.beyond_axes(aag, p) for f in p["faceIds"]}
    # So is a wall no side milling tool can come along from any direction (a
    # channel buried in the part): the SDK lists every such face it meets.
    uncertain |= {w["faceId"] for w in milling_features["sideMilling"] if not w["accessibleSideMillingAxes"]}
    milled_faces = []
    if body_type == "CNC_MILLING":
        milling_features["shafts"] = milling.recognize_shafts(aag)
        milled_faces = milled.recognize(aag, meshes, box, milling_features,
                                        {f for h in hole_list for f in h["faceIds"]})
    # (the SDK checks no face or edge of a CNC_LATHE body: it is all turned)
    access, warnings = dfm.accessibility(aag, meshes, set(aag.ids()) if body_type == "CNC_LATHE" else turned)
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
    # Unrecognized: the uncertain faces, and faces in no feature (the
    # milled-face list and the turned profile's segments are no features)
    # that are not turned either.
    listed = _listed_faces({k: v for k, v in features.items() if k not in ("milledFaces3Axes", "nvFeatures")})
    return profile, {
        "processingTime": round(time.time() - started, 3),
        "type": body_type,
        "semanticCodes": {"warnings": warnings},  # dropped when empty, as the SDK does
        "summary": summary.compute(solid, aag, box),
        "unrecognized": [f for f in sorted(aag.ids()) if f in uncertain or (f not in listed and f not in turned)],
        "features": {k: features[k] for k in FEATURE_ORDER if k in features},
        # (the outline is empty in every SDK output)
        "extras": {"latheObstructions": obstructions, "outline": {"processingTime": 0, "contours": []}},
        "dfm": access,
        "naming": [],
    }, meshes


def inspect_file(path, out_stem=None, image=False, gltf=False, gltf_colors=False):
    """The output document for a STEP or IGES file. With out_stem (the JSON path
    without .json), also writes the snapshot and GLB files next to it."""
    started = time.time()
    unit, parts = loader.read(path)
    if not any(part["solids"] for part in parts):
        # The SDK gives such a file a part with no bodies, which the app then
        # prices from zero volume: fail it instead, as an unreadable file.
        raise ValueError("The file contains no solid body (nothing to machine)")
    doc = {
        "processingTime": None,
        "sdk": SDK_NAME,
        "sdkVersion": SDK_VERSION,
        "sdkHash": SDK_HASH,
        "file": path,
        "unitScaleFactor": loader.UNIT_SCALE[unit.lower()],
        "originalUnitString": unit,
        "parts": [],
    }
    snapshot = []
    for part in parts:
        bodies = []
        for index, solid in enumerate(part["solids"], start=1):
            profile, body, meshes = inspect_body(solid)
            bodies.append(body)
            issues = []
            if raycast.available:  # the compiled ray caster (see featrec/raycast.c)
                result, issues = dfm.analyze(solid, meshes)
                body["dfm"].update(result)
                body["semanticCodes"]["warnings"] += dfm.warnings(body["dfm"])
            if not body["semanticCodes"]["warnings"]:
                del body["semanticCodes"]
            if out_stem and (image or gltf or gltf_colors):
                lines = export.edge_lines(solid)
                snapshot += [export.placed(meshes, lines, trsf) for trsf in part["placements"]]
                stem = export.body_file_stem(out_stem, part["id"], index)
                if gltf:
                    export.write_glb(f"{stem}.glb", meshes, "SOLID")
                    access = export.accessibility_groups(solid, meshes, lines,
                                                         body.get("semanticCodes", {}).get("warnings", []))
                    export.write_groups_glb(f"{stem}_dfm.glb", "DFM Analysis", access + issues, export.DFM_COLORS)
                    if profile is not None:
                        export.write_groups_glb(f"{stem}_turning.glb", "cells", profile.meshes(), export.CELL_COLORS)
                if gltf_colors:
                    export.write_glb(f"{stem}_colored.glb", meshes, "Featured solid",
                                     export.face_colors(body["features"]))
        doc["parts"].append({
            "id": part["id"],
            "name": part["name"],
            "numOccurrences": len(part["placements"]),
            "bodies": bodies,
        })
    if out_stem and image:
        export.render_png(f"{out_stem}.png", snapshot)
    doc["processingTime"] = round(time.time() - started, 3)
    return doc
