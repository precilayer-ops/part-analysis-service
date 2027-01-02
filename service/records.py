"""The MongoDB records the old app (8xp_ndcs_quaoar_app, controller.js) wrote
for each file: one staging_part_data document and the holes, semantic
warnings, nv grooves, shafts and axis bores tables.

This is a field-for-field port, quirks included: same fields, same formulas,
same JavaScript arithmetic and rounding, and what Mongoose did when saving
(fields outside its schemas dropped, booleans stored as strings where the
schema says String, unset arrays stored as [], whole numbers as 32-bit ints).
Changing a formula here changes what the app's users see; do it deliberately."""
import datetime as dt
import math

from bson import ObjectId

INCH_FACTOR = 25.4
LATHE_TYPES = ("CNC_LATHE_MILLING", "CNC_LATHE")
COLLECTIONS = {  # Mongoose model name -> collection
    "staging": "staging_part_datas",
    "holes": "feature_holes_tables",
    "warnings": "semantic_codes_warnings",
    "grooves": "nvgrooves_tables",
    "shafts": "feature_shafts_tables",
    "axis_bores": "feature_axisbores_tables",
}
INT32 = 2 ** 31


# --- JavaScript semantics -------------------------------------------------

def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def truthy(v):
    if v is None or v is False:
        return False
    if _is_num(v):
        return v == v and v != 0
    if isinstance(v, str):
        return v != ""
    return True  # true, objects and arrays (even empty)


def jor(a, b):
    """a || b"""
    return a if truthy(a) else b


def get(obj, *path):
    """obj?.a?.b ... (None for undefined)"""
    for key in path:
        if isinstance(obj, dict):
            obj = obj.get(key)
        elif isinstance(obj, list) and isinstance(key, int) and 0 <= key < len(obj):
            obj = obj[key]
        else:
            return None
    return obj


def length(v):
    """v?.length"""
    return len(v) if isinstance(v, (list, str)) else None


def num(v):
    """v as a JavaScript number in arithmetic (undefined -> NaN)."""
    if v is None:
        return math.nan
    if isinstance(v, bool):
        return int(v)
    return v


def div(a, b):
    a, b = num(a), num(b)
    if b == 0:
        if a != a or a == 0:
            return math.nan
        return math.copysign(math.inf, a) * math.copysign(1, b)
    return a / b


def gt(a, b):
    return _is_num(a) and _is_num(b) and a > b


def lt(a, b):
    return _is_num(a) and _is_num(b) and a < b


def js_round(x):
    """Math.round: halves go up."""
    if not math.isfinite(x):
        return x
    r = math.floor(x)
    r = r + 1 if x - r >= 0.5 else r
    return -0.0 if r == 0 and (x < 0 or math.copysign(1, x) < 0) else r


def round2(v):
    """roundToTwoDigits from the app's helper.js."""
    if not _is_num(v) or v != v:
        return 0
    return js_round(v * 100) / 100


def area_sum(arr):
    """(arr || []).reduce((sum, f) => sum + (f?.area || 0), 0)"""
    total = 0
    for f in arr if isinstance(arr, list) else []:
        total = total + jor(get(f, "area"), 0)
    return total


def reduce_max(items, key, start):
    best = start
    for item in items:
        if gt(get(item, key), get(best, key)):
            best = item
    return best


def reduce_min(items, key, start):
    best = start
    for item in items:
        if lt(get(item, key), get(best, key)):
            best = item
    return best


def _bson_number(v):
    """How the app's driver stored a JavaScript number."""
    if isinstance(v, float) and v.is_integer() and -INT32 <= v < INT32 and math.copysign(1, v) > 0:
        return int(v)
    if isinstance(v, int) and not -INT32 <= v < INT32:
        return float(v)
    return v


def _store(value):
    if _is_num(value):
        return _bson_number(value)
    if isinstance(value, list):
        return [_store(v) for v in value]
    return value


def _cast_string(v):
    if v is None:
        return None
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float) and v.is_integer():
        return str(int(v))
    return str(v)


def _number_array(v):
    if v is None:
        return []
    return [_bson_number(x) for x in (v if isinstance(v, list) else [v])]


def _string_array(v):
    if v is None:
        return []
    return [_cast_string(x) for x in (v if isinstance(v, list) else [v])]


def document(fields, now, timestamps=True, created=False):
    """A saved Mongoose document: _id, the schema's fields that are set,
    createdAt/updatedAt where the schema has timestamps, and __v, which
    insertMany puts before the timestamps and create (created) after them."""
    doc = {"_id": ObjectId()}
    doc.update({k: _store(v) for k, v in fields.items() if v is not None})
    if not created:
        doc["__v"] = 0
    if timestamps:
        doc["createdAt"] = doc["updatedAt"] = now
    if created:
        doc["__v"] = 0
    return doc


# --- the port of controller.js ------------------------------------------

def _shoulders(shoulders):
    out = {"features_shoulders_primary": 0, "features_shoulders_primary_area": 0,
           "features_shoulders_secondary": 0, "features_shoulders_secondary_area": 0}
    if not isinstance(shoulders, list):
        return out
    for shoulder in shoulders:
        for side in ("primary", "secondary"):
            faces = get(shoulder, side, "faces")
            if truthy(length(faces)):
                out[f"features_shoulders_{side}"] += len(faces)
                out[f"features_shoulders_{side}_area"] += area_sum(faces)
    return out


def _prismatic_area(features):
    if not isinstance(features, list):
        return 0
    total = 0
    for feature in features:
        configurations = get(feature, "configurations")
        if not isinstance(configurations, list):
            continue
        for config in configurations:
            for key in ("walls", "bottomFaces"):
                if isinstance(get(config, key), list):
                    total += area_sum(config[key])
    return round2(total)


def staging_fields(doc, original_name):
    body = get(doc, "parts", 0, "bodies", 0) or {}
    summary = get(body, "summary")
    features = jor(get(body, "features"), {})
    fillets = jor(get(features, "filletChains"), [])
    chamfers = jor(get(features, "chamferChains"), [])
    turned = get(features, "maximumTurnedState")
    lathe = get(body, "type") in LATHE_TYPES

    fillet_area = 0
    for chain in fillets:
        fillet_area = fillet_area + (2 * math.pi * num(jor(get(chain, "radius"), 0)) * num(jor(get(chain, "totalLength"), 0)))
    chamfer_area = 0
    for chain in chamfers:
        chamfer_area = chamfer_area + num(jor(get(chain, "totalLength"), 0)) * num(jor(get(chain, "maxWidth"), 0))

    if lathe:
        box_volume = (math.pi * round2(div(jor(get(turned, "maxDiameter"), 0), 2)) ** 2
                      * round2(jor(get(turned, "length"), 0)))
    else:
        box_volume = (round2(jor(get(summary, "bboxDx"), 0)) * round2(jor(get(summary, "bboxDy"), 0))
                      * round2(jor(get(summary, "bboxDz"), 0)))
    ld_ratio = jor(div(round2(jor(get(turned, "length"), 0)), round2(jor(get(turned, "maxDiameter"), 0)))
                   if lathe else 0, 0)

    face_areas = get(summary, "faceAreas")
    face_area_sum = None
    if isinstance(face_areas, list):
        face_area_sum = 0
        for a in face_areas:
            face_area_sum = face_area_sum + num(a)

    def count(key):
        return jor(length(get(features, key)), 0)

    f = {
        "file": jor(get(doc, "file"), None),
        "unitScaleFactor": jor(get(doc, "unitScaleFactor"), 1),
        "originalUnitString": jor(get(doc, "originalUnitString"), ""),
        "name": jor(jor(get(doc, "parts", 0, "name"), original_name), ""),
        "processingTime": jor(get(body, "processingTime"), 0),
        "type": jor(get(body, "type"), ""),
        "warnings": jor(length(get(body, "semanticCodes", "warnings")), 0),
        "numVertices": jor(get(summary, "numVertices"), 0),
        "numEdges": jor(get(summary, "numEdges"), 0),
        "numFaces": jor(get(summary, "numFaces"), 0),
        "num3dMilledFaces": jor(get(summary, "num3dMilledFaces"), 0),
        "numSolids": jor(get(summary, "numSolids"), 0),
    }
    for axis in "xyz":
        f[f"bboxD{axis}_mm"] = round2(get(summary, f"bboxD{axis}"))
        f[f"bboxD{axis}_in"] = round2(div(jor(get(summary, f"bboxD{axis}"), 0), INCH_FACTOR))
    f.update({
        "totalEdgeLength": round2(get(summary, "totalEdgeLength")),
        "totalFaceArea": round2(get(summary, "totalFaceArea")),
        "total3dFaceArea": round2(get(summary, "total3dFaceArea")),
        "totalVolume_mm3": round2(get(summary, "totalVolume")),
        "faceAreas": round2(jor(face_area_sum, 0)),
        # The app prices the first body alone: a part with more bodies is
        # flagged too (a change from the old app), so it goes for review.
        "unrecognized": length(get(body, "unrecognized")) != 0 or (length(get(doc, "parts", 0, "bodies")) or 0) > 1,
        "maxDiameter": round2(jor(get(turned, "maxDiameter"), 0)),
        "max_length": round2(jor(get(turned, "length"), 0)),
        "features_turnDiameters": count("turnDiameters"),
        "features_turnTapers": count("turnTapers"),
        "features_turnContours": count("turnContours"),
        "features_turnFaces": count("turnFaces"),
        "features_bores": count("bores"),
        "features_shafts": count("shafts"),
        "features_holes": count("holes"),
        "features_filletChains": count("filletChains"),
        "features_filletChains_areas": fillet_area,
        "features_chamferChains": count("chamferChains"),
        "features_chamferChains_areas": chamfer_area,
        "features_prismaticMilling": count("prismaticMilling"),
        "features_prismaticMilling_areas": _prismatic_area(get(features, "prismaticMilling")),
        "features_freeFlat": count("freeFlat"),
        "features_freeFlat_areas": round2(area_sum(get(features, "freeFlat"))),
        "features_sideMilling": count("sideMilling"),
        "features_sideMilling_areas": round2(area_sum(get(features, "sideMilling"))),
        "features_endMilling": count("endMilling"),
        "features_endMilling_areas": round2(area_sum(get(features, "endMilling"))),
        "extras_latheObstructions": not truthy(get(features, "latheObstructions")),
    })
    for check, key in (("faceAccessibility", "inaccessibleArea"), ("faceAccessibility", "numInaccessibleFaces"),
                       ("edgeAccessibility", "inaccessibleLength"), ("edgeAccessibility", "numInaccessibleEdges"),
                       ("thicknessAnalysis", "maxThickness"), ("thicknessAnalysis", "minThickness"),
                       ("clearanceAnalysis", "maxClearance"), ("clearanceAnalysis", "minClearance")):
        f[f"dfm_{check}_{key}"] = jor(get(body, "dfm", check, key), 0)
    f.update({
        "bounding_box_volume_mm3": box_volume,
        "bounding_box_volume_in3": round2(div(box_volume, INCH_FACTOR)),
        "dfm_LD_ratio_turned_part": ld_ratio,
        "dfm_isAssembly_bypass": length(get(doc, "parts")) == 1,
        "refId_version_filename": "",
    })
    f.update(_shoulders(get(features, "shoulders")))
    # features_shoulders is never set, so it adds 0 (as in the app).
    f["no_of_features"] = (
        f["features_turnDiameters"] + f["features_turnTapers"] + f["features_turnContours"]
        + f["features_turnFaces"] + f["features_bores"] + f["features_holes"]
        + math.floor(f["features_filletChains"] / 3) + math.floor(f["features_chamferChains"] / 3)
        + f["features_prismaticMilling"] + 0 + f["features_freeFlat"] + f["features_sideMilling"]
        + f["features_endMilling"])
    f["nvFeatures_nvGrooves"] = length(get(features, "nvFeatures", "nvGrooves"))
    return f


STAGING_ORDER = (
    "file", "unitScaleFactor", "originalUnitString", "name", "processingTime", "type", "warnings",
    "numVertices", "numEdges", "numFaces", "num3dMilledFaces", "numSolids", "bboxDx_mm", "bboxDx_in",
    "bboxDy_mm", "bboxDy_in", "bboxDz_mm", "bboxDz_in", "totalEdgeLength", "totalFaceArea",
    "total3dFaceArea", "totalVolume_mm3", "faceAreas", "unrecognized", "maxDiameter", "max_length",
    "features_turnDiameters", "features_turnTapers", "features_turnContours", "features_turnFaces",
    "features_bores", "features_holes", "features_shafts", "features_filletChains",
    "features_filletChains_areas", "features_chamferChains", "features_chamferChains_areas",
    "features_prismaticMilling", "features_prismaticMilling_areas", "features_shoulders_primary",
    "features_shoulders_primary_area", "features_shoulders_secondary", "features_shoulders_secondary_area",
    "features_freeFlat", "features_freeFlat_areas", "features_sideMilling", "features_sideMilling_areas",
    "features_endMilling", "features_endMilling_areas", "no_of_features", "nvFeatures_nvGrooves",
    "extras_latheObstructions", "dfm_faceAccessibility_inaccessibleArea",
    "dfm_faceAccessibility_numInaccessibleFaces", "dfm_edgeAccessibility_inaccessibleLength",
    "dfm_edgeAccessibility_numInaccessibleEdges", "dfm_thicknessAnalysis_maxThickness",
    "dfm_thicknessAnalysis_minThickness", "dfm_clearanceAnalysis_maxClearance",
    "dfm_clearanceAnalysis_minClearance", "bounding_box_volume_mm3", "bounding_box_volume_in3",
    "dfm_LD_ratio_turned_part", "dfm_isAssembly_bypass", "refId_version_filename",
)


def _threads(items):
    t = reduce_max(items, "majorDiameter", {"majorDiameter": 0})
    return {
        "threads_minorDiameter": round2(jor(get(t, "minorDiameter"), 0)),
        "threads_majorDiameter": round2(jor(get(t, "majorDiameter"), 0)),
        "threads_pitch": round2(jor(get(t, "pitch"), 0)),
        "threads_depth": round2(jor(get(t, "length"), 0)),
    }


def _hole(hole, parent):
    bores = jor(get(hole, "bores"), [])
    big = reduce_max(bores, "diameter", {"diameter": 0, "depth": 0})
    small = reduce_min(bores, "diameter", {"diameter": math.inf, "depth": math.inf})
    sinks = jor(get(hole, "countersinks"), [])
    sink = reduce_max(sinks, "diameter", {"diameter": 0, "depth": 0, "angle": 0})
    cbores = jor(get(hole, "counterbores"), [])
    cbore = reduce_max(cbores, "diameter", {"diameter": 0, "depth": 0})
    bores_diameter = round2(jor(get(big, "diameter"), 0))
    bores_depth = round2(jor(get(big, "depth"), 0))
    cb_diameter = round2(jor(get(cbore, "diameter"), 0))
    cb_depth = round2(jor(get(cbore, "depth"), 0))
    threads = _threads(jor(get(hole, "threads"), []))
    return {  # schema order; bores_min_depth is not in the schema
        "faceIds": _number_array(get(hole, "faceIds")),
        "fullyRecognized": _cast_string(get(hole, "fullyRecognized")),
        "totalDepth": round2(get(hole, "totalDepth")),
        "bores_diameter": round2(jor(get(small, "diameter"), 0)),  # the smallest bore, as in the app
        "bores_depth": bores_depth,
        "bores_ratio": round2(div(bores_depth, bores_diameter)),
        "countersinks_diameter": round2(jor(get(sink, "diameter"), 0)),
        "countersinks_depth": round2(jor(get(sink, "depth"), 0)),
        "countersinks_angle_deg": round2(jor(get(sink, "angle"), 0)),
        "counterbores_diameter": cb_diameter,
        "counterbores_depth": cb_depth,
        "counterbores_ratio": round2(div(cb_depth, cb_diameter)),
        **threads,
        "cnc_check_bores_ratio": round2(div(bores_depth, bores_diameter)) <= 10,
        "cnc_check_counterbores_ratio": round2(div(cb_depth, cb_diameter)) <= 3,
        "stagingPartsDataId": parent,
    }


def _axis_bore(bore, parent):
    state = get(bore, "maximumState")
    ratio = round2(jor(div(get(state, "length"), get(state, "maxDiameter")), 0))
    threads = _threads(jor(get(bore, "threads"), []))
    unrecognized = (not truthy(get(state, "length")) or not truthy(get(state, "contourLength"))
                    or truthy(get(state, "maxDiameter")))
    return {
        "fullyRecognized": _cast_string(not unrecognized),
        "axisbores_diameter": round2(jor(get(state, "maxDiameter"), 0)),
        "axisbores_depth": round2(jor(get(state, "length"), 0)),
        "axisbores_contours": truthy(get(state, "contourLength")),
        "axisbores_taper": truthy(length(get(bore, "boreTapers"))),
        "axisbores_ratio": ratio,
        **threads,
        "cnc_check_axisbores_ratio": ratio <= 10,
        "stagingPartsDataId": parent,
    }


def build(doc, original_name, now=None):
    """{"staging": document, "holes": [...], "warnings": [...], "grooves": [...],
    "shafts": [...], "axis_bores": [...]} for the featrec JSON doc."""
    now = now or dt.datetime.now(dt.timezone.utc).replace(microsecond=0)
    fields = staging_fields(doc, original_name)
    staging = document({k: fields[k] for k in STAGING_ORDER}, now, created=True)
    parent = staging["_id"]
    features = get(doc, "parts", 0, "bodies", 0, "features")
    out = {"staging": staging, "holes": [], "warnings": [], "grooves": [], "shafts": [], "axis_bores": []}
    if truthy(fields["features_holes"]):
        out["holes"] = [document(_hole(h, parent), now) for h in get(features, "holes")]
    if truthy(fields["features_bores"]):
        out["axis_bores"] = [document(_axis_bore(b, parent), now) for b in get(features, "bores")]
    if truthy(fields["warnings"]):
        out["warnings"] = [document({
            "code": num(get(w, "code")) if get(w, "code") is not None else None,
            "label": _cast_string(get(w, "label")),
            "faceIds": _number_array(get(w, "faceIds")),
            "vertexIds": _number_array(get(w, "vertexIds")),
            "stagingPartsDataId": parent,
        }, now, timestamps=False) for w in get(doc, "parts", 0, "bodies", 0, "semanticCodes", "warnings")]
    if truthy(fields["nvFeatures_nvGrooves"]):
        out["grooves"] = [document({
            "cellId": get(g, "cellId"),
            "segmentIds": _number_array(get(g, "segmentIds")),
            "basicPosition": _string_array(get(g, "basicPosition")),
            "label": "",
            "volume": round2(jor(get(g, "volume"), 0)),
            "minDiameter": round2(jor(get(g, "minDiameter"), 0)),
            "maxDiameter": round2(jor(get(g, "maxDiameter"), 0)),
            "maxLength": round2(jor(get(g, "maxLength"), 0)),
            "stagingPartsDataId": parent,
        }, now, timestamps=False) for g in get(features, "nvFeatures", "nvGrooves")]
    if truthy(fields["features_shafts"]):
        out["shafts"] = [document({
            "faceIds": _number_array(get(s, "faceIds")),
            "diameter": round2(jor(get(s, "diameter"), 0)),
            "length": round2(jor(get(s, "length"), 0)),
            "shaft_LD_ratio": round2(div(get(s, "length"), get(s, "diameter"))),
            "stagingPartsDataId": parent,
        }, now) for s in get(features, "shafts")]
    return out


def save(db, records):
    """Inserts the records as the app did: the staging document first, then
    the five tables."""
    db[COLLECTIONS["staging"]].insert_one(records["staging"])
    for key in ("holes", "warnings", "grooves", "shafts", "axis_bores"):
        if records[key]:
            db[COLLECTIONS[key]].insert_many(records[key])


def answer(doc):
    """A saved document as the app's answers showed it (Mongoose's toJSON):
    _id moves after the schema's fields."""
    tail = [k for k in doc if k in ("__v", "createdAt", "updatedAt")]
    keys = [k for k in doc if k != "_id" and k not in tail] + ["_id"] + tail
    return to_json({k: doc[k] for k in keys})


def to_json(value):
    """A value as the app's JSON answers carried it: ObjectId as hex, dates
    as ISO with milliseconds, non-finite numbers as null."""
    if isinstance(value, dict):
        return {k: to_json(v) for k, v in value.items()}
    if isinstance(value, list):
        return [to_json(v) for v in value]
    if isinstance(value, ObjectId):
        return str(value)
    if isinstance(value, dt.datetime):
        return value.astimezone(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.") + f"{value.microsecond // 1000:03d}Z"
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value
