"""MongoDB tables the old app did not have: what the analysis JSON holds
beyond the records it wrote (see records.py), linked to the same staging
document. They add to those records and change none of them.

Like the app's tables they describe the first body of the first part, with
lengths in mm. A value the part does not have is left out of its row."""
import datetime as dt

from . import records

COLLECTIONS = {
    "pockets": "feature_pockets_tables",
    "fillets": "feature_fillets_tables",
    "chamfers": "feature_chamfers_tables",
    "details": "part_analysis_details_tables",  # one row for each part
}
BLOCKED_EDGES = 2203  # the warning that lists them


def _rounded(value):
    return None if value is None else records.round2(value)


def _pocket(pocket):
    """Sizes of the pocket cut the first way the JSON lists."""
    cut = pocket["configurations"][0]
    curvature = max((w["maxConcaveCurvature"] or 0 for w in cut["walls"]), default=0)
    radius = 1 / curvature if curvature else None
    return {
        "faceIds": pocket["faceIds"],
        "floorFaceIds": [f["faceId"] for f in cut["bottomFaces"]],
        "axis": cut["axis"],
        "pocket_depth": _rounded(cut["depth"]),
        "pocket_clearance": _rounded(cut["clearance"]),
        "pocket_corner_radius": _rounded(radius),  # the tightest inside one of its walls
        "pocket_depth_ratio": _rounded(cut["depth"] / (2 * radius)) if radius and cut["depth"] is not None else None,
    }


def _fillet(chain):
    return {"faceIds": chain["faceIds"], "fillet_radius": _rounded(chain["radius"]),
            "fillet_length": _rounded(chain["totalLength"]), "fillet_convex": chain["convex"]}


def _chamfer(chain):
    return {"faceIds": chain["faceIds"], "chamfer_width": _rounded(chain["maxWidth"]),
            "chamfer_length": _rounded(chain["totalLength"])}


def _details(body, json_url):
    warnings = body.get("semanticCodes", {}).get("warnings", [])
    row = {
        "jsonFileUrl": json_url,
        "unrecognizedFaceIds": body["unrecognized"],
        "blockedEdgeIds": [e for w in warnings if w["code"] == BLOCKED_EDGES for e in w["edgeIds"]],
    }
    for key in ("thinnestWall", "smallestGap"):
        if key in body["dfm"]:
            row[f"{key}_value"] = _rounded(body["dfm"][key]["value"])
            row[f"{key}_faceIds"] = body["dfm"][key]["faceIds"]
    return row


def build(doc, parent, json_url):
    """{table: rows} for the featrec JSON doc, whose file is at json_url, and
    the staging document with the _id parent."""
    now = dt.datetime.now(dt.timezone.utc).replace(microsecond=0)
    bodies = doc["parts"][0]["bodies"]
    if bodies:
        features = bodies[0]["features"]
        rows = {
            "pockets": [_pocket(p) for p in features["prismaticMilling"]],
            "fillets": [_fillet(c) for c in features["filletChains"]],
            "chamfers": [_chamfer(c) for c in features["chamferChains"]],
            "details": [_details(bodies[0], json_url)],
        }
    else:  # an assembly can have parts without a solid
        rows = {"details": [{"jsonFileUrl": json_url}]}
    return {table: [records.document({**row, "stagingPartsDataId": parent}, now) for row in found]
            for table, found in rows.items()}


def create_indexes(db):
    for collection in COLLECTIONS.values():
        db[collection].create_index("stagingPartsDataId")


def save(db, tables):
    for table, rows in tables.items():
        if rows:
            db[COLLECTIONS[table]].insert_many(rows)
