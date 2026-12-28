"""The records port against the old app: records_expected.json holds the
documents the app's own code (controller.js with Mongoose) stored for
records_input.json, a synthetic part touching every branch of the mapping."""
import datetime as dt
import json
import math
import os

from bson import ObjectId, json_util

from service import records

HERE = os.path.join(os.path.dirname(__file__), "fixtures")
IGNORE = {"_id", "createdAt", "updatedAt", "stagingPartsDataId"}
TABLES = {"holes": "feature_holes_tables", "warnings": "semantic_codes_warnings",
          "grooves": "nvgrooves_tables", "shafts": "feature_shafts_tables",
          "axis_bores": "feature_axisbores_tables"}


def _same(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, float):
        return (a != a and b != b) or (a == b and math.copysign(1, a) == math.copysign(1, b))
    if isinstance(a, list):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return a == b


def _check(expected, got):
    assert len(expected) == len(got)
    for e, g in zip(expected, got):
        assert list(e) == list(g)  # same fields, same order
        e = {k: v for k, v in e.items() if k not in IGNORE}
        g = {k: v for k, v in g.items() if k not in IGNORE}
        bad = {k: (e[k], g[k]) for k in e if not _same(e[k], g[k])}
        assert not bad


def test_same_documents_as_the_old_app():
    doc = json.load(open(os.path.join(HERE, "records_input.json")))
    expected = json_util.loads(open(os.path.join(HERE, "records_expected.json")).read(),
                               json_options=json_util.CANONICAL_JSON_OPTIONS)
    got = records.build(doc, "synth part.stp")
    _check(expected["staging_part_datas"], [got["staging"]])
    for key, collection in TABLES.items():
        _check(expected[collection], got[key])
    parent = got["staging"]["_id"]
    assert all(row["stagingPartsDataId"] == parent for key in TABLES for row in got[key])
    assert "createdAt" in got["holes"][0] and "createdAt" not in got["warnings"][0]


def test_answers_order_like_mongoose():
    got = records.build(json.load(open(os.path.join(HERE, "records_input.json"))), "synth part.stp")
    staging, hole, warning = (records.answer(d) for d in (got["staging"], got["holes"][0], got["warnings"][0]))
    assert list(staging)[-4:] == ["_id", "createdAt", "updatedAt", "__v"]
    assert list(hole)[-4:] == ["_id", "__v", "createdAt", "updatedAt"]
    assert list(warning)[-2:] == ["_id", "__v"]


def test_a_part_with_more_bodies_goes_for_review():
    doc = json.load(open(os.path.join(HERE, "records_input.json")))
    assert records.build(doc, "synth part.stp")["staging"]["unrecognized"] is False
    bodies = doc["parts"][0]["bodies"]
    bodies.append(bodies[0])  # (the app prices the first body only)
    assert records.build(doc, "synth part.stp")["staging"]["unrecognized"] is True


def test_javascript_rounding_and_or():
    assert records.round2(50.125) == 50.13 and records.round2(-0.004) == 0 and records.round2(None) == 0
    assert math.copysign(1, records.round2(-0.004)) < 0  # Math.round gives -0
    assert records.round2(math.inf) == math.inf and records.round2(True) == 0
    assert records.jor(0, 5) == 5 and records.jor([], 5) == [] and records.jor(math.nan, 1) == 1


def test_json_like_the_app():
    oid = ObjectId()
    when = dt.datetime(2026, 12, 23, 10, 5, 6, 789000, tzinfo=dt.timezone.utc)
    assert records.to_json({"_id": oid, "t": when, "r": [math.inf, 1.5]}) == {
        "_id": str(oid), "t": "2026-12-23T10:05:06.789Z", "r": [None, 1.5]}
