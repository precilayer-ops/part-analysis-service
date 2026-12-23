"""Compare our output with reference JSONs produced by the licensed Quaoar image.

Usage: python tools/compare.py <reference_dir> <step_dir>
<reference_dir> holds one sub-folder per part (<name>/<name>.json), as written by
tools/run_reference.sh. Features are matched by their exact face-id sets.
"""
import json
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from featrec.pipeline import inspect_file  # noqa: E402

SUMMARY_KEYS = ("numVertices", "numEdges", "numFaces", "numSolids", "bboxDx", "bboxDy",
                "bboxDz", "totalEdgeLength", "totalFaceArea", "totalVolume",
                "num3dMilledFaces", "total3dFaceArea")
REL_TOL = 1e-3


def close(a, b):
    return abs((a or 0) - (b or 0)) <= REL_TOL * max(1.0, abs(a or 0), abs(b or 0))


def by_faces(items):
    return {tuple(sorted(i["faceIds"])): i for i in items}


def hole_signature(h):
    def dims(key, *fields):
        return sorted(tuple(round(x.get(f) or 0, 2) for f in fields) for x in h.get(key, []))
    return (round(h["totalDepth"], 2), dims("bores", "diameter", "depth"),
            dims("counterbores", "diameter", "depth"), dims("countersinks", "diameter", "angle"))


TURNED_KEYS = ("turnDiameters", "turnTapers", "turnContours", "turnFaces")


def bore_faces(b):
    return tuple(sorted(b["boreDiameters"] + b["boreTapers"] + b["boreFaces"] + b["boreContours"]))


def bore_signature(b):
    ms = b["maximumState"]
    return (round(ms["maxDiameter"], 2), round(ms["length"], 2), bool(ms["contourLength"]),
            len(b["boreTapers"]))


def compare_lathe(rf, of, stats, notes):
    for key in TURNED_KEYS:
        r, o = set(rf.get(key, [])), set(of.get(key, []))
        stats[f"{key}.ref"] += len(r)
        stats[f"{key}.ours"] += len(o)
        stats[f"{key}.match"] += len(r & o)
        if r != o:
            notes.append(f"{key} missed {sorted(r - o)} extra {sorted(o - r)}")
    r = {bore_faces(b): b for b in rf.get("bores", [])}
    o = {bore_faces(b): b for b in of.get("bores", [])}
    both = r.keys() & o.keys()
    stats["bores.ref"] += len(r)
    stats["bores.ours"] += len(o)
    stats["bores.match"] += len(both)
    stats["bores.values_ok"] += sum(bore_signature(r[k]) == bore_signature(o[k]) for k in both)
    for k in both:
        if bore_signature(r[k]) != bore_signature(o[k]):
            notes.append(f"bores {list(k)} values {bore_signature(r[k])} vs {bore_signature(o[k])}")
    for k in r.keys() ^ o.keys():
        notes.append(f"bores {'missed' if k in r else 'extra'} {list(k)}")
    if "maximumTurnedState" in rf:
        rm, om = rf["maximumTurnedState"], of.get("maximumTurnedState", {})
        ok = all(close(rm[k], om.get(k)) for k in ("maxDiameter", "length"))
        stats["maximumTurnedState.ok"] += ok
        stats["maximumTurnedState.ref"] += 1
        if not ok:
            notes.append(f"maximumTurnedState {rm['maxDiameter']:.3f}/{rm['length']:.3f} vs "
                         f"{om.get('maxDiameter', 0):.3f}/{om.get('length', 0):.3f}")


MILLING = ("prismaticMilling", "shoulders", "freeFlat", "sideMilling", "endMilling")


def milling_faces(f):
    """{category: set of face ids} for the milling features of a body."""
    out = {"prismaticMilling": {i for p in f.get("prismaticMilling", []) for i in p["faceIds"]},
           "shoulders": {x["faceId"] for s in f.get("shoulders", [])
                         for x in s["primary"]["faces"] + s["secondary"]["faces"]}}
    for key in ("freeFlat", "sideMilling", "endMilling"):
        out[key] = {x["faceId"] for x in f.get(key, [])}
    return out


def milling_areas(f):
    """The per-body totals 8xp_ndcs_quaoar_app derives from milling features."""
    def area(items):
        return sum(x.get("area") or 0 for x in items)
    sh = f.get("shoulders", [])
    return {
        "prismaticMilling": sum(area(c.get("walls", [])) + area(c.get("bottomFaces", []))
                                for p in f.get("prismaticMilling", []) for c in p["configurations"]),
        "shoulders": sum(area(s["primary"]["faces"]) + area(s["secondary"]["faces"]) for s in sh),
        "freeFlat": area(f.get("freeFlat", [])),
        "sideMilling": area(f.get("sideMilling", [])),
        "endMilling": area(f.get("endMilling", [])),
    }


def compare_milling(rf, of, stats, notes):
    rfaces, ofaces = milling_faces(rf), milling_faces(of)
    rarea, oarea = milling_areas(rf), milling_areas(of)
    for key in MILLING:
        r, o = rfaces[key], ofaces[key]
        stats[f"{key}.faces.ref"] += len(r)
        stats[f"{key}.faces.ours"] += len(o)
        stats[f"{key}.faces.match"] += len(r & o)
        stats[f"{key}.count_ok"] += len(rf.get(key, [])) == len(of.get(key, []))
        ok = abs(rarea[key] - oarea[key]) <= 0.01 * max(1.0, rarea[key])
        stats[f"{key}.area_ok"] += ok
        if not ok:
            notes.append(f"{key} area {rarea[key]:.1f} vs {oarea[key]:.1f}, "
                         f"missed {sorted(r - o)[:10]} extra {sorted(o - r)[:10]}")
    r = {tuple(sorted(p["faceIds"])) for p in rf.get("prismaticMilling", [])}
    o = {tuple(sorted(p["faceIds"])) for p in of.get("prismaticMilling", [])}
    stats["pockets.ref"] += len(r)
    stats["pockets.ours"] += len(o)
    stats["pockets.match"] += len(r & o)


def compare_body(ref, ours, stats, notes):
    stats["bodies"] += 1
    stats["type_ok"] += ref["type"] == ours["type"]
    if ref["type"] != ours["type"]:
        notes.append(f"type {ref['type']} vs {ours['type']}")
    for k in SUMMARY_KEYS:
        ok = close(ref["summary"].get(k), ours["summary"].get(k))
        stats[f"summary.{k}"] += ok
        if not ok:
            notes.append(f"summary.{k} {ref['summary'].get(k)} vs {ours['summary'].get(k)}")

    rf, of = ref.get("features", {}), ours["features"]
    compare_lathe(rf, of, stats, notes)
    compare_milling(rf, of, stats, notes)
    for key, sig in (("holes", hole_signature),
                     ("filletChains", lambda c: round(c["radius"] or 0, 2)),
                     ("chamferChains", lambda c: (round(c["maxWidth"] or 0, 2), round(c["totalLength"] or 0, 1)))):
        r, o = by_faces(rf.get(key, [])), by_faces(of.get(key, []))
        both = r.keys() & o.keys()
        stats[f"{key}.ref"] += len(r)
        stats[f"{key}.ours"] += len(o)
        stats[f"{key}.match"] += len(both)
        stats[f"{key}.values_ok"] += sum(sig(r[k]) == sig(o[k]) for k in both)
        for k in both:
            if sig(r[k]) != sig(o[k]):
                notes.append(f"{key} {list(k)} values {sig(r[k])} vs {sig(o[k])}")
        for k in r.keys() - o.keys():
            notes.append(f"{key} missed {list(k)}")
        for k in o.keys() - r.keys():
            notes.append(f"{key} extra {list(k)}")


def main(ref_dir, step_dir):
    stats, per_part = Counter(), {}
    for name in sorted(os.listdir(ref_dir)):
        ref_json = os.path.join(ref_dir, name, f"{name}.json")
        if not os.path.isfile(ref_json):
            continue
        ref = json.load(open(ref_json))
        ours = inspect_file(os.path.join(step_dir, f"{name}.stp"))
        notes = []
        for rp, op in zip(ref["parts"], ours["parts"]):
            for rb, ob in zip(rp["bodies"], op["bodies"]):
                compare_body(rb, ob, stats, notes)
        stats["parts"] += 1
        per_part[name] = notes

    print(f"parts {stats['parts']}, bodies {stats['bodies']}, "
          f"type match {stats['type_ok']}/{stats['bodies']}")
    for k in SUMMARY_KEYS:
        print(f"  summary.{k}: {stats['summary.' + k]}/{stats['bodies']}")
    for key in ("holes", "filletChains", "chamferChains"):
        print(f"  {key}: ref {stats[key + '.ref']}, ours {stats[key + '.ours']}, "
              f"same faces {stats[key + '.match']}, same values {stats[key + '.values_ok']}")
    for key in TURNED_KEYS:
        print(f"  {key}: ref {stats[key + '.ref']}, ours {stats[key + '.ours']}, "
              f"same {stats[key + '.match']}")
    print(f"  bores: ref {stats['bores.ref']}, ours {stats['bores.ours']}, "
          f"same faces {stats['bores.match']}, same values {stats['bores.values_ok']}")
    print(f"  maximumTurnedState: {stats['maximumTurnedState.ok']}/{stats['maximumTurnedState.ref']}")
    print(f"  pockets (exact face sets): ref {stats['pockets.ref']}, ours {stats['pockets.ours']}, "
          f"same {stats['pockets.match']}")
    for key in MILLING:
        print(f"  {key}: faces ref {stats[key + '.faces.ref']}, ours {stats[key + '.faces.ours']}, "
              f"same {stats[key + '.faces.match']}; bodies with same count "
              f"{stats[key + '.count_ok']}/{stats['bodies']}, same area {stats[key + '.area_ok']}/{stats['bodies']}")
    print()
    for name, notes in per_part.items():
        if notes:
            print(f"{name}: {len(notes)} differences")
            for n in notes[:8]:
                print(f"    {n}")


if __name__ == "__main__":
    main(*sys.argv[1:3])
