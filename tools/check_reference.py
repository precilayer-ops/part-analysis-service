"""Checks that a change leaves the records of the reference parts as they were.

Runs every part named in <ref dir>/list.txt (STEP or IGES files in <part dir>)
through the pipeline and builds the MongoDB records the app stores for it,
then compares them with <ref dir>/baseline.json. Prints what changed, most
serious first (the app's auto-price decision, then the price inputs, then
any other stored field), and exits 1 if anything did. With --accept, writes
the new records as the baseline instead.

Run it in the service image (Linux, with the DFM ray caster), through
tools/check_reference.sh. The parts and the baseline stay outside the
repository: they are customer files.
"""
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from service import records  # noqa: E402

# Fields of a record that change on every run.
VOLATILE = {"_id", "createdAt", "updatedAt", "__v", "stagingPartsDataId", "file", "processingTime"}
# Staging fields the make backend prices from (commanController.js).
PRICE_INPUTS = ("type", "no_of_features", "bounding_box_volume_mm3", "totalVolume_mm3", "faceAreas",
                "maxDiameter", "max_length", "bboxDx", "bboxDy", "bboxDz")
REL_TOL = 1e-6


def record(path, name):
    """What the app stores for the file: its records without the fields that
    change per run, or the error it answers with."""
    from featrec.pipeline import inspect_file
    try:
        doc = inspect_file(path)
    except Exception as exc:
        return {"error": f"{type(exc).__name__}: {str(exc).replace(path, 'the input file')}"}
    built = records.build(json.loads(json.dumps(doc)), name)  # as read back from the JSON file
    clean = lambda d: {k: v for k, v in d.items() if k not in VOLATILE}  # noqa: E731
    return {"parts": len(doc["parts"]), "staging": clean(built.pop("staging")),
            **{table: [clean(row) for row in rows] for table, rows in built.items()}}


def decision(rec):
    """The parts of the app's auto-price decision that come from our records
    (any of them false sends the quote for review)."""
    if "error" in rec:
        return {"processed": False}
    s = rec["staging"]
    return {"processed": True, "unrecognized_absent": not s.get("unrecognized"),
            "one_part": bool(s.get("dfm_isAssembly_bypass")),
            "holes_from_2mm": all(h["bores_diameter"] >= 2 for h in rec["holes"])}


def same(a, b):
    if isinstance(a, float) or isinstance(b, float):
        return (isinstance(a, (int, float)) and isinstance(b, (int, float))
                and math.isclose(a, b, rel_tol=REL_TOL, abs_tol=1e-9))
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
    return a == b


def changes(old, new):
    """[(level, text)] for one part: 0 decision, 1 price input, 2 other field."""
    out = []
    da, db = decision(old), decision(new)
    for k in sorted(set(da) | set(db)):
        if da.get(k) != db.get(k):
            out.append((0, f"{k}: {da.get(k)} -> {db.get(k)}"))
    if "error" in old or "error" in new:
        if old.get("error") != new.get("error"):
            out.append((2, f"error: {old.get('error')} -> {new.get('error')}"))
        return out
    for k in sorted(set(old) | set(new)):
        if k == "staging":
            for f in sorted(set(old[k]) | set(new[k])):
                a, b = old[k].get(f), new[k].get(f)
                if not same(a, b):
                    out.append((1 if f in PRICE_INPUTS else 2, f"{f}: {a} -> {b}"))
        elif not same(old.get(k), new.get(k)):
            a, b = old.get(k), new.get(k)
            if isinstance(a, list) and isinstance(b, list):
                detail = f"{len(a)} -> {len(b)} rows" if len(a) != len(b) else "rows changed"
            else:
                detail = f"{a} -> {b}"
            out.append((2, f"{k}: {detail}"))
    return out


def _run(args):
    part_dir, name = args
    started = time.time()
    return name, record(os.path.join(part_dir, name), name), time.time() - started


def main(argv):
    accept = "--accept" in argv
    part_dir, ref_dir = [a for a in argv if a != "--accept"]
    with open(os.path.join(ref_dir, "list.txt"), encoding="utf-8") as fh:
        names = [line.strip() for line in fh if line.strip()]
    baseline_path = os.path.join(ref_dir, "baseline.json")
    baseline = {}
    if os.path.exists(baseline_path):
        with open(baseline_path, encoding="utf-8") as fh:
            baseline = json.load(fh)
    started, current = time.time(), {}
    with ProcessPoolExecutor(os.cpu_count()) as pool:
        for done, (name, rec, seconds) in enumerate(pool.map(_run, [(part_dir, n) for n in names]), 1):
            current[name] = rec
            if seconds > 60:
                print(f"  slow: {name} took {seconds:.0f} s", flush=True)
            if done % 50 == 0:
                print(f"  {done}/{len(names)} parts", flush=True)
    print(f"{len(names)} parts in {time.time() - started:.0f} s")
    if accept:
        with open(baseline_path, "w", encoding="utf-8") as fh:
            json.dump(current, fh, indent=1, sort_keys=True)
        print(f"baseline written: {baseline_path}")
        return 0
    missing = [n for n in names if n not in baseline]
    found = {n: changes(baseline[n], current[n]) for n in names if n in baseline}
    found = {n: c for n, c in found.items() if c}
    for level, title in ((0, "Auto-price decision changed"), (1, "Price inputs changed"), (2, "Other stored fields changed")):
        hit = {n: [t for lv, t in c if lv == level] for n, c in found.items()}
        hit = {n: t for n, t in hit.items() if t}
        if hit:
            print(f"\n{title}: {len(hit)} parts")
            for n, texts in sorted(hit.items()):
                print(f"  {n}: " + "; ".join(texts[:6]) + (f"; ... {len(texts) - 6} more" if len(texts) > 6 else ""))
    if missing:
        print(f"\nNot in the baseline (run with --accept to add): {', '.join(missing)}")
    print(f"\n{len(names) - len(found) - len(missing)} of {len(names)} parts unchanged.")
    return 1 if found or missing else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
