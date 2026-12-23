"""Side by side (docs/PLAN.md section 3): sends STEP files to the old app
(with the SDK image) and to this service, both started by compose.yml here,
the way the frontend does (upload, then poll check-status), and compares
what each answers, stores in MongoDB and uploads to S3.

  python tools/sidebyside/run.py <step files> [--parallel N] [--out DIR]

--parallel sends N files at once to each app (a load test). Writes
<out>/<file>.json (both answers, timings, differences) and prints a summary.
"""
import argparse
import json
import mimetypes
import os
import re
import sys
import time
import urllib.error
import urllib.request
import uuid
from concurrent.futures import ThreadPoolExecutor

import boto3
from pymongo import MongoClient

APPS = {
    "old": {"api": "http://127.0.0.1:4101/api/v1", "s3": "http://127.0.0.1:5101", "db": "sbs_old"},
    "new": {"api": "http://127.0.0.1:4102/api/v1", "s3": "http://127.0.0.1:5102", "db": "sbs_new"},
    "new2": {"api": "http://127.0.0.1:4103/api/v1", "s3": "http://127.0.0.1:5102", "db": "sbs_new2"},  # (load.py)
}
MONGO = "mongodb://127.0.0.1:27019"
BUCKETS = ("quotation", "quaoar")
POLL = 1.0  # seconds between status checks
GIVE_UP = 900  # seconds for one file
COLLECTIONS = ("staging_part_datas", "feature_holes_tables", "semantic_codes_warnings",
               "nvgrooves_tables", "feature_shafts_tables", "feature_axisbores_tables")
# Values that differ by nature between two runs: ids, times, tags.
VOLATILE = {"_id", "id", "createdAt", "updatedAt", "stagingPartsDataId", "etag", "timestamp",
            "processedOn", "finishedOn", "delay", "attemptsStarted", "attemptsMade", "stalledCounter",
            "jobsInQueue", "processingTime", "jobId", "queueQualifiedName", "repeatJobKey",
            "debounceId", "deduplicationId", "processedBy", "stacktrace", "returnvalue", "token",
            "file"}  # (each app's own path to its copy of the input)
STAMP = re.compile(r"\d{2}-\d{2}-\d{4}(_\d{2}_\d{2}_\d{2})?|\d{13}")
HOST = re.compile(r"https?://(?:(?P<b>quotation|quaoar)\.s3(?:old|new):5000|s3(?:old|new):5000/(?P<p>quotation|quaoar)"
                  r"|(?P<a>quotation|quaoar)\.s3\.[a-z0-9-]+\.amazonaws\.com)/")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--parallel", type=int, default=1)
    ap.add_argument("--out", default="sidebyside-out")
    ap.add_argument("--only", choices=["old", "new"], help="send to one app only (timing)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    apps = [args.only] if args.only else ["old", "new"]
    for app in apps:
        make_buckets(app)
    runs = {}
    for app in apps:  # one app at a time, so each has the machine to itself
        started = time.time()
        with ThreadPoolExecutor(args.parallel) as pool:
            runs[app] = dict(zip(args.files, pool.map(lambda f: send(app, f), args.files)))
        print(f"{app}: {len(args.files)} files in {time.time() - started:.1f} s"
              f" ({args.parallel} at once)")
    report = {"files": len(args.files), "differences": {}, "timing": {}}
    for f in args.files:
        name = os.path.basename(f)
        entry = {app: runs[app][f] for app in apps}
        if len(apps) == 2:
            entry["differences"] = _diff(_normal(runs["old"][f]["final"]), _normal(runs["new"][f]["final"]))
            entry["stored"] = {app: _stored(app, runs[app][f]) for app in apps}
            entry["storedDifferences"] = _diff(_normal(entry["stored"]["old"]), _normal(entry["stored"]["new"]))
            for path, _, _ in entry["differences"] + entry["storedDifferences"]:
                key = re.sub(r"\[\d+\]", "[]", path)
                report["differences"][key] = report["differences"].get(key, 0) + 1
        for app in apps:
            report["timing"].setdefault(app, []).append(runs[app][f]["seconds"])
        with open(os.path.join(args.out, name + ".json"), "w") as fh:
            json.dump(entry, fh, indent=1, default=str)
    for app, times in report["timing"].items():
        times = sorted(times)
        ok = sum(runs[app][f]["status"] == "completed" for f in args.files)
        print(f"{app}: {ok}/{len(times)} completed; upload to result median {times[len(times) // 2]:.1f} s,"
              f" max {times[-1]:.1f} s")
    if report["differences"]:
        print("differences (path: files):")
        for k, v in sorted(report["differences"].items(), key=lambda kv: -kv[1]):
            print(f"  {k}: {v}")
    with open(os.path.join(args.out, "summary.json"), "w") as fh:
        json.dump(report, fh, indent=1)


def make_buckets(app):
    s3 = _s3(app)
    for b in BUCKETS:
        if b not in [x["Name"] for x in s3.list_buckets()["Buckets"]]:
            s3.create_bucket(Bucket=b, CreateBucketConfiguration={"LocationConstraint": "ap-south-1"})


def _s3(app):
    return boto3.client("s3", endpoint_url=APPS[app]["s3"], region_name="ap-south-1",
                        aws_access_key_id="test", aws_secret_access_key="test")


def send(app, path):
    """Upload, then poll as the frontend does; the answers and the time."""
    api = APPS[app]["api"]
    started = time.time()
    accepted = _post_file(f"{api}/process", path)
    job = accepted.get("jobId", {}).get("id") if isinstance(accepted.get("jobId"), dict) else None
    final, polls = None, 0
    while job is not None and time.time() - started < GIVE_UP:
        polls += 1
        try:
            final = _get(f"{api}/check-status/{job}")
        except OSError:  # (the service is restarting: keep polling)
            time.sleep(POLL)
            continue
        if final.get("status") in ("completed", "failed"):
            break
        time.sleep(POLL)
    return {"accepted": accepted, "final": final, "polls": polls, "seconds": round(time.time() - started, 2),
            "status": (final or {}).get("status")}


def _post_file(url, path):
    boundary = uuid.uuid4().hex
    with open(path, "rb") as fh:
        data = fh.read()
    name = os.path.basename(path)
    ctype = mimetypes.guess_type(name)[0] or "application/octet-stream"
    body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"{name}\"\r\n"
            f"Content-Type: {ctype}\r\n\r\n").encode() + data + f"\r\n--{boundary}--\r\n".encode()
    req = urllib.request.Request(url, data=body, method="POST",
                                 headers={"Content-Type": f"multipart/form-data; boundary={boundary}"})
    return _send(req)


def _get(url):
    return _send(urllib.request.Request(url))


def _send(req):
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return {"httpStatus": e.code, "body": e.read().decode(errors="replace")}


def _stored(app, run):
    """What the job left behind: its documents and its S3 objects."""
    result = ((run["final"] or {}).get("result") or {})
    staging = (result.get("stagingPartResponse") or {}).get("_id")
    db = MongoClient(MONGO)[APPS[app]["db"]]
    docs = {}
    if staging:
        from bson import ObjectId
        sid = ObjectId(staging)
        docs["staging_part_datas"] = list(db.staging_part_datas.find({"_id": sid}))
        for c in COLLECTIONS[1:]:
            docs[c] = list(db[c].find({"stagingPartsDataId": sid}).sort("_id"))
    keys = [f["key"] for f in (result.get("filesS3Data") or [])] if isinstance(result.get("filesS3Data"), list) \
        else [result["filesS3Data"]["key"]] if result.get("filesS3Data") else []
    keys += [u.split(".amazonaws.com/")[-1] for u in _urls(result.get("quaoarResponseFiles"))]
    s3 = _s3(app)
    objects = {}
    for b in BUCKETS:
        for k in keys:
            try:
                head = s3.head_object(Bucket=b, Key=urllib.request.url2pathname(k).replace("\\", "/"))
                objects[f"{b}/{k}"] = {"size": head["ContentLength"], "type": head.get("ContentType")}
            except Exception:  # (not in this bucket)
                pass
    return {"documents": docs, "objects": objects}


def _urls(value):
    if isinstance(value, str):
        yield value
    elif isinstance(value, list):
        for v in value:
            yield from _urls(v)
    elif isinstance(value, dict):
        for v in value.values():
            yield from _urls(v)


def _normal(value):
    """The answer with what differs by nature replaced: ids, times, tags,
    date stamps in keys, and the S3 endpoint in URLs."""
    if isinstance(value, dict):
        return {_normal(k): ("<volatile>" if k in VOLATILE else _normal(v)) for k, v in value.items()}
    if isinstance(value, list):
        return [_normal(v) for v in value]
    if isinstance(value, str):
        value = HOST.sub(lambda m: f"s3://{m.group('b') or m.group('p') or m.group('a')}/", value)
        return STAMP.sub("<stamp>", value)
    return value


def _diff(a, b, path=""):
    """[(path, old, new)] where the two differ, numbers within 1e-6 equal."""
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        if list(a) != list(b) and set(a) == set(b):
            out.append((path + ".<order>", list(a), list(b)))
        for k in a.keys() | b.keys():
            if k not in a or k not in b:
                out.append((f"{path}.{k}", a.get(k, "<missing>"), b.get(k, "<missing>")))
            else:
                out += _diff(a[k], b[k], f"{path}.{k}")
        return out
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return [(path + ".<length>", len(a), len(b))]
        return [d for i, (x, y) in enumerate(zip(a, b)) for d in _diff(x, y, f"{path}[{i}]")]
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool) \
            and not isinstance(b, bool):
        return [] if abs(a - b) <= 1e-6 * max(1, abs(a)) else [(path, a, b)]
    return [] if a == b else [(path, a, b)]


if __name__ == "__main__":
    sys.exit(main())
