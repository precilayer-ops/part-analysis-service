"""Failure tests (docs/PLAN.md section 3) on the new service started by
compose.yml: a file is sent as the frontend sends it, and while it is being
processed the container is restarted or killed, or S3 or MongoDB stops
answering for a while. Each case must end with the file processed exactly
once (one job, one set of records) and the frontend getting the result.

  python tools/sidebyside/failures.py <step file>
"""
import subprocess
import sys
import threading
import time

from pymongo import MongoClient

from run import APPS, MONGO, make_buckets, send

NEW, S3, DB = "featrec-sbs-new-1", "featrec-sbs-s3new-1", "featrec-sbs-mongo-1"
CASES = {
    "container restarted": lambda: _docker("restart", "-t", "5", NEW),
    "container killed": lambda: (_docker("kill", NEW), time.sleep(3), _docker("start", NEW)),
    "S3 not answering for 15 s": lambda: (_docker("pause", S3), time.sleep(15), _docker("unpause", S3)),
    "MongoDB not answering for 15 s": lambda: (_docker("pause", DB), time.sleep(15), _docker("unpause", DB)),
}


def main():
    path = sys.argv[1]
    client = MongoClient(MONGO)
    db = client[APPS["new"]["db"]]
    ok = True
    for name, disrupt in CASES.items():
        client.drop_database(APPS["new"]["db"])
        make_buckets("new")
        out = {}
        sender = threading.Thread(target=lambda: out.update(send("new", path)))
        sender.start()
        _wait_running(db)
        disrupt()
        sender.join()
        jobs = list(db.file_processing_jobs.find({}, {"status": 1, "attempts": 1}))
        staging = db.staging_part_datas.count_documents({})
        result = (out.get("final") or {}).get("result") or {}
        passed = (out.get("status") == "completed" and result.get("status") is True
                  and len(jobs) == 1 and staging == 1)
        ok &= passed
        print(f"{'PASS' if passed else 'FAIL'} {name}: {out.get('seconds', '?')} s to the result,"
              f" status {out.get('status')}, jobs {[(j['status'], j['attempts']) for j in jobs]},"
              f" staging documents {staging}")
    return 0 if ok else 1


def _wait_running(db, timeout=60):
    end = time.time() + timeout
    while time.time() < end:
        if db.file_processing_jobs.count_documents({"status": "running"}):
            time.sleep(1)  # well into the processing
            return
        time.sleep(0.2)
    raise SystemExit("the job never started")


def _docker(*args):
    subprocess.run(["docker", *args], capture_output=True)


if __name__ == "__main__":
    sys.exit(main())
