"""Load test (docs/PLAN.md section 3): files sent at once to two deployments
on one host that share the host slots (compose.yml with --profile load), as
the frontend does. Checks that every job completes exactly once, that no more
files are processed together than HOST_SLOTS, and the containers' memory.

  python tools/sidebyside/load.py <slots> <step files>

Each file goes to the deployment that comes next in turn (new, new2, new, ...).
"""
import re
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

from pymongo import MongoClient

from run import APPS, MONGO, make_buckets, send

DEPLOYMENTS = ("new", "new2")
CONTAINERS = {"new": "featrec-sbs-new-1", "new2": "featrec-sbs-new2-1"}


def main():
    slots, files = int(sys.argv[1]), sys.argv[2:]
    client = MongoClient(MONGO)
    for app in DEPLOYMENTS:
        client.drop_database(APPS[app]["db"])
        make_buckets(app)
    slot_files = " ".join(f"/slots/slot-{i}" for i in range(slots))  # (the service makes them when first used)
    inodes = set(_docker("exec", CONTAINERS["new"], "sh", "-c", f"touch {slot_files} && stat -c %i {slot_files}").split())
    held, memory, done = [], {c: 0.0 for c in CONTAINERS.values()}, threading.Event()

    def watch_slots():
        while not done.is_set():
            locks = _docker("exec", CONTAINERS["new"], "cat", "/proc/locks")
            held.append(sum(1 for line in locks.splitlines()
                            if "FLOCK" in line and "->" not in line  # (not a waiter)
                            and line.split()[5].split(":")[-1] in inodes))
            time.sleep(0.3)

    def watch_memory():
        while not done.is_set():
            for line in _docker("stats", "--no-stream", "--format", "{{.Name}} {{.MemUsage}}",
                                *CONTAINERS.values()).splitlines():
                name, used = line.split()[0], line.split()[1]
                memory[name] = max(memory[name], _mib(used))

    watchers = [threading.Thread(target=watch_slots), threading.Thread(target=watch_memory)]
    for w in watchers:
        w.start()
    started = time.time()
    try:
        with ThreadPoolExecutor(len(files)) as pool:
            runs = list(pool.map(lambda i: (DEPLOYMENTS[i % 2], send(DEPLOYMENTS[i % 2], files[i])),
                                 range(len(files))))
    finally:
        done.set()
        for w in watchers:
            w.join()
    seconds = sorted(r["seconds"] for _, r in runs)
    print(f"{len(files)} files at once to {len(DEPLOYMENTS)} deployments: all done in {time.time() - started:.0f} s;"
          f" upload to result median {seconds[len(seconds) // 2]:.0f} s, max {seconds[-1]:.0f} s")
    completed = sum(r["status"] == "completed" and (r["final"]["result"] or {}).get("status") is True
                    for _, r in runs)
    stored, jobs = 0, []
    for app in DEPLOYMENTS:
        db = client[APPS[app]["db"]]
        stored += db.staging_part_datas.count_documents({})
        jobs += list(db.file_processing_jobs.find({}, {"status": 1, "attempts": 1}))
    print(f"completed with a result: {completed}/{len(files)}; staging documents: {stored};"
          f" jobs: {len(jobs)}, attempts {sorted({j['attempts'] for j in jobs})}")
    print(f"slots held at once: max {max(held)} of {slots} ({len(held)} samples)")
    print("peak memory: " + ", ".join(f"{name} {mib:.0f} MiB" for name, mib in memory.items()))
    ok = completed == stored == len(jobs) == len(files) and max(held) <= slots
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


def _docker(*args):
    return subprocess.run(["docker", *args], capture_output=True, text=True).stdout


def _mib(text):
    value, unit = re.match(r"([\d.]+)([KMG]i?B)", text).groups()
    return float(value) * {"KiB": 1 / 1024, "MiB": 1, "GiB": 1024, "KB": 1 / 1024, "MB": 1, "GB": 1024}[unit]


if __name__ == "__main__":
    sys.exit(main())
