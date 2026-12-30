"""CAD worker pool (with stand-in tasks) and host slots."""
import dataclasses
import os
import signal
import sys
import threading
import time

import pytest

from service.settings import Settings
from service.workers import HostSlots, LimitError, Pool, ProcessingError

BASE = Settings(db_url="x", region="x", quotation_bucket="x", quaoar_bucket="x",
                workers=2, job_timeout=10, idle_seconds=600)


def ok_task(src, out_dir, name):
    with open(os.path.join(out_dir, f"{name}.json"), "w") as fh:
        fh.write(str(os.getpid()))


def bad_task(src, out_dir, name):
    raise ValueError(f"cannot read {src}")


def crash_task(src, out_dir, name):
    os._exit(3)


def killed_task(src, out_dir, name):
    os.kill(os.getpid(), signal.SIGKILL)  # as the kernel does when memory runs out


def big_task(src, out_dir, name):
    block = bytearray(100 * 1024 * 1024)
    time.sleep(30)
    return block


def slow_task(src, out_dir, name):
    time.sleep(30)


def _pid(tmp_path, name):
    return (tmp_path / f"{name}.json").read_text()


def test_starts_on_demand_and_reuses_the_worker(tmp_path):
    pool = Pool(BASE, ok_task)
    try:
        assert pool.idle == []
        pool.run("in/input.stp", str(tmp_path), "a")
        pool.run("in/input.stp", str(tmp_path), "b")
        assert _pid(tmp_path, "a") == _pid(tmp_path, "b") and len(pool.idle) == 1
    finally:
        pool.close()


def test_recycles_after_n_files(tmp_path):
    pool = Pool(dataclasses.replace(BASE, recycle_after=2), ok_task)
    try:
        for name in "abc":
            pool.run("x", str(tmp_path), name)
        assert _pid(tmp_path, "a") == _pid(tmp_path, "b") != _pid(tmp_path, "c")
    finally:
        pool.close()


def _fails(tmp_path, task, error, message, **settings):
    """The file fails with the error, and its worker is gone."""
    pool = Pool(dataclasses.replace(BASE, **settings), task)
    try:
        with pytest.raises(error, match=message):
            pool.run("x", str(tmp_path), "a")
        assert pool.idle == []
    finally:
        pool.close()


def test_errors_crashes_and_timeouts_fail_the_file_only(tmp_path):
    pool = Pool(dataclasses.replace(BASE, job_timeout=1.5), bad_task)
    try:
        with pytest.raises(ProcessingError, match="ValueError: cannot read the input file"):
            pool.run("/tmp/job/input.stp", str(tmp_path), "a")
        assert len(pool.idle) == 1  # an error in the file keeps the worker
    finally:
        pool.close()
    _fails(tmp_path, crash_task, ProcessingError, "crashed")
    _fails(tmp_path, slow_task, LimitError, "timed out after 1.5 s", job_timeout=1.5)


@pytest.mark.skipif(sys.platform == "win32", reason="memory is measured and limited on Linux")
def test_memory_limits_fail_the_file_only(tmp_path):
    _fails(tmp_path, big_task, LimitError, "used more than 80 MB", worker_memory_mb=80)
    _fails(tmp_path, killed_task, LimitError, "ran out of memory")


def test_idle_workers_beyond_the_minimum_exit(tmp_path):
    pool = Pool(dataclasses.replace(BASE, idle_seconds=0.4, min_workers=1), ok_task)
    try:
        threads = [threading.Thread(target=pool.run, args=("x", str(tmp_path), n)) for n in "ab"]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        assert len(pool.idle) == 2
        time.sleep(1.5)
        assert len(pool.idle) == 1
    finally:
        pool.close()


@pytest.mark.skipif(sys.platform == "win32", reason="host slots use flock (Linux)")
def test_host_slots_limit_files_at_once(tmp_path):
    running, peak, large_alone, lock = [0], [0], [], threading.Lock()

    def job(large):
        with HostSlots(2, str(tmp_path)).hold(large):  # one instance per container
            with lock:
                running[0] += 1
                peak[0] = max(peak[0], running[0])
                alone = running[0] == 1
            time.sleep(0.2)
            with lock:
                running[0] -= 1
            if large:
                large_alone.append(alone)

    threads = [threading.Thread(target=job, args=(i == 3,)) for i in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert peak[0] == 2 and large_alone == [True]
