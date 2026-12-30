"""CAD worker processes and the host-wide slot limit.

A worker process loads the CAD engine once (~3 s) and then processes files
one at a time. Workers start when a file needs one; beyond min_workers an idle
worker exits after idle_seconds. A worker is replaced after recycle_after
files, and killed (the file fails) on a crash or at a limit: job_timeout, or
worker_memory_mb.

Host slots limit how many files the deployments of one host process at once:
each file holds one slot (a file lock in a folder all containers mount); a
large file takes every slot, so it runs alone."""
import contextlib
import json
import multiprocessing
import os
import re
import threading
import time

POLL = 0.25  # seconds between checks on a running worker
SLOT_WAIT = 0.2
KILLED = -9  # exit code of a process stopped by SIGKILL


class ProcessingError(Exception):
    """The file could not be processed; the message is safe to show."""


class LimitError(Exception):
    """The file needs more time or memory than it may use; the message is
    safe to show."""


def process_file(src, out_dir, name):
    """Writes the SDK's files for src into out_dir: <name>.json, .png, .glb."""
    from featrec.pipeline import inspect_file
    stem = os.path.join(out_dir, name)
    doc = inspect_file(src, stem, image=True, gltf=True, gltf_colors=True)
    with open(f"{stem}.json", "w") as fh:
        json.dump(doc, fh, indent=2)


def _loop(conn, task):
    if task is process_file:
        from featrec import pipeline  # noqa: F401  (loads the CAD engine before the first file)
    conn.send("ready")
    while True:
        args = conn.recv()
        try:
            task(*args)
            conn.send(("ok", None))
        except Exception as exc:
            message = re.sub(r"\S*input\.\w+", "the input file", str(exc))
            conn.send(("error", f"{type(exc).__name__}: {message}"))


def _rss_mb(pid):
    """Resident memory of a process in MB (Linux); None elsewhere."""
    try:
        with open(f"/proc/{pid}/status") as fh:
            for line in fh:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024
    except OSError:
        return None
    return None


class _Worker:
    def __init__(self, ctx, task):
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_loop, args=(child, task), daemon=True)
        self.proc.start()
        child.close()
        if self.conn.recv() != "ready":
            raise RuntimeError("CAD worker failed to start")
        self.files = 0
        self.last_used = time.monotonic()

    def kill(self):
        self.proc.kill()
        self.proc.join()
        self.conn.close()


class Pool:
    def __init__(self, settings, task=process_file):
        self.s = settings
        self.task = task
        self.ctx = multiprocessing.get_context("spawn")
        self.busy = threading.Semaphore(settings.workers)
        self.lock = threading.Lock()
        self.idle = [_Worker(self.ctx, task) for _ in range(settings.min_workers)]
        self._stop = threading.Event()
        threading.Thread(target=self._reap, daemon=True).start()

    def _reap(self):
        while not self._stop.wait(min(30.0, self.s.idle_seconds / 2)):
            now = time.monotonic()
            with self.lock:
                old = [w for w in self.idle if now - w.last_used > self.s.idle_seconds]
                for w in old[:max(0, len(self.idle) - self.s.min_workers)]:
                    self.idle.remove(w)
                    w.kill()

    def run(self, src, out_dir, name):
        """Processes one file; returns the worker's peak memory in MB (None
        where it cannot be measured). Raises ProcessingError or LimitError."""
        with self.busy:
            with self.lock:
                worker = self.idle.pop() if self.idle else None
            if worker is None:
                worker = _Worker(self.ctx, self.task)
            healthy = False
            peak = None
            try:
                worker.conn.send((src, out_dir, name))
                deadline = time.monotonic() + self.s.job_timeout
                while not worker.conn.poll(POLL):
                    rss = _rss_mb(worker.proc.pid)
                    if rss is not None:
                        peak = max(peak or 0, rss)
                        if rss > self.s.worker_memory_mb:
                            raise LimitError(f"used more than {self.s.worker_memory_mb} MB of memory")
                    if time.monotonic() > deadline:
                        raise LimitError(f"timed out after {self.s.job_timeout:g} s")
                try:
                    status, message = worker.conn.recv()
                except EOFError:
                    worker.proc.join()
                    if worker.proc.exitcode == KILLED:  # by the kernel, at the container's limit
                        raise LimitError("ran out of memory") from None
                    raise ProcessingError("the CAD worker crashed") from None
                healthy = True
                if status != "ok":
                    raise ProcessingError(message)
                return peak
            finally:
                worker.files += 1
                if healthy and worker.files < self.s.recycle_after:
                    worker.last_used = time.monotonic()
                    with self.lock:
                        self.idle.append(worker)
                else:
                    worker.kill()

    def close(self):
        self._stop.set()
        with self.lock:
            for w in self.idle:
                w.kill()
            self.idle.clear()


class HostSlots:
    def __init__(self, count, directory):
        self.count = count
        self.directory = directory
        if count:
            os.makedirs(directory, exist_ok=True)

    @contextlib.contextmanager
    def hold(self, large):
        """Holds one slot, or every slot when large; waits until free."""
        if not self.count:
            yield
            return
        import fcntl
        files = [open(os.path.join(self.directory, f"slot-{i}"), "a") for i in range(self.count)]
        held = []
        try:
            if large:  # in order, so two large files cannot deadlock
                for f in files:
                    fcntl.flock(f, fcntl.LOCK_EX)
                    held.append(f)
            else:
                while not held:
                    for f in files:
                        try:
                            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        except BlockingIOError:
                            continue
                        held.append(f)
                        break
                    else:
                        time.sleep(SLOT_WAIT)
            yield
        finally:
            for f in files:
                f.close()  # closing releases the lock
