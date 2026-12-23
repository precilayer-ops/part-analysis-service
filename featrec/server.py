"""Warm HTTP service: worker processes load OCCT once and stay up, so a file
costs only its processing time.

    python -m featrec.server [--port 8080] [--workers N] [--timeout 300]

POST /process?name=<name>&ext=<stp|step>  body: the STEP file
    200 {"files": {"<name>.json": base64, "<name>.png": base64, ...}}
        the same files the SDK writes with -image -gltf -gltfWithColors
    400 bad name or extension, 413 file too large, 422 the file could not
    be processed, 504 timed out (the worker is replaced)
GET /health   200 once all workers are warm
"""
import argparse
import base64
import json
import multiprocessing
import os
import queue
import re
import tempfile
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

MAX_UPLOAD = 512 * 1024 * 1024  # bytes
NAME = re.compile(r"^[^/\\\0]{1,200}$")
EXTENSIONS = ("stp", "step")


def process(step, name, ext):
    """Runs one file in this (worker) process; returns {file name: bytes}."""
    from .pipeline import inspect_file
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, f"input.{ext}")
        with open(src, "wb") as fh:
            fh.write(step)
        out = os.path.join(tmp, "out")
        os.mkdir(out)
        stem = os.path.join(out, name)
        doc = inspect_file(src, stem, image=True, gltf=True, gltf_colors=True)
        with open(f"{stem}.json", "w") as fh:
            json.dump(doc, fh, indent=2)
        files = {}
        for f in os.listdir(out):
            with open(os.path.join(out, f), "rb") as fh:
                files[f] = fh.read()
        return files


def _worker_loop(conn):
    from . import pipeline  # noqa: F401  (loads OCCT before the first job)
    conn.send("ready")
    while True:
        args = conn.recv()
        try:
            conn.send(("ok", process(*args)))
        except Exception as exc:  # reported to the client as 422, without temp paths
            message = re.sub(r"\S*input\.(stp|step)\b", "the input file", str(exc))
            conn.send(("error", f"{type(exc).__name__}: {message}"))


class Worker:
    def __init__(self, ctx):
        self.conn, child = ctx.Pipe()
        self.proc = ctx.Process(target=_worker_loop, args=(child,), daemon=True)
        self.proc.start()
        child.close()
        if self.conn.recv() != "ready":
            raise RuntimeError("worker failed to start")

    def kill(self):
        self.proc.kill()
        self.proc.join()
        self.conn.close()


class JobFailed(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


class Workers:
    """A fixed set of warm worker processes; one job per worker at a time."""

    def __init__(self, count, timeout):
        self.ctx = multiprocessing.get_context("spawn")
        self.timeout = timeout
        self.idle = queue.Queue()
        for _ in range(count):
            self.idle.put(Worker(self.ctx))

    def run(self, step, name, ext):
        worker = self.idle.get()
        healthy = False
        try:
            worker.conn.send((step, name, ext))
            if not worker.conn.poll(self.timeout):
                raise JobFailed(504, f"timed out after {self.timeout} s")
            try:
                status, result = worker.conn.recv()
            except EOFError:
                raise JobFailed(500, "worker crashed") from None
            healthy = True
            if status != "ok":
                raise JobFailed(422, result)
            return result
        finally:
            if not healthy:
                worker.kill()
                worker = Worker(self.ctx)
            self.idle.put(worker)


class Handler(BaseHTTPRequestHandler):
    workers = None  # set by serve()

    def _reply(self, status, body):
        data = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if urlparse(self.path).path == "/health":
            self._reply(200, {"status": "ok"})
        else:
            self._reply(404, {"error": "not found"})

    def do_POST(self):
        url = urlparse(self.path)
        if url.path != "/process":
            return self._reply(404, {"error": "not found"})
        query = parse_qs(url.query)
        name = query.get("name", [""])[0]
        ext = query.get("ext", ["stp"])[0].lower()
        if not NAME.match(name) or name in (".", ".."):
            return self._reply(400, {"error": "invalid name"})
        if ext not in EXTENSIONS:
            return self._reply(400, {"error": f"extension must be one of {EXTENSIONS}"})
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0:
            return self._reply(400, {"error": "empty body"})
        if length > MAX_UPLOAD:
            return self._reply(413, {"error": "file too large"})
        step = self.rfile.read(length)
        started = time.time()
        try:
            files = self.workers.run(step, name, ext)
        except JobFailed as exc:
            return self._reply(exc.status, {"error": str(exc)})
        self._reply(200, {"processingTime": round(time.time() - started, 3),
                          "files": {k: base64.b64encode(v).decode() for k, v in files.items()}})

    def log_message(self, fmt, *args):
        print(f"{self.address_string()} {fmt % args}", flush=True)


def serve(port, workers, timeout):
    Handler.workers = Workers(workers, timeout)
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print(f"featrec listening on :{port} with {workers} warm workers", flush=True)
    server.serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORT", 8080)))
    parser.add_argument("--workers", type=int,
                        default=int(os.environ.get("WORKERS", os.cpu_count() or 1)))
    parser.add_argument("--timeout", type=float, default=float(os.environ.get("JOB_TIMEOUT", 300)))
    args = parser.parse_args()
    serve(args.port, args.workers, args.timeout)


if __name__ == "__main__":
    main()
