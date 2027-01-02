"""Runs queued jobs: the CNC analysis of an uploaded STEP file, with the
result the old app returned (its processUserStepFile). Unlike there, the job
of a file that cannot be processed fails: the web page then says so, while it
shows a blank part for a completed job with an error."""
import json
import logging
import os
import shutil
import socket
import threading
import time
import uuid

from . import VERSION, details, records
from .jobs import LEASE
from .storage import extension, safe_name
from .workers import ProcessingError

log = logging.getLogger("featrec.jobs")
IDLE_WAIT = 0.5  # seconds a runner waits for new work before checking again
TABLE_ORDER = ("holes", "warnings", "grooves", "shafts", "axis_bores")


def _error_result(exc):
    """The app's answer for a file it could not process."""
    response = getattr(exc, "response", None)  # botocore's ClientError
    code = response.get("Error", {}).get("Code") if isinstance(response, dict) else None
    message = "Failed to upload files to S3" if code in ("NoSuchBucket", "NoSuchKey") else "Failed to process files"
    return {"data": None, "status": False, "error": message, "details": str(exc)}


class Runner:
    def __init__(self, settings, jobs, storage, pool, slots, db):
        self.s, self.jobs, self.storage, self.pool, self.slots, self.db = settings, jobs, storage, pool, slots, db
        self.wake = threading.Event()
        self.stop = threading.Event()
        self.host = socket.gethostname()

    def start(self):
        details.create_indexes(self.db)
        shutil.rmtree(self.s.jobs_dir, ignore_errors=True)  # leftovers of a previous run
        os.makedirs(self.s.jobs_dir, exist_ok=True)
        for _ in range(self.s.workers):
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        owner = f"{self.host}:{os.getpid()}:{uuid.uuid4().hex[:8]}"
        while not self.stop.is_set():
            try:
                job = self.jobs.claim(owner)
            except Exception:
                log.exception("could not read the job queue")
                job = None
            if job is None:
                self.wake.wait(IDLE_WAIT)
                self.wake.clear()
                continue
            self._run(job, owner)

    def _run(self, job, owner):
        held = threading.Event()

        def renew():
            while not held.wait(LEASE.total_seconds() / 4):
                try:
                    if not self.jobs.renew(job["_id"], owner):
                        log.warning("job %s: lease lost", job["_id"])
                        return
                except Exception:
                    log.exception("job %s: could not renew the lease", job["_id"])

        threading.Thread(target=renew, daemon=True).start()
        started = time.monotonic()
        info = {"peak_mb": None}
        finish = self.jobs.fail
        try:
            result = self.process(job["data"], info)
            finish = self.jobs.complete
        except ProcessingError as exc:
            result = _error_result(exc)
        except Exception as exc:  # storage, the database or anything unexpected
            log.exception("job %s failed", job["_id"])
            result = _error_result(exc)
        finally:
            held.set()
        if not finish(job["_id"], owner, result):
            log.warning("job %s: finished after its lease was lost; result dropped", job["_id"])
        log.info(json.dumps({"job": str(job["_id"]), "version": VERSION, "file": job["data"]["filesS3Data"].get("originalname"),
                             "bytes": job["data"]["filesS3Data"].get("size"), "ok": result["status"],
                             "seconds": round(time.monotonic() - started, 3), "peak_mb": info["peak_mb"],
                             **({} if result["status"] else {"error": result["details"]})}))

    def process(self, data, info):
        upload = data["filesS3Data"]
        job_dir = data["dir"]
        src = os.path.join(job_dir, f"input.{extension(upload['originalname'])}")
        out_dir = os.path.join(job_dir, "out")
        try:
            if not os.path.exists(src):  # another container took the upload
                os.makedirs(job_dir, exist_ok=True)
                self.storage.download_input(upload["key"], src)
            os.makedirs(out_dir, exist_ok=True)
            name = safe_name(upload["originalname"])
            large = (upload.get("size") or 0) > self.s.large_file_mb * 1024 * 1024
            with self.slots.hold(large):
                info["peak_mb"] = self.pool.run(src, out_dir, name)
            with open(os.path.join(out_dir, f"{name}.json")) as fh:
                doc = json.load(fh)
            files = self.storage.upload_outputs(out_dir, name)
            recs = records.build(doc, upload["originalname"])
            records.save(self.db, recs)
            self._save_details(doc, recs["staging"]["_id"], files[0]["json"])
            return {
                "message": "Files processed and uploaded successfully",
                "status": True,
                "quaoarResponseFiles": files,
                "stagingPartResponse": records.answer(recs["staging"]),
                "filesS3Data": upload,
                "partsDescriptionData": [[records.answer(d) for d in recs[k]] for k in TABLE_ORDER],
            }
        finally:
            shutil.rmtree(job_dir, ignore_errors=True)

    def _save_details(self, doc, parent, json_url):
        """Saves the extra tables. The app does not need them to show or price
        the part, so the job goes on without them if that fails."""
        try:
            details.save(self.db, details.build(doc, parent, json_url))
        except Exception:
            log.exception("could not save the details of part %s", parent)
