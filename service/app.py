"""The HTTP API, answering exactly as the old app (8xp_ndcs_quaoar_app):

POST /api/v1/process            multipart field "file" (max 250 MB)
     200 {"success": true, "jobId": {"id": ..., "name": ..., "data": ...}}
GET  /api/v1/check-status/<id>  200 {"success", "jobId", "status", "jobsInQueue", "result"}
     status is processing / completed / failed (failed: the file could not be
     processed, with the reason in result.details, or was interrupted twice);
     while processing, the answer waits up to STATUS_WAIT seconds for the job
     to finish.
GET  /hello                     as the app
GET  /health                    200 when MongoDB answers, else 503

    python -m service.app       (settings: see service/settings.py)
"""
import asyncio
import logging
import os
import shutil
import uuid

from starlette.applications import Starlette
from starlette.concurrency import run_in_threadpool
from starlette.datastructures import UploadFile
from starlette.middleware import Middleware
from starlette.middleware.cors import CORSMiddleware
from starlette.responses import JSONResponse
from starlette.routing import Route

from .jobs import COMPLETED, FAILED, QUEUED, RUNNING
from .storage import extension

MAX_UPLOAD = 250 * 1024 * 1024
TOO_LARGE = {"message": f"File too large. Maximum allowed size is {MAX_UPLOAD // (1024 * 1024)}MB."}
STATUS_POLL = 0.25
log = logging.getLogger("featrec.api")


def create_app(settings, jobs, storage, runner, db):
    async def process(request):
        if int(request.headers.get("content-length") or 0) > MAX_UPLOAD + 1024 * 1024:
            return JSONResponse(TOO_LARGE, status_code=413)
        form = await request.form(max_files=1)
        upload = form.get("file")
        if not isinstance(upload, UploadFile):
            return JSONResponse({"error": "No file uploaded"}, status_code=400)
        if upload.size is not None and upload.size > MAX_UPLOAD:
            return JSONResponse(TOO_LARGE, status_code=413)
        job_dir = os.path.join(settings.jobs_dir, uuid.uuid4().hex)
        os.makedirs(job_dir)
        path = os.path.join(job_dir, f"input.{extension(upload.filename or '')}")
        try:
            with open(path, "wb") as fh:
                await run_in_threadpool(shutil.copyfileobj, upload.file, fh, 1024 * 1024)
            record = await run_in_threadpool(storage.upload_input, path, upload.filename or "",
                                             upload.content_type or "application/octet-stream")
        except Exception:
            log.exception("upload failed")
            shutil.rmtree(job_dir, ignore_errors=True)
            return JSONResponse({"error": "Internal Server Error"}, status_code=500)
        try:
            job_id = await run_in_threadpool(jobs.add, "cnc_analysis", {"filesS3Data": record, "dir": job_dir})
        except Exception:
            log.exception("could not queue the job")
            shutil.rmtree(job_dir, ignore_errors=True)
            return JSONResponse({"message": "Error processing file", "status": False})
        runner.wake.set()
        return JSONResponse({"success": True, "jobId": {"name": "processing_file", "data": record, "id": job_id}})

    async def check_status(request):
        job_id = request.path_params["job_id"]
        try:
            job = await run_in_threadpool(jobs.get, job_id)
            if job is None:
                return JSONResponse({"success": False, "message": "Job not found"}, status_code=404)
            waited = 0.0
            while job["status"] in (QUEUED, RUNNING) and waited < settings.status_wait:
                await asyncio.sleep(STATUS_POLL)
                waited += STATUS_POLL
                job = await run_in_threadpool(jobs.get, job_id)
            status = {COMPLETED: "completed", FAILED: "failed"}.get(job["status"], "processing")
            return JSONResponse({
                "success": True, "jobId": job_id, "status": status,
                "jobsInQueue": await run_in_threadpool(jobs.waiting),
                "result": job.get("result"),
            })
        except Exception as exc:
            return JSONResponse({"success": False, "error": str(exc)}, status_code=500)

    async def hello(request):
        return JSONResponse({"message": "Quaoar microservice is running"})

    async def health(request):
        try:
            await run_in_threadpool(db.client.admin.command, "ping")
        except Exception:
            return JSONResponse({"status": "database unreachable"}, status_code=503)
        return JSONResponse({"status": "ok"})

    return Starlette(routes=[
        Route("/api/v1/process", process, methods=["POST"]),
        Route("/api/v1/check-status/{job_id}", check_status),
        Route("/hello", hello),
        Route("/health", health),
    ], middleware=[Middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])])


def main():
    import uvicorn
    from pymongo import MongoClient

    from . import settings as settings_mod
    from .jobs import Jobs
    from .runner import Runner
    from .storage import Storage
    from .workers import HostSlots, Pool

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    s = settings_mod.load()
    db = MongoClient(s.db_url).get_default_database("test")  # Mongoose's default too
    jobs = Jobs(db)
    storage = Storage(s)
    runner = Runner(s, jobs, storage, Pool(s), HostSlots(s.host_slots, s.slots_dir), db)
    runner.start()
    uvicorn.run(create_app(s, jobs, storage, runner, db), host="0.0.0.0", port=s.port, log_level="warning")


if __name__ == "__main__":
    main()
