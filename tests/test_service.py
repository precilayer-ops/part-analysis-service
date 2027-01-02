"""The service end to end: upload, processing by a real CAD worker, S3
(simulated by moto), MongoDB (at MONGO_TEST_URL) and the status answer."""
import dataclasses
import os
import time
import uuid

import boto3
import pytest
from moto import mock_aws
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Pln
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from pymongo import MongoClient
from pymongo.errors import ServerSelectionTimeoutError
from starlette.testclient import TestClient

from service import VERSION, details, records, settings, workers
from service.app import create_app
from service.jobs import Jobs
from service.runner import Runner
from service.settings import Settings
from service.storage import Storage
from service.workers import HostSlots, Pool

MONGO = os.environ.get("MONGO_TEST_URL", "mongodb://127.0.0.1:27018")
REGION = "ap-south-1"


@pytest.fixture
def db():
    client = MongoClient(MONGO, serverSelectionTimeoutMS=1500)
    try:
        client.admin.command("ping")
    except ServerSelectionTimeoutError:
        pytest.skip(f"no MongoDB at {MONGO}")
    name = f"featrec_test_{uuid.uuid4().hex[:8]}"
    yield client[name]
    client.drop_database(name)


@pytest.fixture
def service(db, tmp_path):
    with mock_aws():
        s3 = boto3.client("s3", region_name=REGION)
        for bucket in ("quotes", "outputs"):
            s3.create_bucket(Bucket=bucket, CreateBucketConfiguration={"LocationConstraint": REGION})
        s = dataclasses.replace(
            Settings(db_url="x", region=REGION, quotation_bucket="quotes", quaoar_bucket="outputs"),
            jobs_dir=str(tmp_path / "jobs"), status_wait=60)
        jobs = Jobs(db)
        pool = Pool(s)
        runner = Runner(s, jobs, Storage(s, s3), pool, HostSlots(0, ""), db)
        runner.start()
        try:
            client = TestClient(create_app(s, jobs, Storage(s, s3), runner, db))
            client.pool = pool
            yield client, s3, s
        finally:
            runner.stop.set()
            pool.close()


def _step(tmp_path, shape=None):
    path = str(tmp_path / "block.stp")
    writer = STEPControl_Writer()
    writer.Transfer(shape or BRepPrimAPI_MakeBox(40, 20, 10).Shape(), STEPControl_AsIs)
    writer.Write(path)
    return path


def test_upload_to_result(service, db, tmp_path):
    client, s3, s = service
    with open(_step(tmp_path), "rb") as fh:
        r = client.post("/api/v1/process", files={"file": ("My Part (v2).stp", fh, "application/step")})
    assert r.status_code == 200
    job = r.json()["jobId"]
    upload = job["data"]
    assert upload["originalname"] == "My Part (v2).stp" and upload["key"].endswith("_MyPartv2.stp")
    assert upload["location"] == f"https://quotes.s3.{REGION}.amazonaws.com/{upload['key']}"
    assert s3.head_object(Bucket="quotes", Key=upload["key"])["ContentLength"] == upload["size"]

    started = time.monotonic()
    answer = client.get(f"/api/v1/check-status/{job['id']}").json()  # waits for the result
    assert answer["status"] == "completed" and time.monotonic() - started < 60
    result = answer["result"]
    assert result["status"] is True and answer["jobsInQueue"] == 0
    files = result["quaoarResponseFiles"]
    assert list(files[0]) == ["json"] and list(files[1]) == ["png"] and list(files[2]) == ["glb"]
    plain, colored = files[2]["glb"][:2]
    assert plain.endswith("My_Part__v2__0-1-1-1_1.glb") and colored.endswith("_1_colored.glb")
    for url in (files[0]["json"], files[1]["png"], plain, colored):
        head = s3.head_object(Bucket="outputs", Key=url.split(".amazonaws.com/", 1)[1])
        assert head["ContentType"] == "application/octet-stream"  # (what the app's SDK sent)
    staging = db[records.COLLECTIONS["staging"]].find_one()
    assert str(staging["_id"]) == result["stagingPartResponse"]["_id"]
    assert staging["bboxDx_mm"] == 40 and staging["numFaces"] == 6 and staging["name"]
    row = db[details.COLLECTIONS["details"]].find_one()
    assert row["stagingPartsDataId"] == staging["_id"] and row["jsonFileUrl"] == files[0]["json"]
    assert all("stagingPartsDataId_1" in db[c].index_information() for c in details.COLLECTIONS.values())
    assert os.listdir(s.jobs_dir) == []  # nothing left on disk
    assert db["file_processing_jobs"].find_one()["version"] == VERSION


def test_a_part_is_answered_when_its_details_cannot_be_saved(service, db, tmp_path, monkeypatch):
    def fail(*_):
        raise RuntimeError("no room")

    monkeypatch.setattr(details, "save", fail)
    client, _, _ = service
    with open(_step(tmp_path), "rb") as fh:
        job = client.post("/api/v1/process", files={"file": ("block.stp", fh, "application/step")}).json()["jobId"]
    answer = client.get(f"/api/v1/check-status/{job['id']}").json()
    assert answer["status"] == "completed" and answer["result"]["status"] is True
    assert db[records.COLLECTIONS["staging"]].count_documents({}) == 1
    assert db[details.COLLECTIONS["details"]].count_documents({}) == 0


def test_a_bad_file_fails_with_its_reason(service, db):
    client, _, _ = service
    r = client.post("/api/v1/process", files={"file": ("broken.stp", b"not a step file", "text/plain")})
    answer = client.get(f"/api/v1/check-status/{r.json()['jobId']['id']}").json()
    reason = "ValueError: Not a readable STEP or IGES file: the input file"
    assert answer["status"] == "failed"  # (the web page shows an error)
    assert answer["result"] == {"data": None, "status": False, "error": "Failed to process files", "details": reason}
    assert db["file_processing_jobs"].find_one()["error"] == reason


def test_a_storage_error_fails_the_job(service, db, tmp_path):
    client, s3, _ = service
    s3.delete_bucket(Bucket="outputs")
    with open(_step(tmp_path), "rb") as fh:
        job = client.post("/api/v1/process", files={"file": ("block.stp", fh, "application/step")}).json()["jobId"]
    answer = client.get(f"/api/v1/check-status/{job['id']}").json()
    assert answer["status"] == "failed" and "NoSuchBucket" in answer["result"]["details"]
    assert db[records.COLLECTIONS["staging"]].count_documents({}) == 0


def test_a_file_without_a_solid_fails_with_its_reason(service, tmp_path):
    # A STEP file with one loose face: nothing to machine, and nothing the app
    # could price but zero volume.
    client, _, _ = service
    with open(_step(tmp_path, BRepBuilderAPI_MakeFace(gp_Pln(), 0, 10, 0, 10).Face()), "rb") as fh:
        r = client.post("/api/v1/process", files={"file": ("face.stp", fh.read(), "application/step")})
    answer = client.get(f"/api/v1/check-status/{r.json()['jobId']['id']}").json()
    assert answer["status"] == "failed"
    assert answer["result"]["details"] == "ValueError: The file contains no solid body (nothing to machine)"


def test_a_file_over_a_limit_fails_its_job_and_the_next_one_runs(service, db, tmp_path, monkeypatch):
    client, _, s = service
    monkeypatch.setattr(workers, "POLL", 0)

    def upload():
        with open(_step(tmp_path), "rb") as fh:
            job = client.post("/api/v1/process", files={"file": ("block.stp", fh, "application/step")}).json()["jobId"]
        return client.get(f"/api/v1/check-status/{job['id']}").json()

    client.pool.s = dataclasses.replace(s, job_timeout=0)
    answer = upload()
    assert answer["status"] == "failed" and answer["result"]["details"] == "timed out after 0 s"
    assert db[records.COLLECTIONS["staging"]].count_documents({}) == 0 and os.listdir(s.jobs_dir) == []
    client.pool.s = s
    assert upload()["result"]["status"] is True


def test_requests_the_app_rejects(service):
    client, _, _ = service
    assert client.post("/api/v1/process", data={"x": "1"}).json() == {"error": "No file uploaded"}
    r = client.get("/api/v1/check-status/does-not-exist")
    assert r.status_code == 404 and r.json() == {"success": False, "message": "Job not found"}
    assert client.get("/hello").json() == {"message": "Quaoar microservice is running"}
    assert client.get("/health").json() == {"status": "ok"}


def test_s3_uses_the_aws_keys_of_the_env_file(tmp_path):
    # The old app read them from its env file (fromEnv after dotenv); the
    # container gets only ENV_FILE, so they must reach the S3 client from it.
    env_file = tmp_path / ".env.development"
    env_file.write_text("DB_URL=mongodb://db\nAWS_REGION=ap-south-1\nAWS_S3_QUOTATION_FILES_BUCKET_NAME=q\n"
                        "AWS_S3_QUAOAR_BUCKET_NAME=o\nAWS_ACCESS_KEY_ID=AKIAEXAMPLE\n"
                        "AWS_SECRET_ACCESS_KEY='secret-example'\n")
    s = settings.load({"ENV_FILE": str(env_file)})
    assert "secret-example" not in repr(s)
    credentials = Storage(s).s3._request_signer._credentials
    assert (credentials.access_key, credentials.secret_key) == ("AKIAEXAMPLE", "secret-example")
