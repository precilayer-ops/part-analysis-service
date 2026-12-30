"""The MongoDB job store (needs a MongoDB at MONGO_TEST_URL)."""
import datetime as dt
import os
import threading
import uuid

import pytest
from pymongo import MongoClient
from pymongo.errors import ServerSelectionTimeoutError

from service import jobs as jobs_mod
from service.jobs import COMPLETED, FAILED, RUNNING, Jobs

URL = os.environ.get("MONGO_TEST_URL", "mongodb://127.0.0.1:27018")


@pytest.fixture
def db():
    client = MongoClient(URL, serverSelectionTimeoutMS=1500)
    try:
        client.admin.command("ping")
    except ServerSelectionTimeoutError:
        pytest.skip(f"no MongoDB at {URL}")
    name = f"featrec_test_{uuid.uuid4().hex[:8]}"
    yield client[name]
    client.drop_database(name)


def _expire(store, job_id):
    store.col.update_one({"_id": job_id}, {"$set": {"leaseUntil": dt.datetime(2000, 1, 1)}})


def test_oldest_first_and_only_once(db):
    store = Jobs(db)
    first, second = store.add("cnc_analysis", {"n": 1}), store.add("cnc_analysis", {"n": 2})
    assert store.waiting() == 2
    job = store.claim("a")
    assert str(job["_id"]) == first and job["status"] == RUNNING and job["attempts"] == 1
    assert str(store.claim("b")["_id"]) == second
    assert store.claim("c") is None and store.waiting() == 0


def test_complete_and_fail_need_the_owner(db):
    store = Jobs(db)
    job_id = store.add("cnc_analysis", {})
    job = store.claim("a")
    assert not store.complete(job["_id"], "b", {"x": 1})
    assert store.renew(job["_id"], "a") and not store.renew(job["_id"], "b")
    assert store.complete(job["_id"], "a", {"x": 1})
    done = store.get(job_id)
    assert done["status"] == COMPLETED and done["result"] == {"x": 1} and "leaseUntil" not in done
    other = store.add("cnc_analysis", {})
    assert store.fail(store.claim("a")["_id"], "a", {"status": False, "details": "boom"})
    assert store.get(other)["status"] == FAILED and store.get(other)["error"] == "boom"


def test_expired_lease_is_retried_once_then_failed(db):
    store = Jobs(db)
    job_id = store.add("cnc_analysis", {})
    job = store.claim("a")
    _expire(store, job["_id"])
    again = store.claim("b")
    assert again["_id"] == job["_id"] and again["owner"] == "b" and again["attempts"] == 2
    assert not store.complete(job["_id"], "a", {})  # the first owner lost it
    _expire(store, job["_id"])
    assert store.claim("c") is None
    failed = store.get(job_id)
    assert failed["status"] == FAILED and "interrupted" in failed["error"]


def test_concurrent_runners_take_each_job_exactly_once(db):
    store = Jobs(db)
    ids = {store.add("cnc_analysis", {"i": i}) for i in range(50)}
    taken, lock = [], threading.Lock()

    def runner(name):
        own = Jobs(MongoClient(URL)[db.name])
        while (job := own.claim(name)) is not None:
            with lock:
                taken.append(str(job["_id"]))
            own.complete(job["_id"], name, {})

    threads = [threading.Thread(target=runner, args=(f"r{i}",)) for i in range(3)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert sorted(taken) == sorted(ids)
    assert db[jobs_mod.COLLECTION].count_documents({"status": COMPLETED}) == 50


def test_unknown_or_malformed_id(db):
    store = Jobs(db)
    assert store.get("nope") is None and store.get("0" * 24) is None
    assert store.waiting() == 0
