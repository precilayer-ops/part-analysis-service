"""Jobs kept in the deployment's MongoDB, so they survive restarts.

A runner claims the oldest queued job atomically and holds a lease on it,
renewed while it works. A job whose lease runs out (its container stopped or
died) is queued again; after MAX_ATTEMPTS it is marked failed. Finished jobs
are removed after KEEP_DAYS."""
import datetime as dt

from bson import ObjectId
from bson.errors import InvalidId
from pymongo import ASCENDING, ReturnDocument

from . import VERSION

COLLECTION = "file_processing_jobs"
QUEUED, RUNNING, COMPLETED, FAILED = "queued", "running", "completed", "failed"
LEASE = dt.timedelta(seconds=60)
MAX_ATTEMPTS = 2
KEEP_DAYS = 90


def _now():
    return dt.datetime.now(dt.timezone.utc)


class Jobs:
    def __init__(self, db):
        self.col = db[COLLECTION]
        self.col.create_index([("status", ASCENDING), ("createdAt", ASCENDING)])
        self.col.create_index("finishedAt", expireAfterSeconds=KEEP_DAYS * 86400)

    def add(self, job_type, data):
        job_id = ObjectId()
        self.col.insert_one({"_id": job_id, "type": job_type, "status": QUEUED, "data": data,
                             "attempts": 0, "createdAt": _now()})
        return str(job_id)

    def claim(self, owner):
        """The oldest job to run (queued, or running with an expired lease),
        now leased to owner; None if there is none."""
        now = _now()
        self.col.update_many(
            {"status": RUNNING, "leaseUntil": {"$lt": now}, "attempts": {"$gte": MAX_ATTEMPTS}},
            {"$set": {"status": FAILED, "finishedAt": now,
                      "error": f"interrupted {MAX_ATTEMPTS} times (the service stopped while running it)"}})
        return self.col.find_one_and_update(
            {"$or": [{"status": QUEUED}, {"status": RUNNING, "leaseUntil": {"$lt": now}}]},
            {"$set": {"status": RUNNING, "owner": owner, "leaseUntil": now + LEASE, "startedAt": now,
                      "version": VERSION},
             "$inc": {"attempts": 1}},
            sort=[("createdAt", ASCENDING)], return_document=ReturnDocument.AFTER)

    def renew(self, job_id, owner):
        """Extends the lease; False if the job is no longer this owner's."""
        res = self.col.update_one({"_id": job_id, "owner": owner, "status": RUNNING},
                                  {"$set": {"leaseUntil": _now() + LEASE}})
        return res.matched_count == 1

    def _finish(self, job_id, owner, fields):
        res = self.col.update_one({"_id": job_id, "owner": owner, "status": RUNNING},
                                  {"$set": {**fields, "finishedAt": _now()}, "$unset": {"leaseUntil": ""}})
        return res.matched_count == 1

    def complete(self, job_id, owner, result):
        return self._finish(job_id, owner, {"status": COMPLETED, "result": result})

    def fail(self, job_id, owner, result):
        return self._finish(job_id, owner, {"status": FAILED, "error": result["details"], "result": result})

    def get(self, job_id):
        try:
            return self.col.find_one({"_id": ObjectId(job_id)})
        except (InvalidId, TypeError):
            return None

    def waiting(self):
        return self.col.count_documents({"status": QUEUED})
