# Plan: replace the Quaoar app and image

Goal: one service in this repo does everything `8xp_ndcs_quaoar_app` and the
Quaoar SDK image do today, for all 8 deployments, with the frontend unchanged.
Design: [ARCHITECTURE.md](ARCHITECTURE.md). Each step ends with a check; a
step is done only when its check passes.

In scope: everything the old app and image do, plus the improvements that come
with replacing them (speed, reliability, deploys). Out of scope: new features,
a v2 API, and the open-API security fix (separate, under the security epic).

## Before starting

- [ ] **Repo**: an empty private repo under `precilayer-ops` (only its owner can
  create it); name to be chosen. Until then, work is committed locally.
- [ ] **Test data stores**: a separate test database on the dev MongoDB and a
  test S3 bucket (or a test prefix in the dev buckets), so the side-by-side runs
  never write into real tenant data.
- [ ] **Old-app sample**: one real `check-status` answer and the matching
  MongoDB documents from a dev deployment, as the exact shape to reproduce.

## 1. Service foundation

1. **Repo layout**: `featrec/` (core, as now) + `service/`. Dependencies:
   Starlette, uvicorn, python-multipart, boto3, pymongo, all pinned.
   *Check*: existing 25 tests pass; image builds.
2. **Settings**: read the same env values as the old app (`DB_URL`,
   `AWS_REGION`, `AWS_S3_QUOTATION_FILES_BUCKET_NAME`,
   `AWS_S3_QUAOAR_BUCKET_NAME`, `PORT`) plus `WORKERS`, `MIN_WORKERS`,
   `HOST_SLOTS`; refuse to start if one is missing.
   *Check*: starts with a copy of a real env file; fails clearly without one.
3. **Upload** (`POST /api/v1/process`): stream the upload to a temp file and
   to the quotation bucket under the same key format; 250 MB limit with the
   same 413 message; answer `{success, jobId: {id, ...}}`. Build `filesS3Data`
   in the multer-s3 shape (`fieldname`, `originalname`, `encoding`,
   `mimetype`, `size`, `bucket`, `key`, `location`, `etag`, ...).
   *Check*: field-by-field equal to the old app's for the same file (apart
   from times and etag).
4. **Job store**: `jobs` collection; atomic claim, lease renewed while
   running, expired lease goes back to the queue, one retry, then `failed`
   with the reason; queue position for `jobsInQueue`.
   *Check*: tests that kill a job mid-run (it is redone), fail one twice (it
   ends `failed`), and run 50 jobs from 3 processes (each runs exactly once).
5. **Workers and host slots**: start on demand, idle exit, `MIN_WORKERS`
   kept warm, replace on timeout/crash/memory limit, recycle after N jobs; a
   job holds a slot file lock from a shared host folder; very large files take
   all slots.
   *Check*: tests for each case, including two containers sharing the folder
   never running more than `HOST_SLOTS` jobs together.
6. **CNC processing**: featrec on the uploaded file; outputs uploaded in
   parallel to the Quaoar bucket under the same keys; URLs and the
   `quaoarResponseFiles` list in the same order (`[0].json`, `[1].png`,
   `[2].glb[plain, colored, ...]`).
   *Check*: same keys, URLs and list as the old app for the same part.
7. **Records**: port of `controller.js`: `staging_part_data` (all fields and
   formulas, including the quirks) and the 5 tables, with the same
   `createdAt`/`updatedAt`/`__v` fields Mongoose writes; inserted in one batch.
   *Check*: for each of the 81 reference parts, given the same JSON, every
   document equals the old app's field by field (apart from ids and times).
8. **Status** (`GET /api/v1/check-status/:jobId`): same answer shape and
   statuses; waits up to about 20 s for the job to finish before answering;
   404 for an unknown job.
   *Check*: the frontend's own polling code (run in a test) gets the result
   on its first check for a normal part.
9. **Housekeeping**: `/hello` as today, `/health`, the service version on
   every job document and log line (the app's tables stay exactly as the old
   app wrote them), one log line per job (time, size, peak memory,
   result), temp files removed at job end.
   *Check*: no files left on disk after 100 jobs, including failed ones.

### Status of section 1 (2026-12-23)

Built and tested: 39 tests pass in the Linux image (36 on Windows, where the
host-slot and ray-caster tests are skipped).

- Steps 1, 2, 4, 5, 9: done; their checks are tests (`test_jobs.py`,
  `test_workers.py`, `test_service.py`).
- Step 7 (records): done. The old app's own `controller.js`, run with its
  Mongoose models on a test MongoDB, and `service/records.py` were given the
  same 162 JSON files (the image's and ours for the 81 parts): all 1,192
  documents equal field by field, with the same number types (int32/double)
  and field order. `tests/test_records.py` keeps one such case as a
  regression test (a synthetic part touching every branch).
- Steps 3, 6, 8: done and tested end to end with a simulated S3 (moto); the
  first status check returns the result. Still to check against the old
  app's real answer once the sample under "Before starting" is available
  (multer-s3's `filesS3Data` for a real upload, and a real S3 bucket).

## 2. Same outputs as the image

The remaining differences from the image, worked on alongside section 1. Each
is checked on the 81 reference parts and on 40 new random parts, so the rules
are not just fitted to the first set.

1. `semanticCodes.warnings` (61/81 parts matched; now 72/81 with the DFM
   thickness/clearance rule; left: 2201-2203 on 4 parts, 4 thin-area misses).
2. Pocket (`prismaticMilling`) areas (56/81) and counts (72/81); now 66/81
   and 77/81. Left: grouping differences on 335 and 433 and faces the image
   calls chamfers (1083, 1106: see item 6).
3. `_turning.glb` for lathe parts (missing on 20 parts); now written on the
   same 22 bodies as the image, same layout and colors.
4. `nvFeatures` contents, mainly `nvGrooves` (74/81); now 77/81. Cells match
   exactly on 11 of 22 lathe bodies and within 1% on total volume on 17; most
   gaps come from the image cutting a tessellated model. Left: 1275, 433.
5. Lathe `shafts` (79/81), bore threads, `maximumTurnedState` volume/contour.
6. Chamfers (60/81 after the latest change) and `no_of_features` (59/81); now
   72/81 and 67/81, and 34/40 and 32/40 on 40 new parts. `no_of_features`
   is now 114/121 (211/299 on 299 untuned parts); the misses on the 121
   are image quirks or one-offs with no rule to tell them apart (listed in
   the README).
7. DFM min thickness / max clearance (limited by the image's licensed mesher)
   and edge accessibility.

*Check*: a field counts as done when it matches the image on at least 95% of
parts, or the remaining cases are explained and accepted by you.

### Status of section 2 (2026-12-24)

Every output file and JSON field the image writes is produced; the match
figures per field, on all 121 reference parts, are in the README ("Status
vs the `cnc-2025.2` image"), with what is left. DFM edge and vertex
accessibility and warnings 2201 and 2203 match the image on every reference
body, issue meshes included, and so does `extras.latheObstructions`. Not
done: inaccessible faces (2202: a reach test matches test parts but flags 61
real bodies the image does not; see the README). Bore threads need nothing: the
image's thread lists are empty on all 121 parts.

## 3. Side by side

1. A harness sends the same files to the old app (with the image) and to the
   new service, both writing to the test data stores, and compares: API
   answers, MongoDB documents, S3 keys and file contents.
2. Load and failure tests: 20 uploads at once across two containers sharing
   slots; the 75 MB part; restarting a container mid-job; S3 or MongoDB briefly
   unreachable.
3. Timing: upload-to-result time as the frontend sees it, old against new.

*Check*: no differences beyond the known, accepted ones from section 2; no
lost or doubled jobs; memory stays within the container limits.

### Status of section 3 (2026-12-24)

Run locally with `tools/sidebyside/` (the old app from `prod-ndcs` with the
`cnc-2025.2` image, and the service, each with a local S3 and database), in
a Docker VM of 2 CPUs and 1 GB:

- **Side by side, 120 reference parts, 2 at a time**: 120/120 completed on
  both. Answers, MongoDB documents and S3 keys have the same shape, keys,
  order and types; the only differences are the section 2 gaps and float
  noise. Twice the old app answered `completed` with `result: null` (a race
  in its status check); the service answered both.
- **Timing** (upload to result as the frontend sees it): old app 38 s median,
  179 s max, 2463 s in all (2 SDK containers of 0.25 CPU); service 1.8 s
  median, 68 s max, 209 s in all (1 worker, 1 CPU).
- **20 uploads at once** across two containers sharing 2 host slots: 20/20
  completed in 100 s, each job run once, never more than 2 slots held, peak
  memory 204 and 252 MiB.
- **Failures** (`failures.py`, a job running each time): container
  restarted, container killed, S3 not answering for 15 s, MongoDB not
  answering for 15 s: each ends with the file completed once and one
  staging document.
- **The 75 MB part** (085DAP1326, 24,524 faces): it took the 3 small files
  sent with it at 12 s median while it held both slots, and ended with a
  clear failure, run once. It needs about 2.1 GB while OCCT reads it, more
  than this VM has (the kernel killed the worker after 234 s). Natively it
  takes 314 s of processing after the fixes it led to (a crash on a pocket
  with no tool axis; turning sections and ray tests made faster, from
  more than 45 minutes); on a host with the memory, give it a `JOB_TIMEOUT`
  above that.

## 4. Build and deploy

1. GitHub Action: run the tests, build the image, push it to the registry
   (GitHub Container Registry, or AWS ECR) tagged with the version.
2. Deploy workflow for the same 8 branch names: on the right host, pull the
   tag, start the new container with the deployment's env file, wait for
   `/health`, stop the old one; on failure keep the old one running.
3. One-time server setup per host: Docker, the shared slots folder, login to
   the registry.

*Check*: deploying and rolling back a dev deployment works end to end.

### Status of section 4 (2026-12-24)

Written: `.github/workflows/ci.yml` (tests, image to GHCR tagged
`<version>-<commit>`, deploy of the 8 branches), `deploy/deploy.sh`,
`deploy/setup-host.sh`, `docs/DEPLOY.md`. `deploy.sh` was run locally
against Docker with test images: a port held by another program is refused
with nothing started; a first deploy comes up healthy; a new version keeps
the old container stopped as `-prev`; a version that never answers
`/health` is removed and the previous one is back and healthy; `rollback`
puts the previous version back. Still to do with you: the repo, its secrets
and the one-time host setup.

## 5. Switch over

1. One dev deployment: stop its pm2 process, start its container on the same
   port; use it from the frontend for a few days.
2. The other dev deployments, then prod one at a time.
3. After a quiet week on all 8: remove the old pm2 processes and Quaoar images
   from the servers (about 0.8 GB each), stop Redis if nothing else uses it,
   and archive `8xp_ndcs_quaoar_app`.

*Check*: each deployment's frontend flows (Cost Calculator, quote, RFQ, offer,
order) work on the new service; rollback is one command until step 3.
