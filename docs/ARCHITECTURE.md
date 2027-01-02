# One service for manufacturing files

This repo replaces both the Quaoar SDK image and `8xp_ndcs_quaoar_app`. It
becomes a single Python service: it takes a file upload, recognizes features,
writes the outputs to S3 and the records to MongoDB, and answers the
frontend exactly as the old app does.

Priorities, in order: reliable, fast, easy to extend to new kinds of files and
analyses. Moving to production early is not a priority.

## What the old app does (and the new service must keep)

| Job | Today (Node) |
|---|---|
| Upload API | `POST /api/v1/process`, multipart field `file`, max 250 MB, stored in the quotation bucket as `DD-MM-YYYY/DD-MM-YYYY_HH_mm_ss_<name><ext>`. Answers `{success, jobId: {id, ...}}`: the frontend reads `jobId.id`. |
| Status API | `GET /api/v1/check-status/:jobId` returns `{success, jobId, status: processing/completed/failed, jobsInQueue, result}`. The frontend polls every 5 s, for up to 25 minutes. |
| Result | `{message, status, quaoarResponseFiles, stagingPartResponse, filesS3Data, partsDescriptionData}`. The frontend reads files **by position**: `[0].json`, `[1].png`, `[2].glb[0]` (plain), `[2].glb[1]` (colored). It stores `filesS3Data` (the multer-s3 upload object) and `stagingPartResponse._id`. |
| Outputs | Uploaded to the Quaoar bucket under `DD-MM-YYYY/<ms>_<name>/outputs/<file>`, with public-style URLs. |
| Records | `staging_part_data` (about 60 fields computed from the JSON) and 5 tables: holes, axis bores, shafts, nv grooves, semantic warnings. |
| Deployments | 8 (8xparts, ndcs, pipl, pipl-deploy, each dev and prod), each with its own env file, database, buckets, queue name and port. |
| Callers | The make frontend's Cost Calculator, quotes, RFQs, offers and orders, all through `processFileWithAnalysis`. |

## Design

```
featrec/        geometry core: STEP in, JSON + PNG + GLB out. No I/O, no secrets.
service/
  app.py        HTTP (Starlette): the two v1 endpoints (same answers as today), /hello, /health
  settings.py   the deployment's env values (same names as the old app)
  jobs.py       job records (kept in MongoDB): claim, lease, retry
  runner.py     the job loop and the CNC analysis job (featrec, uploads, records)
  workers.py    CAD worker processes and the host-wide slot limit
  storage.py    S3 upload/download, keys and URLs as today
  records.py    JSON -> staging_part_data + 5 tables (port of controller.js)
  details.py    JSON -> 4 tables the old app did not have
```

### One container per deployment, with a host-wide limit

Each of the 8 deployments gets its own container, in place of its pm2 process,
on the same port and with the same env file. One container knows only its own
tenant's database and buckets, so tenants cannot mix, and a crash or a bad
deploy affects one deployment only. The frontend URLs and the reverse proxy
stay as they are.

Two things keep 6 containers on one EC2 cheap and safe:

- **Workers start on demand.** A container loads the CAD engine when a job
  arrives and lets the worker go after about 10 idle minutes, so an idle
  deployment holds only Python (about 100 MB). A deployment can keep one
  worker warm (`MIN_WORKERS=1`) to avoid the ~3 s start on its first file.
- **A host-wide slot limit.** All containers on a host mount the same small
  folder holding a fixed number of slots (`HOST_SLOTS`, for example 2). A job
  takes a slot (a file lock) before it starts and waits while none is free. So
  however many tenants upload at once, only that many files are processed at
  the same time on the host, and very large files take every slot so they run
  alone. Each container also has a memory limit, so a runaway file only kills
  its own worker.

### Fast where the user waits

Processing takes 0.3 s, but today the user waits much longer: the upload goes
to S3, the job is queued, the worker downloads the file again, the outputs are
uploaded one by one, and the frontend only checks every 5 s.

- **Status waits for the result.** `check-status` holds the request (up to
  about 20 s) until the job finishes, then answers at once. The frontend's
  first check comes right after the upload, so a normal part completes on that
  first check, with no frontend change, instead of after 5 s or more.
- **No second download.** The worker uses the uploaded file already on disk;
  S3 is read only if the job was moved to another worker after a restart.
- **Outputs upload in parallel**, and the database writes go in one batch.

### Reliable

- **Jobs live in the tenant's MongoDB** (`jobs` collection), not in memory or
  Redis. A job is claimed atomically, its lease is renewed while it runs, and a
  job whose container died goes back to the queue: one retry, then `failed`
  with the reason. Old jobs stay queryable (history, failures, timings).
  This removes Redis from the setup.
- **Workers**: load the CAD engine once and keep it; are killed and replaced
  on a timeout, a crash or too much memory (the job is then `failed`, as for
  any file that cannot be processed, so the web page shows an error); are recycled after N jobs so memory
  stays flat.
- **No local leftovers**: temp files are deleted when the job ends, so the
  hourly cleanup cron goes away. Nothing kills containers.
- **Traceability**: every record and JSON carries the service version; each
  job logs tenant, time, file size, peak memory and errors.

### Same answers, same records

- The two v1 endpoints answer exactly as the old app (including `jobId.id`
  and the positional `quaoarResponseFiles`), and `filesS3Data` has the
  multer-s3 shape the frontend stores.
- Records keep the same collections, field names, timestamps and formulas as
  `controller.js`, including its quirks (for example chamfer area = length x
  width, `no_of_features` counting fillets and chamfers divided by 3).
  Changing a formula becomes a deliberate, separate change.
- Anything more we store goes into tables of its own (`details.py`), linked by
  `stagingPartsDataId`: the app's models pass unknown fields of the old tables
  on to its web pages.

### Ready for other files and analyses

Every job carries a `type`. Today there is one, `cnc_analysis` (STEP: features,
files and records). A new kind of work (a drawing PDF, an STL, a quoting step)
is a new job function next to the CNC one in `runner.py` (moved into its own
module once there are two); the queue, workers, storage, limits and logging
come with it. A v2 API for choosing the
type is added with the first new type, not before.

### Known gap kept for now: the API is open

Like the old app, anyone who knows the URL can upload files (no login, any
origin). The browser calls the service directly, so it cannot hold a secret.
The fix (a short-lived token from the make backend, or an origin and rate
limit check) changes the frontend, so it is a separate step, best under the
security epic.

## Deployment

- A GitHub Action builds the image once per commit and pushes it to the
  GitHub Container Registry, tagged `<version>-<commit>`.
- Deploying a deployment (`deploy/deploy.sh`) means: pull the tag, stop the
  running container (it keeps the deployment's port, so the two cannot run
  together), start the new one, wait for `/health`; if it does not answer, the
  previous container is started again. Jobs the stopped container was running
  go back to the queue when their lease runs out. Rolling back is one command
  that puts the previous container back. The branch names stay as today
  (`dev-8xparts`, `prod-8xparts`, ...). Steps: [DEPLOY.md](DEPLOY.md).
- Resources on the main host (6 deployments): about 600 MB while idle (more
  for each deployment that keeps a warm worker), and at most `HOST_SLOTS`
  files in progress at once, each about 300 MB, a very large one up to about
  2 GB.

## Switching over

See [PLAN.md](PLAN.md).
