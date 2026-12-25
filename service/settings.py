"""The deployment's settings: the old app's env values plus the service's own.

Values come from the environment; ENV_FILE may name a dotenv file (the old
app's .env.<environment>) whose values fill in what the environment lacks.
That includes the AWS keys the old app read from it (AWS_ACCESS_KEY_ID,
AWS_SECRET_ACCESS_KEY, AWS_SESSION_TOKEN); without them S3 uses the host's
role."""
import os
from dataclasses import dataclass, field

REQUIRED = ("DB_URL", "AWS_REGION", "AWS_S3_QUOTATION_FILES_BUCKET_NAME", "AWS_S3_QUAOAR_BUCKET_NAME")


@dataclass(frozen=True)
class Settings:
    db_url: str
    region: str
    quotation_bucket: str
    quaoar_bucket: str
    port: int = 3000
    workers: int = 1          # files processed at once by this deployment
    min_workers: int = 0      # CAD workers kept loaded while idle
    idle_seconds: float = 600  # an idle CAD worker beyond min_workers exits after this
    recycle_after: int = 200   # a CAD worker is replaced after this many files
    job_timeout: float = 300   # seconds for one file's processing
    worker_memory_mb: int = 3000  # a CAD worker above this is killed (Linux only)
    host_slots: int = 0        # files processed at once on the host, 0 = no host limit
    slots_dir: str = "/var/lib/featrec/slots"
    large_file_mb: float = 30  # larger uploads take every host slot
    jobs_dir: str = "/tmp/featrec-jobs"
    status_wait: float = 20    # seconds check-status waits for a running job
    aws_access_key_id: str | None = field(default=None, repr=False)
    aws_secret_access_key: str | None = field(default=None, repr=False)
    aws_session_token: str | None = field(default=None, repr=False)


def _read_env_file(path):
    values = {}
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip().removeprefix("export ").strip()
            value = value.strip()
            if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
                value = value[1:-1]
            values[key] = value
    return values


def load(environ=None):
    env = dict(os.environ if environ is None else environ)
    if env.get("ENV_FILE"):
        env = {**_read_env_file(env["ENV_FILE"]), **env}
    missing = [k for k in REQUIRED if not env.get(k)]
    if missing:
        raise SystemExit(f"Missing required environment variable: {', '.join(missing)}")
    num = {f: t for f, t in (("PORT", int), ("WORKERS", int), ("MIN_WORKERS", int),
                             ("IDLE_SECONDS", float), ("RECYCLE_AFTER", int), ("JOB_TIMEOUT", float),
                             ("WORKER_MEMORY_MB", int), ("HOST_SLOTS", int), ("LARGE_FILE_MB", float),
                             ("STATUS_WAIT", float))}
    extra = {k.lower(): t(env[k]) for k, t in num.items() if env.get(k)}
    for k in ("SLOTS_DIR", "JOBS_DIR", "AWS_ACCESS_KEY_ID", "AWS_SECRET_ACCESS_KEY", "AWS_SESSION_TOKEN"):
        if env.get(k):
            extra[k.lower()] = env[k]
    return Settings(db_url=env["DB_URL"], region=env["AWS_REGION"],
                    quotation_bucket=env["AWS_S3_QUOTATION_FILES_BUCKET_NAME"],
                    quaoar_bucket=env["AWS_S3_QUAOAR_BUCKET_NAME"], **extra)
