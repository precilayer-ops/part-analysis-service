# Deploying

`.github/workflows/ci.yml` tests every push and pull request. A push to
`main` or to one of the 8 deployment branches also builds the image and
pushes it to `ghcr.io/<owner>/<repo>:<version>-<commit>`. A push to a
deployment branch then deploys it: it runs [`deploy/deploy.sh`](../deploy/deploy.sh)
on the deployment's host over SSH.

| Branch | Host | Port | Old app's pm2 process | Old app's env file (copied at host setup) |
|---|---|---|---|---|
| `dev-8xparts` | `EC2` | 3001 | `dev-qr-8xparts` | `/home/ubuntu/8xp_ndcs_quaoar_app/dev-8xparts/.env.development` |
| `prod-8xparts` | `EC2` | 3002 | `prod-qr-8xparts` | `/home/ubuntu/8xp_ndcs_quaoar_app/prod-8xparts/.env.production` |
| `dev-ndcs` | `EC2` | 3003 | `dev-qr-ndcs` | `/home/ubuntu/8xp_ndcs_quaoar_app/dev-ndcs/.env.development` |
| `prod-ndcs` | `EC2` | 3004 | `prod-qr-ndcs` | `/home/ubuntu/8xp_ndcs_quaoar_app/prod-ndcs/.env.production` |
| `dev-pipl` | `EC2` | 3005 | `dev-qr-pipl` | `/home/ubuntu/8xp_ndcs_quaoar_app/dev-pipl/.env.development` |
| `prod-pipl` | `EC2` | 3006 | `prod-qr-pipl` | `/home/ubuntu/8xp_ndcs_quaoar_app/prod-pipl/.env.production` |
| `dev-pipl-deploy` | `PIPL_EC2` | 4004 | `dev-quaoar-backend-pipl` | `/opt/quaoar-app/dev-pipl-deploy/.env.development.pipl` |
| `prod-pipl-deploy` | `PIPL_EC2` | 4005 | `prod-quaoar-backend-pipl` | `/opt/quaoar-app/prod-pipl-deploy/.env.production.pipl` |

Branches, hosts and ports are the old app's deploy workflow's. Check each port
on the host before switching it over (`sudo ss -ltnp`). The 8xparts processes
start through `deploy-protected-8xparts.sh` and pm2's `ecosystem.config.js`
(`--env dev` or `--env prod`, which only partly match its env blocks). So
their live ports and env files may differ from the table: check with
`pm2 env <id>` (`PORT`, `NODE_ENV`). If a port differs, change it in `ci.yml`
first.

## Repository secrets

| Secret | What |
|---|---|
| `EC2_HOST`, `EC2_SSH_KEY` | The main host and the `ubuntu` user's private key (the old app's secrets). |
| `PIPL_EC2_HOST`, `PIPL_EC2_SSH_KEY` | The same for the PIPL host. |
| `EC2_KNOWN_HOSTS`, `PIPL_EC2_KNOWN_HOSTS` | Each host's SSH host key, so the workflow talks only to the real host. Get it with `ssh-keyscan -t ed25519 <host>` and check its fingerprint on the host (`ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub`). |

Pulling the image needs no stored credential: the deploy job's own token logs
the host in to the registry for that run only.

## Host setup (once per host)

Copy `deploy/setup-host.sh` to the host and run it with each of the host's
deployments and its old env file (table above):

```bash
sudo bash setup-host.sh \
  dev-8xparts=/home/ubuntu/8xp_ndcs_quaoar_app/dev-8xparts/.env.development \
  prod-8xparts=/home/ubuntu/8xp_ndcs_quaoar_app/prod-8xparts/.env.production
  # ... one pair per deployment on this host
```

The script:
- installs Docker if it is missing;
- creates `/var/lib/featrec/slots`, shared by all containers on the host;
- writes `/etc/featrec/<deployment>.env` (mode 600), adding `WORKERS=1`,
  `MIN_WORKERS` (1 for `prod-*`: a warm worker, ~110 MB; else 0),
  `HOST_SLOTS` (the CPU count; set `HOST_SLOTS=<n>` before `sudo` to choose),
  the container's hard limits `CONTAINER_MEMORY` (2560 MB for `prod-*`, else
  2048 MB; set `PROD_MEMORY_MB` / `DEV_MEMORY_MB` to choose) and
  `CONTAINER_CPUS` (the CPU count less half a CPU), and `WORKER_MEMORY_MB`
  512 MB below the container's limit.

### Keeping the host up

A file may fail; the host must not. Each file runs in a worker process that
is killed above `WORKER_MEMORY_MB` or after `JOB_TIMEOUT`, and that file
fails. Below that, `deploy.sh` starts every container with hard limits: its
memory (swap included, so it never pushes the host into swap), its CPUs, at
most 512 processes, and first in line for the kernel's out-of-memory killer,
ahead of the host's own services. Logs are capped at 5 × 20 MB per container.

Size the memory limits so that all containers on a host together fit in the
memory the host has free with its other services running (`free -m`,
"available"). The defaults fit a prod and a dev deployment (4.5 GB) on an
8 GB host with about 5 GB available. A file needing more than its worker's
limit fails with a clear message (on the defaults, STEP files above roughly
65 MB on prod and 50 MB on dev).

The other settings are in [`service/settings.py`](../service/settings.py).

## Switching a deployment over

The old app holds the port, so the first deploy of each deployment stops it.
Use `dev-pipl-deploy` as the example (the first to switch):

1. On the host: `pm2 stop dev-quaoar-backend-pipl && pm2 save` (the table
   gives each deployment's process).
2. Push the branch, or re-run the workflow for it. The deploy fails, with no
   change made, if the port is still taken.
3. To go back to the old app: `docker stop featrec-dev-pipl-deploy` and then
   `pm2 start dev-quaoar-backend-pipl && pm2 save`.

The old app's `src` on `dev-pipl-deploy` is the code the service follows
(commit 1e31583), so its answers and records should not change.

## Rolling back

Each deploy keeps the container it replaced, stopped, as
`featrec-<deployment>-prev`. To put it back:

```bash
bash deploy.sh rollback dev-ndcs
```

Here `deploy.sh` is a copy of `deploy/deploy.sh` on the host. A deploy whose
container does not answer `/health` within 2 minutes rolls itself back.

Logs: `docker logs featrec-<deployment>`, one JSON line per job.
