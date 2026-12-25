#!/bin/bash
# One-time setup of a host (docs/DEPLOY.md): Docker, the slots folder all
# containers on the host share, and each deployment's settings file, copied
# from the old app's env file with this service's own values added.
#
#   sudo bash setup-host.sh <deployment>=<old app env file> ...
#   e.g. sudo bash setup-host.sh dev-ndcs=/home/ubuntu/8xp_ndcs_quaoar_app/dev-ndcs/.env.development
#
# HOST_SLOTS (files processed at once on this host, all deployments together)
# defaults to the host's CPU count. A prod-* deployment keeps one CAD worker
# loaded. Each container gets a hard memory limit (PROD_MEMORY_MB /
# DEV_MEMORY_MB, defaults 2560 / 2048: chosen so that a prod and a dev
# deployment together stay inside the free memory of an 8 GB host running
# other services) and a CPU limit leaving half a CPU to the host; a worker is
# killed 512 MB below its container's limit, so a file fails before the
# container does. deploy.sh reads CONTAINER_MEMORY and CONTAINER_CPUS.
set -euo pipefail

[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
SLOTS=${HOST_SLOTS:-$(nproc)}
CPUS=$(awk -v n="$(nproc)" 'BEGIN { print (n > 1.5 ? n - 0.5 : 1) }')

if ! command -v docker >/dev/null; then
  apt-get update && apt-get install -y docker.io
fi
usermod -aG docker ubuntu
install -d -m 755 /var/lib/featrec/slots
install -d -m 700 -o ubuntu -g ubuntu /etc/featrec

for pair in "$@"; do
  name=${pair%%=*} src=${pair#*=}
  dst=/etc/featrec/$name.env
  [ -r "$src" ] || { echo "cannot read $src"; exit 1; }
  if [ -e "$dst" ]; then echo "$dst exists, left as it is"; continue; fi
  case $name in
    prod-*) min=1 memory=${PROD_MEMORY_MB:-2560} ;;
    *) min=0 memory=${DEV_MEMORY_MB:-2048} ;;
  esac
  install -m 600 -o ubuntu -g ubuntu "$src" "$dst"
  printf '\n# featrec\nWORKERS=1\nMIN_WORKERS=%s\nWORKER_MEMORY_MB=%s\nHOST_SLOTS=%s\nCONTAINER_MEMORY=%sm\nCONTAINER_CPUS=%s\n' \
    "$min" "$((memory - 512))" "$SLOTS" "$memory" "$CPUS" >> "$dst"
  echo "$dst written"
done
