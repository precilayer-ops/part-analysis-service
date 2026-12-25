#!/bin/bash
# One-time setup of a host (docs/DEPLOY.md): Docker, the slots folder all
# containers on the host share, and each deployment's settings file, copied
# from the old app's env file with this service's own values added.
#
#   sudo bash setup-host.sh <deployment>=<old app env file> ...
#   e.g. sudo bash setup-host.sh dev-ndcs=/home/ubuntu/8xp_ndcs_quaoar_app/dev-ndcs/.env.development
#
# Name every deployment of the host in one call: the limits are shared out
# among them. HOST_SLOTS (files processed at once on this host, all
# deployments together) defaults to the host's CPU count. A prod-* deployment
# keeps one CAD worker loaded.
#
# Limits come from the host itself, so the service can never take more than
# its share: SERVICE_MEMORY_MB (default half the host's memory) is shared
# out as each container's hard memory limit, every deployment getting
# MIN_CONTAINER_MB and the rest going out with a prod-* deployment counting
# twice; a worker is killed 256 MB below its container's limit, so a file
# fails before the container does. Each container may use all CPUs but half
# of one. deploy.sh reads CONTAINER_MEMORY and CONTAINER_CPUS.
set -euo pipefail

[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
MIN_CONTAINER_MB=768  # below this a worker has too little room for typical files
SLOTS=${HOST_SLOTS:-$(nproc)}
CPUS=$(awk -v n="$(nproc)" 'BEGIN { print (n > 1.5 ? n - 0.5 : 1) }')
TOTAL_MB=$(awk '/^MemTotal:/ { print int($2 / 1024) }' /proc/meminfo)
SHARE_MB=${SERVICE_MEMORY_MB:-$((TOTAL_MB / 2))}

weight() { case $1 in prod-*) echo 2 ;; *) echo 1 ;; esac; }
[ "$#" -gt 0 ] || { echo "name the host's deployments: <deployment>=<old app env file> ..."; exit 2; }
weights=0
for pair in "$@"; do weights=$((weights + $(weight "${pair%%=*}"))); done
SPARE_MB=$((SHARE_MB - $# * MIN_CONTAINER_MB))
if [ "$SPARE_MB" -lt 0 ]; then
  echo "$# deployments need at least $(($# * MIN_CONTAINER_MB)) MB; the service's share is $SHARE_MB MB (host: $TOTAL_MB MB):"
  echo "put fewer deployments on this host, or set SERVICE_MEMORY_MB higher if the host has it free"
  exit 1
fi
memory_of() { echo $((MIN_CONTAINER_MB + SPARE_MB * $(weight "$1") / weights)); }
echo "host $TOTAL_MB MB, service share $SHARE_MB MB"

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
  memory=$(memory_of "$name")
  case $name in prod-*) min=1 ;; *) min=0 ;; esac
  install -m 600 -o ubuntu -g ubuntu "$src" "$dst"
  printf '\n# featrec\nWORKERS=1\nMIN_WORKERS=%s\nWORKER_MEMORY_MB=%s\nHOST_SLOTS=%s\nCONTAINER_MEMORY=%sm\nCONTAINER_CPUS=%s\n' \
    "$min" "$((memory - 256))" "$SLOTS" "$memory" "$CPUS" >> "$dst"
  echo "$dst written: memory limit $memory MB, worker $((memory - 256)) MB"
done
