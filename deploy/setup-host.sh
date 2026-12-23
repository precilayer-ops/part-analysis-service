#!/bin/bash
# One-time setup of a host (docs/DEPLOY.md): Docker, the slots folder all
# containers on the host share, and each deployment's settings file, copied
# from the old app's env file with this service's own values added.
#
#   sudo bash setup-host.sh <deployment>=<old app env file> ...
#   e.g. sudo bash setup-host.sh dev-ndcs=/home/ubuntu/8xp_ndcs_quaoar_app/dev-ndcs/.env.development
#
# HOST_SLOTS (files processed at once on this host, all deployments together)
# defaults to the host's CPU count.
set -euo pipefail

[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
SLOTS=${HOST_SLOTS:-$(nproc)}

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
  install -m 600 -o ubuntu -g ubuntu "$src" "$dst"
  printf '\n# featrec\nWORKERS=1\nMIN_WORKERS=0\nHOST_SLOTS=%s\n' "$SLOTS" >> "$dst"
  echo "$dst written"
done
