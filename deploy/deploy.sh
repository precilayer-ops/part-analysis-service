#!/bin/bash
# Runs on a host (see docs/DEPLOY.md). One container per deployment, named
# featrec-<deployment>, on the host's network at the deployment's port, with
# its settings from /etc/featrec/<deployment>.env. The container's hard limits
# keep the host up whatever a file does: CONTAINER_MEMORY (swap included) and
# CONTAINER_CPUS from that file when set, at most 512 processes, and first in
# line for the kernel's out-of-memory killer, before the host's own services.
#
#   deploy.sh deploy <deployment> <image> <port>
#       start <image>; if /health does not answer within HEALTH_WAIT seconds,
#       put the previous container back and fail
#   deploy.sh rollback <deployment>
#       put the previous container back
#
# Jobs a stopped container was running go back to the queue when their lease
# runs out, and the new container redoes them.
set -euo pipefail

ENV_DIR=${ENV_DIR:-/etc/featrec}
SLOTS_DIR=${SLOTS_DIR:-/var/lib/featrec/slots}
HEALTH_WAIT=${HEALTH_WAIT:-120}

if [ -n "${REGISTRY_TOKEN:-}" ]; then
  docker login ghcr.io -u "$REGISTRY_USER" --password-stdin <<<"$REGISTRY_TOKEN" >/dev/null
  trap 'docker logout ghcr.io >/dev/null' EXIT
fi

healthy() {  # healthy <container> <port>
  for _ in $(seq "$HEALTH_WAIT"); do
    [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = true ] || return 1
    docker exec "$1" python -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:$2/health', timeout=2)" \
      >/dev/null 2>&1 && return 0
    sleep 1
  done
  return 1
}

restore() {  # restore <name>: the previous container back in place
  docker rm -f "$1" >/dev/null 2>&1 || true
  if ! docker inspect "$1-prev" >/dev/null 2>&1; then
    echo "$1: no previous container to go back to"
    return 1
  fi
  docker rename "$1-prev" "$1"
  docker start "$1" >/dev/null
  local image port
  image=$(docker inspect -f '{{.Config.Image}}' "$1")
  port=$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$1" | sed -n 's/^PORT=//p')
  if healthy "$1" "$port"; then
    echo "$1: back on $image, healthy on port $port"
  else
    echo "$1: back on $image, but it does not answer /health"
    return 1
  fi
}

deploy() {  # deploy <deployment> <image> <port>
  local name="featrec-$1" image=$2 port=$3 env="$ENV_DIR/$1.env"
  [ -r "$env" ] || { echo "missing $env (docs/DEPLOY.md, host setup)"; exit 1; }
  local memory cpus limits=(--pids-limit 512 --oom-score-adj 500)
  memory=$(sed -n 's/^CONTAINER_MEMORY=//p' "$env" | tail -n 1)
  cpus=$(sed -n 's/^CONTAINER_CPUS=//p' "$env" | tail -n 1)
  [ -z "$memory" ] || limits+=(--memory "$memory" --memory-swap "$memory")
  [ -z "$cpus" ] || limits+=(--cpus "$cpus")
  docker pull -q "$image" >/dev/null
  if docker inspect "$name" >/dev/null 2>&1; then
    docker rm -f "$name-prev" >/dev/null 2>&1 || true
    docker stop -t 30 "$name" >/dev/null
    docker rename "$name" "$name-prev"
  elif [ -n "$(ss -Hltn "sport = :$port")" ]; then
    echo "port $port is taken by something else (the old app?): switch over first (docs/DEPLOY.md)"
    exit 1
  fi
  docker run -d --name "$name" --restart unless-stopped --network host "${limits[@]}" \
    -e PORT="$port" -e ENV_FILE=/run/featrec.env -v "$env:/run/featrec.env:ro" \
    -e SLOTS_DIR=/slots -v "$SLOTS_DIR:/slots" \
    --log-opt max-size=20m --log-opt max-file=5 "$image" >/dev/null
  if healthy "$name" "$port"; then
    echo "$name: $image healthy on port $port"
  else
    echo "$name: $image did not become healthy; its last log lines:"
    docker logs --tail 40 "$name" 2>&1 || true
    restore "$name" || true
    exit 1
  fi
}

case "${1:-}" in
  deploy) deploy "$2" "$3" "$4" ;;
  rollback) restore "featrec-$2" ;;
  *) echo "usage: deploy.sh deploy <deployment> <image> <port> | rollback <deployment>"; exit 2 ;;
esac
