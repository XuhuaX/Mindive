#!/usr/bin/env bash
set -euo pipefail
host=${1:?Usage: bash tunnel.sh SSH_HOST_ALIAS}
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 0' INT TERM
for port in 8791 8792 8793 8794; do
  ssh -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
      -L "127.0.0.1:$port:127.0.0.1:$port" -- "$host" &
  pids+=("$!")
done
while sleep 2; do
  for pid in "${pids[@]}"; do
    kill -0 "$pid" 2>/dev/null || { echo "SSH tunnel exited" >&2; exit 1; }
  done
done
