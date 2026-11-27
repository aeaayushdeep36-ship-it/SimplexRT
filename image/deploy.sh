#!/usr/bin/env bash
# Deploy compiled SimplexRT QNX 8.0 binaries & startup script to a running QEMU VM
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HOST="${SIMPLEX_HOST:-localhost}"
PORT="${SIMPLEX_SSH_PORT:-2222}"
KEY_ARG=()
if [[ -n "${SIMPLEX_SSH_KEY:-}" ]]; then
    KEY_ARG=(-i "${SIMPLEX_SSH_KEY}")
elif [[ -f "${HOME}/.ssh/id_rsa" ]]; then
    KEY_ARG=(-i "${HOME}/.ssh/id_rsa")
fi

SSH_OPTS=(-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null "${KEY_ARG[@]}")

echo "[deploy] Stopping any running SimplexRT processes on ${HOST}:${PORT}..."
ssh "${SSH_OPTS[@]}" -p "${PORT}" "root@${HOST}" \
    "slay -f -s KILL simplex-ai simplex-telem simplex-gate simplex-plant 2>/dev/null || true; sleep 1; mkdir -p /data/simplexrt/bin /etc/system"

echo "[deploy] Uploading QNX 8.0 binaries, secpol.bin, and simplex_start.sh..."
scp "${SSH_OPTS[@]}" -P "${PORT}" \
    "${REPO_ROOT}/build/qnx/simplex-plant" \
    "${REPO_ROOT}/build/qnx/simplex-gate" \
    "${REPO_ROOT}/build/qnx/simplex-ai" \
    "${REPO_ROOT}/build/qnx/simplex-telem" \
    "${REPO_ROOT}/build/qnx/simplex-ctl" \
    "root@${HOST}:/data/simplexrt/bin/"

if [[ -f "${REPO_ROOT}/build/qnx/secpol.bin" ]]; then
    scp "${SSH_OPTS[@]}" -P "${PORT}" "${REPO_ROOT}/build/qnx/secpol.bin" "root@${HOST}:/etc/system/"
fi

scp "${SSH_OPTS[@]}" -P "${PORT}" "${REPO_ROOT}/image/simplex_start.sh" "root@${HOST}:/data/simplexrt/simplex_start.sh"

echo "[deploy] Starting SimplexRT on QNX 8.0..."
ssh "${SSH_OPTS[@]}" -p "${PORT}" "root@${HOST}" \
    "chmod 755 /data/simplexrt/bin/simplex-* /data/simplexrt/simplex_start.sh && /data/simplexrt/simplex_start.sh"
