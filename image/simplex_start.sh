#!/bin/sh
# On-target QNX 8.0 startup script (/data/simplexrt/simplex_start.sh)
# Launches simplex-plant (CPU 0), simplex-gate (CPU 0),
# simplex-ai --supervisor (CPUs 1-3, UID 2002), and simplex-telem (CPUs 1-3).

set -e

BIN_DIR="/data/simplexrt/bin"
if [ ! -x "${BIN_DIR}/simplex-gate" ]; then
    BIN_DIR="/usr/bin"
fi
export PATH="${BIN_DIR}:${PATH}"

echo "[simplex_start] Stopping any previous SimplexRT instances..."
slay -f simplex-ai simplex-telem simplex-gate simplex-plant 2>/dev/null || true

# 1. Start QNX HAM if available; otherwise built-in simplex-ai --supervisor handles HA
if command -v ham >/dev/null 2>&1; then
    if ! pidin -p ham >/dev/null 2>&1; then
        echo "[simplex_start] Starting QNX HAM on CPUs 1-3..."
        on -C 1 ham &
        sleep 1
    fi
fi

# 2. Load sealed neural weights into /dev/shmem/simplex_weights if present
if [ -f /opt/simplexrt/nn_weights.bin ]; then
    cp /opt/simplexrt/nn_weights.bin /dev/shmem/simplex_weights
    chmod 0444 /dev/shmem/simplex_weights
fi

# 3. Start /dev/robot_hw plant simulator on CPU 0 (SCHED_FIFO 55)
echo "[simplex_start] Launching simplex-plant (/dev/robot_hw) on CPU 0..."
on -C 0 "${BIN_DIR}/simplex-plant" >/tmp/simplex-plant.log 2>&1 &
waitfor /dev/robot_hw 5

# 4. Start /dev/safety_gate 1 kHz RT loop on CPU 0 (SCHED_FIFO 60)
echo "[simplex_start] Launching simplex-gate (/dev/safety_gate) on CPU 0..."
on -C 0 "${BIN_DIR}/simplex-gate" >/tmp/simplex-gate.log 2>&1 &
waitfor /dev/safety_gate 5

# 5. Start sandboxed untrusted AI process under HA supervisor (pins itself to CPUs 1-3 via ThreadCtl)
echo "[simplex_start] Launching simplex-ai (--supervisor) on CPUs 1-3..."
"${BIN_DIR}/simplex-ai" --supervisor >/tmp/simplex-ai.log 2>&1 &

# 6. Start unprivileged telemetry streamer (pins itself to CPUs 1-3 via ThreadCtl)
echo "[simplex_start] Launching simplex-telem on CPUs 1-3..."
"${BIN_DIR}/simplex-telem" >/tmp/simplex-telem.log 2>&1 &

sleep 1
echo "[simplex_start] All SimplexRT processes running."
pidin -p simplex-plant -p simplex-gate -p simplex-ai -p simplex-telem -F "%a %b %N %p %H %c"
