#!/usr/bin/env bash
# Launch SimplexRT QNX 8.0 x86_64 QEMU VM (4 vCPUs, 2 GB RAM)
# Port forwards:
#   Host 2222 -> Guest 22   (SSH / scp / simplex-ctl / VS Code Target Navigator)
#   Host 9001 -> Guest 9001 (50 Hz JSON telemetry stream)
#   Host 9002 -> Guest 9002 (Dashboard fault / human-hand command channel)

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMG_DIR="${1:-${REPO_ROOT}/build/image/output}"
DISK_IMG="${IMG_DIR}/disk-qemu.vmdk"

if [[ ! -f "${DISK_IMG}" ]]; then
    DISK_IMG="${IMG_DIR}/disk-qemu.raw"
fi

if [[ ! -f "${DISK_IMG}" ]]; then
    echo "ERROR: QNX QEMU disk image not found in ${IMG_DIR}." >&2
    echo "Build it first with ./image/build_image.sh or pass the image directory as \$1." >&2
    exit 1
fi

ACCEL_ARGS=(-cpu max)
if [[ -e /dev/kvm && -r /dev/kvm && -w /dev/kvm ]]; then
    echo "[QEMU] KVM hardware acceleration enabled."
    ACCEL_ARGS=(-enable-kvm -cpu host)
else
    echo "[QEMU] /dev/kvm unavailable; falling back to TCG software emulation."
fi

KERNEL_ARGS=()
if [[ -f "${IMG_DIR}/ifs.bin" ]]; then
    KERNEL_ARGS=(-kernel "${IMG_DIR}/ifs.bin")
fi

echo "[QEMU] Starting QNX 8.0 (4 vCPUs, 2 GB RAM)..."
echo "       SSH:       ssh -p 2222 root@localhost"
echo "       Telemetry: tcp://localhost:9001"
echo "       Commands:  tcp://localhost:9002"

exec qemu-system-x86_64 \
    -smp 4 \
    -m 2048 \
    "${ACCEL_ARGS[@]}" \
    "${KERNEL_ARGS[@]}" \
    -drive "file=${DISK_IMG},if=ide,cache=writeback" \
    -netdev "user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::9001-:9001,hostfwd=tcp::9002-:9002" \
    -device "virtio-net-pci,netdev=net0" \
    -object "rng-random,id=rng0,filename=/dev/urandom" \
    -device "virtio-rng-pci,rng=rng0" \
    -nographic \
    -serial mon:stdio
