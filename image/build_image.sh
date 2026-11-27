#!/usr/bin/env bash
# SimplexRT QNX 8.0 QEMU x86_64 Image Builder
# Prerequisites:
#   source ~/qnx800/qnxsdp-env.sh
#   make qnx

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${REPO_ROOT}/build/image"
OVERLAY_DIR="${OUT_DIR}/overlay"

if [[ -z "${QNX_TARGET:-}" ]]; then
    echo "ERROR: QNX_TARGET is not set. Run: source ~/qnx800/qnxsdp-env.sh" >&2
    exit 1
fi

echo "[1/4] Cross-compiling SimplexRT binaries for QNX 8.0 (x86_64)..."
make -C "${REPO_ROOT}" qnx

echo "[2/4] Compiling QNX Security Policy (secpol/simplex.pol)..."
if command -v secpolcompile >/dev/null 2>&1; then
    secpolcompile -o "${REPO_ROOT}/build/qnx/secpol.bin" "${REPO_ROOT}/secpol/simplex.pol" || \
        echo "WARN: secpolcompile returned non-zero; POSIX DAC + procmgr_ability() remain active."
fi

echo "[3/4] Staging overlay filesystem (${OVERLAY_DIR})..."
rm -rf "${OVERLAY_DIR}"
mkdir -p "${OVERLAY_DIR}/usr/bin" \
         "${OVERLAY_DIR}/etc/rc.d" \
         "${OVERLAY_DIR}/etc/system" \
         "${OVERLAY_DIR}/opt/simplexrt"

cp "${REPO_ROOT}/build/qnx/simplex-plant" "${OVERLAY_DIR}/usr/bin/"
cp "${REPO_ROOT}/build/qnx/simplex-gate"  "${OVERLAY_DIR}/usr/bin/"
cp "${REPO_ROOT}/build/qnx/simplex-ai"    "${OVERLAY_DIR}/usr/bin/"
cp "${REPO_ROOT}/build/qnx/simplex-telem" "${OVERLAY_DIR}/usr/bin/"
cp "${REPO_ROOT}/build/qnx/simplex-ctl"   "${OVERLAY_DIR}/usr/bin/"
chmod 755 "${OVERLAY_DIR}/usr/bin/simplex-"*

cp "${REPO_ROOT}/image/simplex_start.sh"  "${OVERLAY_DIR}/etc/rc.d/simplex_start.sh"
chmod 755 "${OVERLAY_DIR}/etc/rc.d/simplex_start.sh"

if [[ -f "${REPO_ROOT}/build/qnx/secpol.bin" ]]; then
    cp "${REPO_ROOT}/build/qnx/secpol.bin" "${OVERLAY_DIR}/etc/system/secpol.bin"
fi
if [[ -f "${REPO_ROOT}/core/nn_weights.bin" ]]; then
    cp "${REPO_ROOT}/core/nn_weights.bin" "${OVERLAY_DIR}/opt/simplexrt/nn_weights.bin"
fi

echo "[4/4] Building QNX 8.0 QEMU x86_64 image via mkqnximage..."
mkdir -p "${OUT_DIR}"
pushd "${OUT_DIR}" >/dev/null

# Uses instrumented kernel (procnto-smp-instr) for tracelogger support
mkqnximage \
    --force \
    --type=qemu \
    --arch=x86_64 \
    --cpu=4 \
    --ram=2G \
    --noprompt \
    --build \
    --ssh-ident="${HOME}/.ssh/id_rsa.pub"

popd >/dev/null

echo "[DONE] QNX 8.0 QEMU image built in ${OUT_DIR}"
echo "Launch with: ./image/run_qemu.sh"
