# SimplexRT — Deterministic Physical AI Safety Envelope on QNX 8.0

**SimplexRT** is a formally grounded **Simplex + 2nd-Order Exponential Control Barrier Function (ECBF)** safety architecture built natively on the **QNX SDP 8.0** microkernel for 1 kHz collaborative robotics (ISO/TS 15066).

An untrusted neural policy (`simplex-ai`) runs sandboxed on **CPUs 1–3** (`SCHED_SPORADIC`, UID `2002`, `procmgr_ability()` + `secpol` + QNX HAM), moving a 2-DOF planar cobot arm >2x faster than a conservative controller. A hard real-time Safety Gate Resource Manager (`simplex-gate`) runs on isolated **CPU 0** at `SCHED_FIFO` priority **60** driven by a **1 kHz (`1 ms`) `SIGEV_PULSE`** timer, analytically projecting unsafe torques onto the ISO/TS 15066 safe half-space in `< 15 µs` and switching to a verified PD + Gravity-Compensation fallback in `< 50 µs` upon AI hangs, `NaN`/spike hallucinations, or `kill -9` crashes.

## Target Platform & Toolchain

* **QNX Version:** QNX Software Development Platform (**QNX SDP 8.0**)
* **Target Hardware / Emulator:** **QEMU `x86_64`** (4 vCPUs, 2 GB RAM, KVM or TCG — zero physical hardware required)
* **Toolchain:** `qcc -Vgcc_ntox86_64` (GNU Make, C11 / GNU11), `secpolcompile`, `mkqnximage`, `tracelogger`
* **Host Unit Tests:** Native `gcc -std=c11 -O2 -Wall -Wextra -Werror` on Linux/WSL2

## Quick Start

### 1. Run Host C11 Unit Tests (Zero Hardware)
```bash
make test
```
Verifies 2-DOF Euler-Lagrange RK4 dynamics, passive energy dissipation, ECBF safety invariant (`min_dist >= 0.22 m`), fallback convergence, 200 ms FSM hysteresis re-entry, and >1.8x neural policy speedup.

### 2. Optional: Train Fresh PyTorch Neural Policy Weights
```bash
python3 training/train_policy.py --samples 60000 --epochs 35
```
Exports `core/nn_weights.bin` (for QNX `/dev/shmem/simplex_weights`) and updates `core/nn_weights.h`.

### 3. Cross-Compile for QNX SDP 8.0 (`x86_64`) & Build QEMU Image
```bash
source ~/qnx800/qnxsdp-env.sh
make qnx
./image/build_image.sh
```

### 4. Boot QNX 8.0 on QEMU (4 vCPUs) & Deploy SimplexRT
```bash
./image/run_qemu.sh
```
In a second terminal, deploy and start SimplexRT on the running QNX 8.0 VM:
```bash
./image/deploy.sh
ssh -p 2222 root@localhost /data/simplexrt/bin/simplex-ctl status
```

### 5. Launch Live 60 FPS Cobot Dashboard
```bash
python3 bench/dashboard/ws_proxy.py --http-port 8080
```
Open `http://localhost:8080` to drag the virtual human hand into the workspace and trigger F2–F6 faults in real time.

### 6. Run the Automated 6-Fault Verification Matrix
```bash
python3 bench/run_fault_matrix.py
```

### 7. Capture Kernel Trace Proof (`tracelogger`)
```sh
# On QNX 8.0 target while triggering F5 (kill -9 + CPU 1-3 flood):
tracelogger -s 4 -f /tmp/simplex_f5.kev &
/data/simplexrt/bin/simplex-ctl fault f5-kill-flood
# Pull to host and inspect in VS Code QNX System Profiler:
scp -P 2222 root@localhost:/tmp/simplex_f5.kev bench/traces/
```

## Documentation & Judge Verification

* **[JUDGE.md](JUDGE.md)** — Direct file-to-line verification map for every QNX 8.0 API used.
* **[codelab/index.md](codelab/index.md)** — Step-by-step tutorial: *Building Deterministic Physical AI Guardrails on QNX 8.0*.
* **[LICENSE](LICENSE)** — MIT License.
