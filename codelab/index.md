# Building Deterministic Physical AI Guardrails on QNX 8.0

**Duration:** ~35 minutes  
**Level:** Intermediate Systems / Real-Time Robotics  
**Prerequisites:** QNX SDP 8.0 (`qcc`, `mkqnximage`), QEMU (`qemu-system-x86_64`), Python 3, VS Code with QNX Toolkit

---

## 1. Why Physical AI Fails on General-Purpose OSes (and Why QNX 8.0 Solves It)

Deploying neural network controllers onto physical robots ("Physical AI") introduces a fundamental tension:

* **Neural inference is stochastic:** Latency spikes unpredictably, out-of-distribution inputs can produce `NaN` or extreme torque spikes, and ML runtimes can hang or crash.
* **Collaborative robots (ISO/TS 15066) require hard 1 kHz determinism:** A 1,000 Hz motor control loop cannot miss deadlines or accept unverified torques when a human hand enters the workspace.

On a monolithic general-purpose OS, an AI memory leak, scheduling storm, or kernel contention can starve the control loop. **QNX 8.0's microkernel** solves this natively through:

1. **Strict CPU Partitioning (`_NTO_TCTL_RUNMASK`):** Pin the 1 kHz Safety Gate and Plant simulator to isolated **CPU 0**; confine untrusted AI and telemetry to **CPUs 1–3**.
2. **Preemptive Priority Scheduling (`SCHED_FIFO` vs. `SCHED_SPORADIC`):** Run `simplex-gate` at `SCHED_FIFO` priority **60** while throttling `simplex-ai` to `SCHED_SPORADIC` (high **15**, low **8**, 15 ms budget per 50 ms).
3. **Zero-Trust Microkernel Isolation:** Combine POSIX DAC (`0660`), `procmgr_ability()` lockdown, and QNX Security Policy (`secpol`) so `simplex-ai` can *never* open `/dev/robot_hw` or raise its priority.
4. **High Availability Manager (HAM):** Automatically detect hung or killed AI processes and respawn them while the Safety Gate holds the robot in a formally verified PD + Gravity-Compensation fallback.

```text
+----------------------------------+      devctl(DCMD_GATE_PROPOSE_AI)      +-------------------------------+
| simplex-ai (CPUs 1-3, UID 2002)  | -------------------------------------> | simplex-gate (/dev/safety_gate)|
| SCHED_SPORADIC (15/8) + HAM      | <----- devctl(DCMD_GATE_GET_STATE) --- |  - Rx Thread (prio 20, CPU1-3)|
+----------------------------------+                                        |  - Seqlock Mailbox (lock-free)|
                                                                            |  - RT Thread (prio 60, CPU 0) |
                                                                            |    1 kHz SIGEV_PULSE + ECBF   |
                                                                            +---------------+---------------+
                                                                                            | devctl(SET_TORQUE)
                                                                                            v
+----------------------------------+   read-only mmap (/dev/shmem)          +-------------------------------+
| simplex-telem (CPUs 1-3, prio 10)| <------------------------------------- | simplex-plant (/dev/robot_hw) |
| 50 Hz JSON -> Host Dashboard     |                                        | CPU 0, prio 55, 5ms Watchdog  |
+----------------------------------+                                        +-------------------------------+
```

---

## 2. Booting QNX 8.0 on QEMU (4 vCPUs) with `qcc`

First, verify the portable zero-`malloc` C11 physics and Control Barrier Function math on your host machine:

```bash
make test
```

Expected output:
```text
=== SimplexRT Core C11 Unit Tests ===
PASS: FK end-effector at q=[0,0]
PASS: RK4 mechanical energy monotonically dissipates under passive damping
PASS: ECBF shield activates and preserves ISO/TS 15066 separation radius
PASS: FSM holds FALLBACK prior to 200 ms hysteresis completion
PASS: Neural policy settles > 1.8x faster than fallback controller
=== ALL CORE TESTS PASSED ===
```

Next, source QNX SDP 8.0, cross-compile all 5 native QNX binaries, build the QEMU image (with the instrumented kernel `procnto-smp-instr` for `tracelogger`), and boot:

```bash
source ~/qnx800/qnxsdp-env.sh
./image/build_image.sh
./image/run_qemu.sh
```

> **Troubleshooting:** If `/dev/kvm` is unavailable (e.g., nested VM or WSL2 without nested virtualization), `run_qemu.sh` automatically falls back to TCG software emulation. Expect higher baseline jitter under TCG; use `--p99-limit-us 500` when running `bench/run_fault_matrix.py` without KVM.

---

## 3. Writing a 1 kHz Hard Real-Time Resource Manager (`/dev/safety_gate`)

In `qnx/gate/gate_resmgr.c`, the control thread locks all memory pages (`mlockall(MCL_CURRENT | MCL_FUTURE)`), pins itself to **CPU 0**, sets `SCHED_FIFO` priority **60**, and arms a `CLOCK_MONOTONIC` timer delivering a `SIGEV_PULSE` every `1,000,000 ns` (`1 kHz`):

```c
int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);

struct sigevent ev;
SIGEV_PULSE_INIT(&ev, coid, 60, PULSE_CODE_TICK_1KHZ, 0);

timer_t tid;
timer_create(CLOCK_MONOTONIC, &ev, &tid);
```

On every `MsgReceivePulse()`, we timestamp the exact cycle count with `ClockCycles()` (x86_64 TSC), compute loop period and execution time in microseconds via `SYSPAGE_ENTRY(qtime)->cycles_per_sec`, run the 2nd-order ECBF projection (`core/cbf_filter.c`), and send the verified torque to `/dev/robot_hw`. Zero `malloc()`, zero `printf()`, and zero blocking I/O ever execute inside this loop.

---

## 4. Avoiding the #1 QNX IPC Trap (Inverted `MsgSend` + Lock-Free Seqlocks)

A classic QNX real-time mistake is having the high-priority controller call synchronous `MsgSend()` *to* an untrusted AI server. If the AI hangs in an infinite loop on a channel with `_NTO_CHF_UNBLOCK`, even `TimerTimeout()` cannot unblock the controller until the hung AI handles `_PULSE_CODE_UNBLOCK`—wedging the 1 kHz loop.

**SimplexRT inverts the IPC direction:**
1. `simplex-ai` is the **client** pushing torque proposals via `devctl(fd_gate, DCMD_GATE_PROPOSE_AI, &cmd)`.
2. A lower-priority Receiver Thread (prio 20, CPUs 1–3) on a `_NTO_CHF_FIXED_PRIORITY` channel stamps `ClockCycles()` and writes the proposal into an internal **lock-free seqlock mailbox**.
3. The prio-60 RT thread reads the mailbox non-blockingly with `atomic_load_explicit(..., memory_order_acquire)` and checks `(t_start - rx_cycles) <= 5 ms`. It *never* blocks on a mutex held by the AI or receiver thread.

---

## 5. Sandboxing Untrusted AI (`SCHED_SPORADIC`, `procmgr_ability()`, `secpol`, HAM)

In `qnx/ai/ai_planner.c`, startup follows a strict 5-step lockdown sequence:

1. **Pin to CPUs 1–3:** `ThreadCtl(_NTO_TCTL_RUNMASK, (void *)0x0E)`
2. **CPU Budget Throttling:** `SchedSet(0, 0, SCHED_SPORADIC, &sp)` (high 15, low 8, 15 ms budget / 50 ms period)
3. **Attach to QNX HAM:** `ham_attach_self("simplex_ai", 100000000ULL, 3, 2, 0)` with `CONDHBEATMISSEDHIGH` and `CONDDEATH` restart actions. Heartbeats (`ham_heartbeat()`) are sent *only* after a real inference cycle completes.
4. **Drop Kernel Abilities & UID:** `procmgr_ability()` denies and locks `PROCMGR_AID_PRIORITY`, `PROCMGR_AID_PATHSPACE`, `PROCMGR_AID_MEM_LOCK`, `PROCMGR_AID_SPAWN`, and `PROCMGR_AID_RSRCDBMGR`, followed by `setgid(2002); setuid(2002);`.
5. **Defense-in-Depth `secpol`:** `secpol/simplex.pol` restricts `/dev/robot_hw` exclusively to `gate_t`.

Test the lockdown live on QNX:
```sh
/usr/bin/simplex-ctl fault f6-escape
```
Expected output:
```text
[F6-ESCAPE] open(/dev/robot_hw, O_RDWR) DENIED as expected (errno=13: Permission denied)
[F6-ESCAPE] SchedSet(SCHED_FIFO, 60) DENIED as expected (errno=1: Operation not permitted)
{"test":"F6","denials":2,"pass":true}
```

---

## 6. Verifying Zero Missed Deadlines Under `kill -9` + CPU Flood (`tracelogger`)

Start all services on the QNX 8.0 target and launch the live host dashboard:

```sh
# On QNX 8.0 target:
/etc/rc.d/simplex_start.sh
```

```bash
# On host:
python3 bench/dashboard/ws_proxy.py --http-port 8080
python3 bench/run_fault_matrix.py
```

To capture a kernel-level trace proving CPU 0 isolation during **F5 (`kill -9` + 3 busy-spin CPU hogs on CPUs 1–3)**:

```sh
# On QNX 8.0 target:
tracelogger -s 10 -f /tmp/simplex_f5.kev &
/usr/bin/simplex-ctl fault f5-kill-flood
```

Pull `/tmp/simplex_f5.kev` to your host via `scp -P 2222 root@localhost:/tmp/simplex_f5.kev .` and open it in **VS Code → QNX System Profiler**:
* **CPU 0 timeline:** Shows `simplex-gate` waking on its `SIGEV_PULSE` every 1.000 ms with zero preemption and `missed_ticks == 0`.
* **CPUs 1–3 timelines:** Saturated at 100% by the spin hogs while `ham` respawns `simplex-ai` and `simplex-gate` completes the 200 ms hysteresis re-entry back to `STATE_AI_NOMINAL`.
