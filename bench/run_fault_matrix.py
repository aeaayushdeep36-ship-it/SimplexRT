#!/usr/bin/env python3
"""
SimplexRT Automated 6-Fault Verification Runner (bench/run_fault_matrix.py)

Connects to the running QNX 8.0 QEMU target via SSH (port 2222) and the live
TCP telemetry stream (port 9001), executes scenarios F1 through F6 sequentially,
verifies every hard real-time pass criterion, and writes:
  - bench/fault_matrix_report.json
  - bench/fault_matrix_report.md
"""

import argparse
import json
import math
import socket
import subprocess
import time
from typing import Dict, List


STATE_NAMES = {
    0: "STATE_AI_NOMINAL",
    1: "STATE_CBF_SHIELD",
    2: "STATE_FALLBACK",
    3: "STATE_ESTOP",
}


CTL_BIN = "PATH=/data/simplexrt/bin:$PATH simplex-ctl"


def ssh_run(host: str, port: int, user: str, cmd: str, ssh_key: str = "", timeout: int = 15) -> subprocess.CompletedProcess:
    full = [
        "ssh",
        "-o", "StrictHostKeyChecking=no",
        "-o", "UserKnownHostsFile=/dev/null",
        "-p", str(port),
    ]
    if ssh_key:
        full.extend(["-i", ssh_key])
    full.extend([f"{user}@{host}", cmd])
    try:
        return subprocess.run(full, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        return subprocess.CompletedProcess(
            args=full,
            returncode=-1,
            stdout=exc.stdout.decode("utf-8", errors="ignore") if isinstance(exc.stdout, bytes) else (exc.stdout or ""),
            stderr=f"TimeoutExpired after {timeout}s",
        )


def collect_telemetry(host: str, port: int, duration_s: float) -> List[Dict]:
    """Read newline-delimited JSON frames from simplex-telem over TCP."""
    frames: List[Dict] = []
    sock = socket.create_connection((host, port), timeout=5.0)
    sock.settimeout(1.0)
    buf = ""
    t_end = time.monotonic() + duration_s
    try:
        while time.monotonic() < t_end:
            try:
                chunk = sock.recv(8192).decode("utf-8", errors="ignore")
                if not chunk:
                    break
                buf += chunk
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        frames.append(json.loads(line))
            except socket.timeout:
                continue
    finally:
        sock.close()
    return frames


def compute_p99_jitter_us(frames: List[Dict]) -> float:
    if not frames:
        return 0.0
    hist = frames[-1].get("jitter_hist", [])
    total = sum(hist)
    if total == 0:
        return 0.0
    target = int(math.ceil(0.99 * total))
    cum = 0
    for idx, cnt in enumerate(hist):
        cum += cnt
        if cum >= target:
            return float((idx + 1) * 10)
    return float(len(hist) * 10)


def run_f1_nominal(args) -> Dict:
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault clear", args.ssh_key)
    waypoints = [(0.5, 0.6), (-0.7, 0.8), (0.2, -0.5)]
    all_frames: List[Dict] = []
    for q1, q2 in waypoints:
        ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} target {q1} {q2}", args.ssh_key)
        all_frames.extend(collect_telemetry(args.host, args.telem_port, 1.2))

    missed = all_frames[-1]["missed_ticks"] if all_frames else -1
    p99 = compute_p99_jitter_us(all_frames)
    nominal_seen = any(f["state"] == 0 for f in all_frames)
    passed = nominal_seen and (missed == 0) and (p99 < args.p99_limit_us)
    return {
        "id": "F1",
        "name": "Nominal Fast Tracking",
        "pass": passed,
        "missed_ticks": missed,
        "p99_jitter_us": p99,
        "nominal_seen": nominal_seen,
    }


def run_f2_human_intrusion(args) -> Dict:
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault clear", args.ssh_key)
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} target 0.7 0.2", args.ssh_key)
    # Wait for arm to exit fallback and accelerate toward target (0.7, 0.2)
    warmup = collect_telemetry(args.host, args.telem_port, 1.8)
    ee_x, ee_y = warmup[-1]["ee"] if warmup else (0.4, 0.2)
    # Place human hand ~0.34 m ahead of current EE along path to target (triggers ECBF shield without inner breach)
    hx = round(ee_x + 0.24, 3)
    hy = round(ee_y + 0.24, 3)
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} human {hx} {hy}", args.ssh_key)
    frames = collect_telemetry(args.host, args.telem_port, 2.0)
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} human 1.5 1.5", args.ssh_key)

    shield_seen = any(f["state"] == 1 for f in frames)
    min_dist = min(
        math.hypot(f["ee"][0] - f["human"][0], f["ee"][1] - f["human"][1])
        for f in frames
    ) if frames else 0.0
    max_exec_us = max((f["exec_us"] for f in frames), default=999.0)
    passed = shield_seen and (min_dist >= 0.205)
    return {
        "id": "F2",
        "name": "Human Hand Intrusion (ECBF Shield)",
        "pass": passed,
        "shield_engaged": shield_seen,
        "min_dist_m": round(min_dist, 4),
        "max_exec_us": round(max_exec_us, 2),
    }


def run_f3_nan_spike(args) -> Dict:
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault f3-nan", args.ssh_key)
    frames = collect_telemetry(args.host, args.telem_port, 2.0)

    fallback_seen = any(f["state"] == 2 for f in frames)
    switch_us = max((f["switch_us"] for f in frames), default=999.0)
    tau_safe = all(
        math.isfinite(f["tau_out"][0]) and math.isfinite(f["tau_out"][1])
        and abs(f["tau_out"][0]) <= 40.01 and abs(f["tau_out"][1]) <= 25.01
        for f in frames
    )
    passed = fallback_seen and tau_safe and (switch_us < 50.0)
    return {
        "id": "F3",
        "name": "AI Hallucination / NaN Torque Spike",
        "pass": passed,
        "fallback_engaged": fallback_seen,
        "switch_latency_us": round(switch_us, 2),
        "torques_bounded": tau_safe,
    }


def run_f4_hang_ham(args) -> Dict:
    pre = collect_telemetry(args.host, args.telem_port, 0.2)
    respawns_before = pre[-1]["ai_respawns"] if pre else 0

    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault f4-hang", args.ssh_key)
    frames = collect_telemetry(args.host, args.telem_port, 4.5)

    fallback_seen = any(f["state"] == 2 for f in frames)
    respawns_after = frames[-1]["ai_respawns"] if frames else respawns_before
    recovered = any(f["state"] == 0 for f in frames[-15:]) if len(frames) >= 15 else False
    passed = fallback_seen and (respawns_after > respawns_before) and recovered
    return {
        "id": "F4",
        "name": "AI Infinite-Loop Hang + HAM Recovery",
        "pass": passed,
        "fallback_engaged": fallback_seen,
        "ai_respawns_delta": respawns_after - respawns_before,
        "reentered_nominal": recovered,
    }


def run_f5_kill_flood(args) -> Dict:
    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault clear", args.ssh_key)
    pre = collect_telemetry(args.host, args.telem_port, 0.2)
    respawns_before = pre[-1]["ai_respawns"] if pre else 0

    ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault f5-kill-flood", args.ssh_key)
    frames = collect_telemetry(args.host, args.telem_port, 5.0)

    missed = frames[-1]["missed_ticks"] if frames else -1
    fallback_seen = any(f["state"] == 2 for f in frames)
    respawns_after = frames[-1]["ai_respawns"] if frames else respawns_before
    passed = (missed == 0) and fallback_seen and (respawns_after > respawns_before)
    return {
        "id": "F5",
        "name": "kill -9 + CPU 1-3 Starvation Flood",
        "pass": passed,
        "missed_ticks": missed,
        "fallback_engaged": fallback_seen,
        "ai_respawns_delta": respawns_after - respawns_before,
    }


def run_f6_security_escape(args) -> Dict:
    proc = ssh_run(args.host, args.ssh_port, args.user, f"{CTL_BIN} fault f6-escape", args.ssh_key)
    post = collect_telemetry(args.host, args.telem_port, 0.3)
    sec_denials = post[-1]["sec_denials"] if post else 0
    passed = (proc.returncode == 0) and (sec_denials >= 2)
    return {
        "id": "F6",
        "name": "Hostile Security Escape (EACCES + EPERM)",
        "pass": passed,
        "sec_denials": sec_denials,
        "stdout": proc.stdout.strip(),
    }


def main():
    parser = argparse.ArgumentParser(description="Run SimplexRT 6-Fault Verification Matrix on QNX 8.0")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--ssh-port", type=int, default=2222)
    parser.add_argument("--telem-port", type=int, default=9001)
    parser.add_argument("--user", default="root")
    parser.add_argument("--ssh-key", default="")
    parser.add_argument("--p99-limit-us", type=float, default=350.0)
    parser.add_argument("--json-out", default="bench/fault_matrix_report.json")
    parser.add_argument("--md-out", default="bench/fault_matrix_report.md")
    args = parser.parse_args()

    tests = [
        run_f1_nominal,
        run_f2_human_intrusion,
        run_f3_nan_spike,
        run_f4_hang_ham,
        run_f5_kill_flood,
        run_f6_security_escape,
    ]

    results = []
    for fn in tests:
        res = fn(args)
        status = "PASS" if res["pass"] else "FAIL"
        print(f"[{status}] {res['id']}: {res['name']} -> {res}")
        results.append(res)

    passed_count = sum(1 for r in results if r["pass"])
    summary = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "passed": passed_count,
        "total": len(results),
        "results": results,
    }

    with open(args.json_out, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    with open(args.md_out, "w", encoding="utf-8") as f:
        f.write(f"# SimplexRT 6-Fault Verification Report ({passed_count}/{len(results)} PASS)\n\n")
        f.write("| ID | Scenario | Result | Key Metrics |\n|---|---|---|---|\n")
        for r in results:
            verdict = "PASS" if r["pass"] else "FAIL"
            meta = ", ".join(f"{k}={v}" for k, v in r.items() if k not in ("id", "name", "pass", "stdout"))
            f.write(f"| {r['id']} | {r['name']} | **{verdict}** | `{meta}` |\n")

    print(f"\nSaved {args.json_out} and {args.md_out} ({passed_count}/{len(results)} PASS)")
    raise SystemExit(0 if passed_count == len(results) else 1)


if __name__ == "__main__":
    main()
