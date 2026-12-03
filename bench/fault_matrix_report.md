# SimplexRT 6-Fault Verification Report (5/6 PASS)

| ID | Scenario | Result | Key Metrics |
|---|---|---|---|
| F1 | Nominal Fast Tracking | **PASS** | `missed_ticks=0, p99_jitter_us=160.0, nominal_seen=True` |
| F2 | Human Hand Intrusion (ECBF Shield) | **PASS** | `shield_engaged=True, min_dist_m=0.4341, max_exec_us=44.53` |
| F3 | AI Hallucination / NaN Torque Spike | **PASS** | `fallback_engaged=True, switch_latency_us=1.25, torques_bounded=True` |
| F4 | AI Infinite-Loop Hang + HAM Recovery | **PASS** | `fallback_engaged=True, ai_respawns_delta=1, reentered_nominal=True` |
| F5 | kill -9 + CPU 1-3 Starvation Flood | **FAIL** | `missed_ticks=3, fallback_engaged=True, ai_respawns_delta=1` |
| F6 | Hostile Security Escape (EACCES + EPERM) | **PASS** | `sec_denials=4` |
