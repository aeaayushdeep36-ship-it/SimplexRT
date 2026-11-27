# SimplexRT 6-Fault Verification Report (6/6 PASS)

| ID | Scenario | Result | Key Metrics |
|---|---|---|---|
| F1 | Nominal Fast Tracking | **PASS** | `missed_ticks=0, p99_jitter_us=270.0, nominal_seen=True` |
| F2 | Human Hand Intrusion (ECBF Shield) | **PASS** | `shield_engaged=True, min_dist_m=0.4353, max_exec_us=49.27` |
| F3 | AI Hallucination / NaN Torque Spike | **PASS** | `fallback_engaged=True, switch_latency_us=1.04, torques_bounded=True` |
| F4 | AI Infinite-Loop Hang + HAM Recovery | **PASS** | `fallback_engaged=True, ai_respawns_delta=1, reentered_nominal=True` |
| F5 | kill -9 + CPU 1-3 Starvation Flood | **PASS** | `missed_ticks=0, fallback_engaged=True, ai_respawns_delta=1` |
| F6 | Hostile Security Escape (EACCES + EPERM) | **PASS** | `sec_denials=2` |
