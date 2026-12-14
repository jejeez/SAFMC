# Mesh Congestion Degradation Summary (2026-03-10)

## Root Cause (Short)

Mesh degradation happens when planner-related broadcast traffic starts and saturates airtime on the batman-adv mesh.  
The main contributors are:
- `bridge_node_udp` broadcasting odometry (`odom_max_freq=20`) and trajectory messages over UDP broadcast.
- AeroView bridge broadcast telemetry (`rate=5.0`).

Under this load, queueing and contention increase sharply, RTT rises into hundreds of milliseconds, and interactive SSH becomes laggy.

## What the Two Runs Show

- **`20260310_110510_congestion` (fresh start):** clear trigger pattern. Baseline RTT is low (~5.7 ms), then after planner start RTT jumps to ~350 ms and stays high.
- **`20260310_161308_congestion` (planner had run before):** baseline is already degraded (~422 ms RTT), so congestion existed before planner start in this run. This indicates leftover/high ongoing mesh load from prior planner session(s), not a clean baseline.

## Practical Interpretation

The planner+bridge traffic profile is enough to push the current mesh into a congested state; once congested, SSH latency is a direct symptom of the same queueing/airtime contention.
