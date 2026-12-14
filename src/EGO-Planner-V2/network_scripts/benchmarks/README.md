# Mesh Network Benchmark Suite

Comprehensive benchmarking tools for the EGO-Planner-V2 batman-adv mesh network.
Measures baseline performance, throughput, jitter, broadcast efficiency, and congestion under planner load.

---

## Table of Contents

1. [Prerequisites](#prerequisites)
2. [Quick Start](#quick-start)
3. [Test Overview](#test-overview)
4. [Health Thresholds](#health-thresholds)
5. [Individual Test Instructions](#individual-test-instructions)
6. [Congestion Testing (Tests 09–11)](#congestion-testing-tests-0911)
7. [Interpreting Results](#interpreting-results)
8. [Configuration](#configuration)
9. [Batman-adv Tuning](#batman-adv-tuning)
10. [Troubleshooting](#troubleshooting)
11. [Known Limitations](#known-limitations)
12. [Directory Structure](#directory-structure)

---

## Prerequisites

### On GCS

```bash
sudo apt install -y iperf3 jq bc socat python3 python3-matplotlib
pip3 install rich   # optional: for live dashboard
```

### On Drones

```bash
ssh swarm@192.168.200.1 "sudo apt install -y iperf3 socat"
ssh swarm@192.168.200.2 "sudo apt install -y iperf3 socat"
ssh swarm@192.168.200.3 "sudo apt install -y iperf3 socat"
```

### Network Requirements

- Mesh network active: `ping 192.168.200.1`
- batman-adv loaded: `lsmod | grep batman`
- bat0 interface up: `ip link show bat0`

### Pre-Flight Check

```bash
cd /home/swarm/EGO-Planner-V2/network_scripts/benchmarks

# Verify dependencies
source lib/benchmark_common.sh
check_dependencies

# Verify drone connectivity
check_all_drones
```

---

## Quick Start

```bash
cd /home/swarm/EGO-Planner-V2/network_scripts/benchmarks

# Full benchmark suite (~15-20 minutes)
./run_all_benchmarks.sh

# Quick mode (~5 minutes)
./run_all_benchmarks.sh --quick

# Skip specific tests
./run_all_benchmarks.sh --skip 2,3

# Run a single test
./tests/01_connectivity.sh --json results/connectivity.json
```

Results are saved to `results/<timestamp>/` with a markdown summary report.

---

## Test Overview

| # | Script | Duration | What it Measures |
|---|--------|----------|------------------|
| 01 | `01_connectivity.sh` | ~30s | Ping RTT and packet loss |
| 02 | `02_throughput_tcp.sh` | ~60s | TCP throughput (upload/download) |
| 03 | `03_throughput_udp.sh` | ~120s | UDP throughput at various bandwidths |
| 04 | `04_jitter.sh` | ~60s | Latency variation over time |
| 05 | `05_broadcast.sh` | ~30s | UDP broadcast delivery rate |
| 06 | `06_batman_health.sh` | ~5s | Batman-adv TQ, neighbors, routing |
| 07 | `07_concurrent_load.sh` | ~30s | Multi-drone simultaneous traffic |
| 08 | `08_application_test.py` | ~30s | swarm_bridge message simulation |
| 09 | `09_congestion_monitor.py` | Variable | Continuous metrics sampling |
| 10 | `10_congestion_test.sh` | ~2–3 min | Full congestion test workflow |
| 11 | `11_congestion_report.py` | ~10s | Generate reports from monitor data |

---

## Health Thresholds

| Metric | Healthy | Degraded | Critical |
|--------|---------|----------|----------|
| RTT | < 5ms | 5–20ms | > 20ms |
| Packet Loss | 0% | 0–1% | > 1% |
| UDP Throughput | > 10 Mbps | 5–10 Mbps | < 5 Mbps |
| Jitter | < 2ms | 2–10ms | > 10ms |
| Broadcast Delivery | > 99% | 95–99% | < 95% |
| Batman TQ | > 200 | 150–200 | < 150 |

---

## Individual Test Instructions

### Test 01: Connectivity & Latency

Measures basic ping RTT and packet loss to each drone.

```bash
# Basic run
./tests/01_connectivity.sh

# With JSON output
./tests/01_connectivity.sh --json results/connectivity.json

# Test specific drone only
./tests/01_connectivity.sh --target "Drone 0"

# Custom ping count
./tests/01_connectivity.sh --count 100 --verbose
```

**Expected output:**
```
[HEALTHY] RTT: 2.5ms (min: 1.2, max: 5.3, mdev: 0.8)
          Loss: 0%
```

---

### Test 02: TCP Throughput

Measures TCP throughput using iperf3 (upload and download). Requires iperf3 on both GCS and drones.

```bash
./tests/02_throughput_tcp.sh
./tests/02_throughput_tcp.sh --json results/tcp.json --duration 20
./tests/02_throughput_tcp.sh --target "Drone 1"
```

Starts iperf3 server on drone, runs client from GCS for upload then download. Reports throughput in Mbps.

---

### Test 03: UDP Throughput

Tests UDP throughput at multiple bandwidth levels (1M, 5M, 10M, 20M, 50M) to find the saturation point.

```bash
./tests/03_throughput_udp.sh
./tests/03_throughput_udp.sh --json results/udp.json --duration 15
```

Reports achieved throughput, packet loss %, jitter, and saturation bandwidth.

---

### Test 04: Jitter Measurement

Measures latency variation over time — critical for real-time control.

```bash
# 500 samples at 100Hz
./tests/04_jitter.sh

# Quick test
./tests/04_jitter.sh --samples 100

# Custom interval with JSON output
./tests/04_jitter.sh --samples 200 --interval 0.02 --json results/jitter.json
```

Reports mean latency, standard deviation, P95/P99 percentiles, and jitter.

---

### Test 05: Broadcast Efficiency

Tests UDP broadcast delivery to all drones simultaneously. Requires socat on all drones.

```bash
# 1000 packets at 100Hz
./tests/05_broadcast.sh

# Quick test
./tests/05_broadcast.sh --packets 200

./tests/05_broadcast.sh --json results/broadcast.json --verbose
```

Reports delivery rate, duplicates, and sequence gaps per drone.

---

### Test 06: Batman-adv Health

Checks batman-adv mesh health: TQ values, neighbors, routing table.

```bash
./tests/06_batman_health.sh
./tests/06_batman_health.sh --json results/batman.json --verbose
```

TQ (Transmission Quality) ranges 0–255 (255 = perfect). TQ > 200 is healthy.

---

### Test 07: Concurrent Multi-Drone Load

Simulates realistic swarm traffic with all drones transmitting simultaneously at 70Hz (~200 bytes/message).

```bash
./tests/07_concurrent_load.sh
./tests/07_concurrent_load.sh --duration 30 --json results/concurrent.json
```

---

### Test 08: Application-Level Test

Simulates actual swarm_bridge message format; measures delivery rate and end-to-end latency.

```bash
python3 ./tests/08_application_test.py

python3 ./tests/08_application_test.py \
    --duration 60 --odom-hz 50 --json results/application.json
```

---

## Congestion Testing (Tests 09–11)

These tests measure network degradation when EGO-Planner is actively running on the drones.

### How It Works

`10_congestion_test.sh` runs a three-phase test:

1. **Baseline** — network metrics sampled with no planners running
2. **Transition** — planners started; network settles under load
3. **Loaded** — network metrics sampled under full planner load

The continuous monitor (`09_congestion_monitor.py`) runs throughout all three phases, writing samples to a JSONL file. `10_congestion_test.sh` drives live phase changes through a shared phase-state file so monitor samples are labeled correctly as baseline/transition/loaded. The congestion workflow also supports target-drone filtering and diagnostics snapshots per phase. After the test, `11_congestion_report.py` compares baseline vs loaded and generates graphs.

---

### Step-by-Step: Running the Congestion Test

#### Step 0: Ensure mesh is active

```bash
ping 192.168.200.1   # Drone 0
ping 192.168.200.2   # Drone 1
ping 192.168.200.3   # Drone 2
```

#### Step 1: Start FAST-LIO on each drone

The planner requires odometry from FAST-LIO. Without it, the planner will stay in
"Waiting for odom, target" indefinitely. Start LIO **before** running the congestion test.

```bash
# Open separate terminals for each drone (or run in background)
ssh swarm@192.168.200.1 "~/aeromaze/utils/super_setup/lio.sh"
ssh swarm@192.168.200.2 "~/aeromaze/utils/super_setup/lio.sh"
ssh swarm@192.168.200.3 "~/aeromaze/utils/super_setup/lio.sh"

# Wait ~10 seconds for LIO to initialize, then verify
ssh swarm@192.168.200.1 "pgrep -f fast_lio && echo 'LIO running'"
```

#### Step 2: Run the congestion test

```bash
cd /home/swarm/EGO-Planner-V2/network_scripts/benchmarks

# Quick test — 10s per phase (good for verifying the setup works)
./tests/10_congestion_test.sh --quick

# Standard test — 60s baseline, 30s transition, 120s loaded
./tests/10_congestion_test.sh --baseline-duration 60 --loaded-duration 120

# With live terminal dashboard
./tests/10_congestion_test.sh --quick --live

# If planners are already running (skip automatic planner control)
./tests/10_congestion_test.sh --skip-start-planners --baseline-duration 30 --loaded-duration 60

# Focus on selected drones only (useful if one drone is offline)
./tests/10_congestion_test.sh --target-drones "Drone 0,Drone 1" --baseline-duration 60 --loaded-duration 120

# Disable diagnostics snapshots
./tests/10_congestion_test.sh --no-diag --quick
```

The script will:
1. Verify all drones are reachable
2. Stop any already-running planners (for a clean baseline)
3. Start the continuous monitor and initialize shared phase state (`current_phase.txt`)
4. **Baseline phase**: sample metrics with no planners
5. **Check that LIO is running** on each drone — aborts with a helpful error if not
6. **Start planners** via `ssh -f` + `nohup` (non-blocking, survives disconnect)
7. Switch phase state to `transition` and then `loaded` while monitor runs continuously
8. **Loaded phase**: sample metrics under planner load
9. Capture diagnostics snapshots at baseline/transition/loaded/end (`diagnostics/*.log`)
10. Stop planners and monitor
11. Generate a comparison report and graphs

**Ctrl+C is safe** — a trap handler automatically stops the monitor and kills planners on all drones before exiting.

#### Step 3: View results

```bash
# The script prints the output directory at the end, e.g.:
#   results/20260310_143022_congestion/

cat results/<timestamp>_congestion/congestion_report.md

# View graphs (if matplotlib is installed)
xdg-open results/<timestamp>_congestion/graphs/latency_timeline.png
xdg-open results/<timestamp>_congestion/graphs/tq_timeline.png
```

---

### Troubleshooting the Congestion Test

**"LIO (FAST-LIO) not running on Drone X"**

The LIO pre-check failed. Start LIO first (Step 1 above), then re-run:

```bash
ssh swarm@192.168.200.X "~/aeromaze/utils/super_setup/lio.sh"
# Wait ~10 seconds, then retry the congestion test
```

Or bypass planner control entirely if planners are already up:

```bash
./tests/10_congestion_test.sh --skip-start-planners
```

**Planners still running after Ctrl+C**

The cleanup trap should handle this, but if it didn't:

```bash
ssh swarm@192.168.200.1 "pkill -f ego_exp_mesh.launch; pkill -f ego_planner"
ssh swarm@192.168.200.2 "pkill -f ego_exp_mesh.launch; pkill -f ego_planner"
ssh swarm@192.168.200.3 "pkill -f ego_exp_mesh.launch; pkill -f ego_planner"
```

**Verify planner log on drone**

Planner output is redirected to a log file on each drone:

```bash
ssh swarm@192.168.200.1 "tail -f /tmp/planner_0.log"
ssh swarm@192.168.200.2 "tail -f /tmp/planner_1.log"
```

**"No drones reachable"**

```bash
# Check mesh network is active
sudo batctl n       # Should show neighbors
ping 192.168.200.1  # Should respond
```

---

### Manual Step-by-Step (Alternative)

If you prefer manual control over the automated workflow:

```bash
mkdir -p /tmp/congestion_test

# 1. Baseline: sample with no planners
python3 ./tests/09_congestion_monitor.py \
    -o /tmp/congestion_test/data.jsonl \
    --phase baseline --duration 60

# 2. Start planners on each drone (in separate terminals)
ssh swarm@192.168.200.1 "nohup bash -c 'source ~/aeromaze/planner_ws/devel/setup.bash && \
    roslaunch ego_planner ego_exp_mesh.launch drone_id:=0' \
    > /tmp/planner_0.log 2>&1 &"

ssh swarm@192.168.200.2 "nohup bash -c 'source ~/aeromaze/planner_ws/devel/setup.bash && \
    roslaunch ego_planner ego_exp_mesh.launch drone_id:=1' \
    > /tmp/planner_1.log 2>&1 &"

# 3. Loaded: sample with planners running
python3 ./tests/09_congestion_monitor.py \
    -o /tmp/congestion_test/data.jsonl \
    --phase loaded --duration 120

# 4. Stop planners
ssh swarm@192.168.200.1 "pkill -f ego_exp_mesh.launch"
ssh swarm@192.168.200.2 "pkill -f ego_exp_mesh.launch"

# 5. Generate report
python3 ./tests/11_congestion_report.py \
    -i /tmp/congestion_test/data.jsonl \
    -o /tmp/congestion_test
cat /tmp/congestion_test/congestion_report.md
```

---

### Congestion Script, Monitor, and Report Options

```
10_congestion_test.sh options:
  --baseline-duration SEC       Baseline phase duration
  --transition-duration SEC     Transition phase duration
  --loaded-duration SEC         Loaded phase duration
  --skip-start-planners         Do not start/stop planners
  --target-drones NAMES         Comma-separated drone names to include
  --no-diag                     Disable diagnostics snapshot capture
  --quick                       10s per phase quick run
  --live                        Show live terminal dashboard

09_congestion_monitor.py options:
  -o, --output FILE    Output JSONL file (required)
  --rate HZ            Sample rate (default: 2.0)
  --timeout SEC        Ping timeout (default: 1)
  --duration SEC       Run duration (default: until Ctrl+C)
  --phase NAME         Phase label (default: baseline)
  --include-drones NAMES
                       Comma-separated drone names to include
  --phase-file FILE    Shared phase state file (baseline|transition|loaded)
  --drones IPS         Comma-separated drone IPs (override registry)

11_congestion_report.py options:
  -i, --input FILE     Input JSONL file (required)
  -o, --output-dir DIR Output directory (required)
  -r, --report FILE    Report filename
  --no-graphs          Skip graph generation
  --quiet              Suppress terminal output
```

---

## Interpreting Results

### Status Levels

| Status | Meaning |
|--------|---------|
| HEALTHY | All metrics within good thresholds |
| DEGRADED | Some metrics in warning range |
| CRITICAL | Metrics exceed failure thresholds |

### Key Metrics

1. **RTT**: Should be < 5ms for real-time control
2. **Packet Loss**: Should be 0% for reliable operation
3. **TQ**: Should be > 200 for a good link
4. **Jitter**: Should be < 2ms for smooth control
5. **Broadcast Delivery**: Should be > 99% for swarm coordination

### Congestion Test Interpretation

| Baseline vs Loaded | Interpretation |
|--------------------|----------------|
| RTT +5–10ms | Minor degradation, acceptable |
| RTT +20ms+ | Significant degradation, may affect control |
| TQ drop > 50 | Link quality suffering under load |
| Packet loss > 1% | Congestion causing drops |

`11_congestion_report.py` now provides both:
- **All Drones** aggregate summary (includes offline/unreachable targets)
- **Reachable-Only** aggregate summary (excludes drones with no successful RTT in that phase)

Use Reachable-Only to assess active-link congestion, and All Drones to track fleet-level availability.

---

## Configuration

Edit `config/benchmark_config.sh` to customize drone IPs, test durations, packet counts, and health thresholds.

For the congestion test specifically, these environment variables override defaults:

```bash
export CONGESTION_BASELINE_DURATION=60
export CONGESTION_TRANSITION_DURATION=30
export CONGESTION_LOADED_DURATION=120
export CONGESTION_SAMPLE_RATE=2.0
```

---

## Batman-adv Tuning

If benchmarks show poor performance:

```bash
# Faster OGM updates (default: 1000ms)
sudo batctl it 500

# Lower hop penalty (default: 15)
sudo batctl hp 10

# Disable network coding
sudo batctl nc 0

# Check current state
sudo batctl o   # Originator table with TQ values
sudo batctl n   # Direct neighbors
sudo batctl s   # Statistics
```

---

## Troubleshooting

**"iperf3 not found on drone"**
```bash
ssh swarm@192.168.200.1 "sudo apt install -y iperf3"
```

**"socat not found"**
```bash
sudo apt install socat
ssh swarm@192.168.200.1 "sudo apt install socat"
```

**"batctl permission denied"**
```bash
sudo ./tests/06_batman_health.sh
```

**"No mesh neighbors"**
1. Verify all drones are on the same WiFi channel (6 / 2437 MHz)
2. Check signal strength / physical proximity
3. Confirm all devices joined the same mesh network ID

**Tests timing out on slow networks**
```bash
export PING_COUNT=20
export IPERF_DURATION=5
./run_all_benchmarks.sh
```

---

## Known Limitations

**Test 04 (Jitter)**: Measures shell + ping roundtrip (~1–2ms overhead). For sub-millisecond jitter measurement, use the congestion monitor's ping samples instead.

**Test 07 (Concurrent Load)**: Bash-based traffic generator may not achieve exact 70Hz due to shell overhead. Use Test 08 (Python) for tighter timing.

**Test 09 (Congestion Monitor)**:
- TQ values may briefly show `null` during batman-adv command timeouts
- IP-to-MAC mapping requires prior ARP resolution (ping drones first)
- Sample rates above 5Hz may cause ping overlap

**Test 10 (Congestion Test)**:
- Requires SSH key-based (passwordless) authentication to drones
- Requires FAST-LIO running on each drone before starting planners
- Planner logs are written to `/tmp/planner_<id>.log` on each drone

**Broadcast Tests**: Require `bat0` interface binding; may not work inside containers without network privileges.

---

## Directory Structure

```
benchmarks/
├── config/
│   └── benchmark_config.sh      # Thresholds and parameters
├── lib/
│   ├── benchmark_common.sh      # Shared functions
│   ├── report_generator.sh      # Markdown report generator
│   └── live_dashboard.py        # Real-time terminal dashboard
├── tests/
│   ├── 01_connectivity.sh       # Ping RTT/loss
│   ├── 02_throughput_tcp.sh     # TCP throughput
│   ├── 03_throughput_udp.sh     # UDP throughput
│   ├── 04_jitter.sh             # Latency variation
│   ├── 05_broadcast.sh          # Broadcast delivery
│   ├── 06_batman_health.sh      # Batman-adv health
│   ├── 07_concurrent_load.sh    # Multi-drone load
│   ├── 08_application_test.py   # swarm_bridge simulation
│   ├── 09_congestion_monitor.py # Continuous monitor
│   ├── 10_congestion_test.sh    # Congestion test workflow
│   └── 11_congestion_report.py  # Report generator
├── results/                     # Test output directory
└── run_all_benchmarks.sh        # Master test runner
```
