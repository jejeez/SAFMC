#!/bin/bash
# Mesh Network Benchmark Configuration
# EGO-Planner-V2 batman-adv mesh network testing

# =============================================================================
# NETWORK TOPOLOGY
# =============================================================================

# Drone registry (name -> mesh IP)
declare -A DRONE_IPS=(
    ["Drone 0"]="192.168.200.1"
    ["Drone 1"]="192.168.200.2"
    ["Drone 2"]="192.168.200.3"
)

# Drone IDs (for swarm_bridge compatibility)
declare -A DRONE_IDS=(
    ["Drone 0"]=0
    ["Drone 1"]=1
    ["Drone 2"]=2
)

# GCS configuration
GCS_IP="192.168.200.20"
BROADCAST_IP="192.168.200.255"
SSH_USER="swarm"

# =============================================================================
# PORTS
# =============================================================================

SWARM_BRIDGE_PORT=8081      # Main swarm_bridge UDP port
IPERF_PORT=5201             # iperf3 default port
BENCHMARK_UDP_PORT=8888     # Benchmark-specific UDP port
BENCHMARK_RECV_PORT=8889    # Receiver port for broadcast tests

# =============================================================================
# TEST PARAMETERS
# =============================================================================

# Connectivity test
PING_COUNT=50               # Number of pings per drone
PING_INTERVAL=0.2           # 5Hz ping rate (minimum for non-root)
PING_TIMEOUT=2              # Timeout for each ping

# Throughput tests
IPERF_DURATION=10           # Duration of each iperf3 test (seconds)
IPERF_PARALLEL=1            # Number of parallel streams
UDP_BANDWIDTHS=("1M" "5M" "10M" "20M" "50M")  # Test bandwidths

# Jitter test
JITTER_SAMPLES=500          # Number of latency samples
JITTER_INTERVAL=0.01        # 100Hz sampling rate

# Broadcast test
BROADCAST_PACKETS=1000      # Number of broadcast packets
BROADCAST_INTERVAL=0.01     # 100Hz send rate
BROADCAST_TIMEOUT=15        # Receiver timeout (seconds)

# Application test
ODOM_TEST_HZ=70             # Match real odometry rate
ODOM_TEST_DURATION=30       # Duration of application test (seconds)
TRAJ_TEST_HZ=2              # Trajectory update rate

# Concurrent load test
CONCURRENT_DURATION=20      # Duration of concurrent load test

# =============================================================================
# HEALTH THRESHOLDS
# =============================================================================

# RTT thresholds (milliseconds)
THRESHOLD_RTT_GOOD=5
THRESHOLD_RTT_WARN=20
THRESHOLD_RTT_FAIL=100

# Packet loss thresholds (percentage)
THRESHOLD_LOSS_GOOD=0
THRESHOLD_LOSS_WARN=1
THRESHOLD_LOSS_FAIL=5

# Jitter thresholds (milliseconds)
THRESHOLD_JITTER_GOOD=2
THRESHOLD_JITTER_WARN=10
THRESHOLD_JITTER_FAIL=50

# UDP throughput thresholds (Mbps)
THRESHOLD_UDP_THROUGHPUT_GOOD=10
THRESHOLD_UDP_THROUGHPUT_WARN=5
THRESHOLD_UDP_THROUGHPUT_FAIL=1

# TCP throughput thresholds (Mbps)
THRESHOLD_TCP_THROUGHPUT_GOOD=15
THRESHOLD_TCP_THROUGHPUT_WARN=8
THRESHOLD_TCP_THROUGHPUT_FAIL=2

# Broadcast delivery thresholds (percentage)
THRESHOLD_BROADCAST_GOOD=99
THRESHOLD_BROADCAST_WARN=95
THRESHOLD_BROADCAST_FAIL=90

# Batman-adv TQ thresholds (0-255)
THRESHOLD_OGM_QUALITY_GOOD=200
THRESHOLD_OGM_QUALITY_WARN=150
THRESHOLD_OGM_QUALITY_FAIL=100

# =============================================================================
# CONGESTION TEST PARAMETERS
# =============================================================================

# Phase durations (seconds)
CONGESTION_BASELINE_DURATION=30
CONGESTION_TRANSITION_DURATION=30
CONGESTION_LOADED_DURATION=60

# Sampling rate (Hz)
CONGESTION_SAMPLE_RATE=2.0

# Ping timeout for latency measurement (seconds)
CONGESTION_PING_TIMEOUT=1

# Cache staleness threshold for batctl data (seconds)
CONGESTION_CACHE_STALENESS=5

# =============================================================================
# OUTPUT FORMATTING
# =============================================================================

# Colors for terminal output
COLOR_GREEN='\033[0;32m'
COLOR_YELLOW='\033[1;33m'
COLOR_RED='\033[0;31m'
COLOR_BLUE='\033[0;34m'
COLOR_NC='\033[0m'  # No Color

# Status labels
STATUS_GOOD="HEALTHY"
STATUS_WARN="DEGRADED"
STATUS_FAIL="CRITICAL"
