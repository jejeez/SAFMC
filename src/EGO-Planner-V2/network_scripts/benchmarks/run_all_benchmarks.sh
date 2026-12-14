#!/bin/bash
# Master Benchmark Script
# Runs all mesh network tests and generates a comprehensive report

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

SKIP_TESTS=""
QUICK_MODE=false
VERBOSE=false

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --quick          Run abbreviated tests (faster, less thorough)"
    echo "  --skip TESTS     Skip specific tests (comma-separated: 1,2,3...)"
    echo "  --verbose        Show detailed output"
    echo "  --help           Show this help"
    echo ""
    echo "Tests:"
    echo "  1: Connectivity (ping RTT/loss)"
    echo "  2: TCP Throughput (iperf3)"
    echo "  3: UDP Throughput (iperf3)"
    echo "  4: Jitter (latency variation)"
    echo "  5: Broadcast (delivery rate)"
    echo "  6: Batman Health (TQ, routing)"
    echo "  7: Concurrent Load (multi-drone)"
    echo "  8: Application Test (swarm_bridge sim)"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --quick) QUICK_MODE=true; shift ;;
        --skip) SKIP_TESTS="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

should_skip() {
    local test_num=$1
    [[ ",$SKIP_TESTS," == *",$test_num,"* ]]
}

# =============================================================================
# MAIN
# =============================================================================

echo "=========================================="
echo "EGO-Planner-V2 Mesh Network Benchmark Suite"
echo "=========================================="
echo ""

# Create timestamped results directory
TIMESTAMP=$(date +%Y-%m-%d_%H-%M-%S)
RESULTS_DIR="$SCRIPT_DIR/results/$TIMESTAMP"
mkdir -p "$RESULTS_DIR"

log_info "Start time: $TIMESTAMP"
log_info "Results directory: $RESULTS_DIR"
if [ "$QUICK_MODE" = true ]; then
    log_info "Mode: QUICK (abbreviated tests)"
fi
echo ""

# =============================================================================
# PRE-FLIGHT CHECKS
# =============================================================================

log_info "[1/10] Pre-flight checks..."
echo ""

# Check dependencies
if ! check_dependencies; then
    log_error "Missing dependencies. Please install required tools."
    exit 1
fi

# Check drone connectivity
log_info "Checking drone connectivity..."
check_all_drones
drone_status=$?

if [ $drone_status -eq ${#DRONE_IPS[@]} ]; then
    log_error "No drones reachable. Is mesh network active?"
    exit 1
fi
echo ""

# Quick mode adjustments
if [ "$QUICK_MODE" = true ]; then
    export PING_COUNT=20
    export IPERF_DURATION=5
    export JITTER_SAMPLES=100
    export BROADCAST_PACKETS=200
    export CONCURRENT_DURATION=10
    export ODOM_TEST_DURATION=10
fi

VERBOSE_FLAG=""
if [ "$VERBOSE" = true ]; then
    VERBOSE_FLAG="--verbose"
fi

# Track overall results
declare -A TEST_STATUS
TESTS_PASSED=0
TESTS_WARNED=0
TESTS_FAILED=0

run_test() {
    local num=$1
    local name=$2
    local script=$3
    local json_file=$4
    shift 4
    local extra_args="$@"

    if should_skip "$num"; then
        log_info "[SKIP] Test $num: $name"
        return
    fi

    log_info "[$((num+1))/10] Running: $name..."
    echo ""

    if [ -x "$SCRIPT_DIR/tests/$script" ]; then
        "$SCRIPT_DIR/tests/$script" --json "$RESULTS_DIR/$json_file" $VERBOSE_FLAG $extra_args
        local exit_code=$?

        case $exit_code in
            0)
                TEST_STATUS[$num]="HEALTHY"
                TESTS_PASSED=$((TESTS_PASSED + 1))
                ;;
            1)
                TEST_STATUS[$num]="DEGRADED"
                TESTS_WARNED=$((TESTS_WARNED + 1))
                ;;
            *)
                TEST_STATUS[$num]="CRITICAL"
                TESTS_FAILED=$((TESTS_FAILED + 1))
                ;;
        esac
    else
        log_error "Test script not found: $script"
        TEST_STATUS[$num]="SKIPPED"
    fi

    echo ""
}

# =============================================================================
# RUN TESTS
# =============================================================================

run_test 1 "Connectivity" "01_connectivity.sh" "connectivity.json"
run_test 2 "TCP Throughput" "02_throughput_tcp.sh" "throughput_tcp.json"
run_test 3 "UDP Throughput" "03_throughput_udp.sh" "throughput_udp.json"
run_test 4 "Jitter" "04_jitter.sh" "jitter.json"
run_test 5 "Broadcast" "05_broadcast.sh" "broadcast.json"
run_test 6 "Batman Health" "06_batman_health.sh" "batman_health.json"
run_test 7 "Concurrent Load" "07_concurrent_load.sh" "concurrent_load.json"

# Application test (Python)
if ! should_skip 8; then
    log_info "[9/10] Running: Application Test..."
    echo ""

    if [ -f "$SCRIPT_DIR/tests/08_application_test.py" ]; then
        local app_duration=30
        if [ "$QUICK_MODE" = true ]; then
            app_duration=10
        fi

        python3 "$SCRIPT_DIR/tests/08_application_test.py" \
            --json "$RESULTS_DIR/application_test.json" \
            --duration "$app_duration"
        local exit_code=$?

        case $exit_code in
            0) TEST_STATUS[8]="HEALTHY"; TESTS_PASSED=$((TESTS_PASSED + 1)) ;;
            1) TEST_STATUS[8]="DEGRADED"; TESTS_WARNED=$((TESTS_WARNED + 1)) ;;
            *) TEST_STATUS[8]="CRITICAL"; TESTS_FAILED=$((TESTS_FAILED + 1)) ;;
        esac
    else
        log_error "Application test script not found"
        TEST_STATUS[8]="SKIPPED"
    fi

    echo ""
fi

# =============================================================================
# GENERATE REPORT
# =============================================================================

log_info "[10/10] Generating report..."
echo ""

if [ -x "$SCRIPT_DIR/lib/report_generator.sh" ]; then
    "$SCRIPT_DIR/lib/report_generator.sh" "$RESULTS_DIR" > "$RESULTS_DIR/benchmark_report.md"
    log_success "Report generated: $RESULTS_DIR/benchmark_report.md"
else
    log_warn "Report generator not found, skipping report generation"
fi

# =============================================================================
# SUMMARY
# =============================================================================

echo ""
echo "=========================================="
echo "Benchmark Complete"
echo "=========================================="
echo ""

# Determine overall status
OVERALL_STATUS="HEALTHY"
if [ $TESTS_FAILED -gt 0 ]; then
    OVERALL_STATUS="CRITICAL"
elif [ $TESTS_WARNED -gt 0 ]; then
    OVERALL_STATUS="DEGRADED"
fi

# Print summary table
echo "Test Results Summary:"
echo "---------------------"
printf "%-25s %s\n" "Test" "Status"
printf "%-25s %s\n" "----" "------"

test_names=("" "Connectivity" "TCP Throughput" "UDP Throughput" "Jitter" "Broadcast" "Batman Health" "Concurrent Load" "Application")

for i in 1 2 3 4 5 6 7 8; do
    status="${TEST_STATUS[$i]:-SKIPPED}"
    case "$status" in
        "HEALTHY") color="$COLOR_GREEN" ;;
        "DEGRADED") color="$COLOR_YELLOW" ;;
        "CRITICAL") color="$COLOR_RED" ;;
        *) color="$COLOR_NC" ;;
    esac
    printf "%-25s ${color}%s${COLOR_NC}\n" "${test_names[$i]}" "$status"
done

echo ""
echo "---------------------"
echo "Passed:  $TESTS_PASSED"
echo "Warned:  $TESTS_WARNED"
echo "Failed:  $TESTS_FAILED"
echo ""

case "$OVERALL_STATUS" in
    "HEALTHY") color="$COLOR_GREEN" ;;
    "DEGRADED") color="$COLOR_YELLOW" ;;
    "CRITICAL") color="$COLOR_RED" ;;
esac

echo -e "Overall: ${color}$OVERALL_STATUS${COLOR_NC}"
echo ""
echo "Results directory: $RESULTS_DIR"
echo "Report: $RESULTS_DIR/benchmark_report.md"

# =============================================================================
# RECOMMENDATIONS
# =============================================================================

if [ "$OVERALL_STATUS" != "HEALTHY" ]; then
    echo ""
    echo "=========================================="
    echo "Recommendations"
    echo "=========================================="
    echo ""

    if [ "${TEST_STATUS[1]}" = "CRITICAL" ] || [ "${TEST_STATUS[1]}" = "DEGRADED" ]; then
        echo "- HIGH LATENCY/LOSS: Check physical distance between drones, obstacles, interference"
    fi

    if [ "${TEST_STATUS[3]}" = "CRITICAL" ] || [ "${TEST_STATUS[3]}" = "DEGRADED" ]; then
        echo "- LOW UDP THROUGHPUT: Consider switching to 5GHz band or reducing traffic rate"
    fi

    if [ "${TEST_STATUS[5]}" = "CRITICAL" ] || [ "${TEST_STATUS[5]}" = "DEGRADED" ]; then
        echo "- BROADCAST ISSUES: Check if all drones are on same mesh network (batctl n)"
    fi

    if [ "${TEST_STATUS[6]}" = "CRITICAL" ] || [ "${TEST_STATUS[6]}" = "DEGRADED" ]; then
        echo "- BATMAN HEALTH: Low TQ values indicate poor link quality"
        echo "  Try: sudo batctl it 500  (reduce OGM interval)"
        echo "  Try: sudo batctl hp 10   (lower hop penalty)"
    fi

    if [ "${TEST_STATUS[7]}" = "CRITICAL" ] || [ "${TEST_STATUS[8]}" = "CRITICAL" ]; then
        echo "- UNDER LOAD: Mesh cannot handle swarm traffic. Consider:"
        echo "  - Reducing odometry broadcast rate"
        echo "  - Using 5GHz mesh network"
        echo "  - Compressing messages"
    fi
fi

# Exit with appropriate code
case "$OVERALL_STATUS" in
    "HEALTHY") exit 0 ;;
    "DEGRADED") exit 1 ;;
    "CRITICAL") exit 2 ;;
esac
