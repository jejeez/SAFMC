#!/bin/bash
# Test 10: Congestion Test
# Master orchestration script for network congestion testing.
# Runs baseline, starts planners, monitors during load, generates reports.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

# Default durations from config (can be overridden)
BASELINE_DURATION=${CONGESTION_BASELINE_DURATION:-30}
TRANSITION_DURATION=${CONGESTION_TRANSITION_DURATION:-30}
LOADED_DURATION=${CONGESTION_LOADED_DURATION:-60}
SAMPLE_RATE=${CONGESTION_SAMPLE_RATE:-2.0}

# Output directory
OUTPUT_DIR=""
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

# Flags
SKIP_START_PLANNERS=false
QUICK_MODE=false
LIVE_DASHBOARD=false
VERBOSE=false
TARGET_DRONES=""
ENABLE_DIAGNOSTICS=true
DIAG_DIR=""
declare -a ACTIVE_DRONES=()

# Planner launch command
PLANNER_LAUNCH_FILE="ego_exp_mesh.launch"
PLANNER_WS_PATH="~/aeromaze/planner_ws"

usage() {
    cat << EOF
Usage: $0 [OPTIONS]

Network congestion test - measures mesh performance baseline vs under planner load.

Options:
  --baseline-duration <sec>   Baseline phase duration (default: $BASELINE_DURATION)
  --transition-duration <sec> Transition phase duration (default: $TRANSITION_DURATION)
  --loaded-duration <sec>     Loaded phase duration (default: $LOADED_DURATION)
  --output-dir <path>         Output directory (default: results/<timestamp>/)
  --skip-start-planners       Skip starting planners (use when already running)
  --target-drones <names>     Comma-separated drone names (e.g. "Drone 0,Drone 1")
  --no-diag                   Disable diagnostics snapshot capture
  --quick                     Quick mode: 10s each phase
  --live                      Show live dashboard during test
  --verbose                   Verbose output
  --help                      Show this help

Examples:
  # Quick test (30 seconds total)
  $0 --quick

  # Full test with automatic planner control
  $0 --baseline-duration 60 --loaded-duration 120

  # Test only selected drones
  $0 --target-drones "Drone 0,Drone 1" --baseline-duration 60 --loaded-duration 120

  # Monitor only (planners already running)
  $0 --skip-start-planners --baseline-duration 30 --loaded-duration 60
EOF
    exit 0
}

# =============================================================================
# ARGUMENT PARSING
# =============================================================================

while [[ $# -gt 0 ]]; do
    case $1 in
        --baseline-duration)
            BASELINE_DURATION="$2"
            shift 2
            ;;
        --transition-duration)
            TRANSITION_DURATION="$2"
            shift 2
            ;;
        --loaded-duration)
            LOADED_DURATION="$2"
            shift 2
            ;;
        --output-dir)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --skip-start-planners)
            SKIP_START_PLANNERS=true
            shift
            ;;
        --target-drones)
            TARGET_DRONES="$2"
            shift 2
            ;;
        --no-diag)
            ENABLE_DIAGNOSTICS=false
            shift
            ;;
        --quick)
            QUICK_MODE=true
            BASELINE_DURATION=10
            TRANSITION_DURATION=10
            LOADED_DURATION=10
            shift
            ;;
        --live)
            LIVE_DASHBOARD=true
            shift
            ;;
        --verbose)
            VERBOSE=true
            shift
            ;;
        --help)
            usage
            ;;
        *)
            log_error "Unknown option: $1"
            exit 1
            ;;
    esac
done

# Set output directory
if [ -z "$OUTPUT_DIR" ]; then
    OUTPUT_DIR="$SCRIPT_DIR/../results/${TIMESTAMP}_congestion"
fi

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

active_drones_list() {
    if [ ${#ACTIVE_DRONES[@]} -gt 0 ]; then
        printf '%s\n' "${ACTIVE_DRONES[@]}"
    else
        printf '%s\n' "${!DRONE_IPS[@]}" | sort
    fi
}

active_drones_csv() {
    local IFS=,
    echo "${ACTIVE_DRONES[*]}"
}

configure_active_drones() {
    ACTIVE_DRONES=()

    if [ -n "$TARGET_DRONES" ]; then
        IFS=',' read -r -a requested <<< "$TARGET_DRONES"
        for raw_drone in "${requested[@]}"; do
            local drone
            drone=$(echo "$raw_drone" | sed 's/^[[:space:]]*//;s/[[:space:]]*$//')
            [ -z "$drone" ] && continue

            if [ -z "${DRONE_IPS[$drone]+x}" ]; then
                log_error "Unknown drone in --target-drones: $drone"
                log_error "Available drones: $(printf '%s, ' "${!DRONE_IPS[@]}" | sed 's/, $//')"
                return 1
            fi

            local exists=false
            for existing in "${ACTIVE_DRONES[@]}"; do
                if [ "$existing" = "$drone" ]; then
                    exists=true
                    break
                fi
            done
            if [ "$exists" = false ]; then
                ACTIVE_DRONES+=("$drone")
            fi
        done

        if [ ${#ACTIVE_DRONES[@]} -eq 0 ]; then
            log_error "--target-drones did not contain any valid drone names"
            return 1
        fi
        return 0
    fi

    while IFS= read -r drone; do
        ACTIVE_DRONES+=("$drone")
    done < <(printf '%s\n' "${!DRONE_IPS[@]}" | sort)
    return 0
}

run_local_diag_cmd() {
    local outfile="$1"
    local cmd="$2"
    echo "\$ $cmd" >> "$outfile"
    if ! bash -lc "$cmd" >> "$outfile" 2>&1; then
        echo "[WARN] Local command failed: $cmd" >> "$outfile"
    fi
}

run_remote_diag_cmd() {
    local outfile="$1"
    local drone="$2"
    local ip="$3"
    local cmd="$4"
    echo "\$ $cmd" >> "$outfile"
    if ! ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no "$SSH_USER@$ip" "$cmd" >> "$outfile" 2>&1; then
        echo "[WARN] Remote command failed on $drone ($ip): $cmd" >> "$outfile"
    fi
}

capture_diagnostics_snapshot() {
    local stage="$1"
    if [ "$ENABLE_DIAGNOSTICS" = false ]; then
        return 0
    fi

    if [ -z "$DIAG_DIR" ]; then
        return 0
    fi

    mkdir -p "$DIAG_DIR"
    local snapshot_file="$DIAG_DIR/$(date +%Y%m%d_%H%M%S)_${stage}.log"
    local commands=(
        "date"
        "uptime"
        "top -bn1 | head -20"
        "ps -eo pid,ppid,comm,%cpu,%mem,args | grep -E 'ego_planner|roslaunch|roscore|fast_lio' | grep -v grep || true"
        "ip -s link show bat0"
        "sudo -n batctl n"
        "sudo -n batctl s"
        "sudo -n batctl o"
    )

    {
        echo "============================================================"
        echo "Diagnostics Snapshot: $stage"
        echo "Timestamp: $(date -Iseconds)"
        echo "============================================================"
        echo ""
        echo "### Host: GCS ($(hostname))"
    } >> "$snapshot_file"

    for cmd in "${commands[@]}"; do
        run_local_diag_cmd "$snapshot_file" "$cmd"
    done
    echo "" >> "$snapshot_file"

    while IFS= read -r drone; do
        local ip="${DRONE_IPS[$drone]}"
        {
            echo "### Host: $drone ($ip)"
        } >> "$snapshot_file"

        if ! check_drone_reachable "$drone"; then
            echo "[WARN] Drone unreachable, skipping remote diagnostics" >> "$snapshot_file"
            echo "" >> "$snapshot_file"
            continue
        fi

        for cmd in "${commands[@]}"; do
            run_remote_diag_cmd "$snapshot_file" "$drone" "$ip" "$cmd"
        done
        echo "" >> "$snapshot_file"
    done < <(active_drones_list)

    log_info "Diagnostics snapshot saved: $snapshot_file"
}

start_planner_on_drone() {
    local drone=$1
    local ip="${DRONE_IPS[$drone]}"
    local drone_id="${DRONE_IDS[$drone]}"

    if [ -z "$ip" ] || [ -z "$drone_id" ]; then
        log_error "Unknown drone: $drone"
        return 1
    fi

    log_info "Starting planner on $drone (ID=$drone_id, IP=$ip)..."

    # Use ssh -f to background immediately, nohup to survive disconnect
    # Redirect all output to log file on drone
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=no -f "$SSH_USER@$ip" \
        "nohup bash -c 'source ${PLANNER_WS_PATH}/devel/setup.bash && \
        roslaunch ego_planner ${PLANNER_LAUNCH_FILE} drone_id:=${drone_id}' \
        > /tmp/planner_${drone_id}.log 2>&1 &"

    return 0
}

stop_planner_on_drone() {
    local drone=$1
    local ip="${DRONE_IPS[$drone]}"
    local drone_id="${DRONE_IDS[$drone]}"

    if [ -z "$ip" ]; then
        return 1
    fi

    log_info "Stopping planner on $drone..."

    # Kill roslaunch and related processes more thoroughly
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=no "$SSH_USER@$ip" "
        pkill -f 'ego_exp_mesh.launch' 2>/dev/null
        sleep 1
        pkill -f 'ego_planner' 2>/dev/null
        pkill -f 'roslaunch.*ego_planner' 2>/dev/null
    " 2>/dev/null

    return 0
}

start_all_planners() {
    log_info "Starting planners on all reachable drones..."

    # First check LIO is running on all drones
    local lio_missing=false
    while IFS= read -r drone; do
        if check_drone_reachable "$drone"; then
            if ! check_lio_running "$drone"; then
                log_error "LIO (FAST-LIO) not running on $drone"
                log_error "  Start with: ssh swarm@${DRONE_IPS[$drone]} '~/aeromaze/utils/super_setup/lio.sh'"
                lio_missing=true
            fi
        fi
    done < <(active_drones_list)

    if [ "$lio_missing" = true ]; then
        log_error "Cannot start planners without LIO. Start LIO first or use --skip-start-planners"
        return 1
    fi

    # Start planners
    while IFS= read -r drone; do
        if check_drone_reachable "$drone"; then
            start_planner_on_drone "$drone"
        else
            log_warn "$drone not reachable, skipping planner start"
        fi
    done < <(active_drones_list)

    # Give planners time to initialize
    log_info "Waiting for planners to initialize..."
    sleep 5
}

stop_all_planners() {
    log_info "Stopping planners on all drones..."

    while IFS= read -r drone; do
        stop_planner_on_drone "$drone" &
    done < <(active_drones_list)

    wait
    sleep 2
}

check_planners_running() {
    local running=0

    while IFS= read -r drone; do
        local ip="${DRONE_IPS[$drone]}"
        if ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no "$SSH_USER@$ip" \
            "pgrep -f '${PLANNER_LAUNCH_FILE}'" &>/dev/null; then
            running=$((running + 1))
        fi
    done < <(active_drones_list)

    echo $running
}

check_lio_running() {
    local drone=$1
    local ip="${DRONE_IPS[$drone]}"

    if ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no "$SSH_USER@$ip" \
        "pgrep -f 'fast_lio'" &>/dev/null; then
        return 0
    else
        return 1
    fi
}

# =============================================================================
# MAIN TEST WORKFLOW
# =============================================================================

run_congestion_test() {
    local total_duration=$((BASELINE_DURATION + TRANSITION_DURATION + LOADED_DURATION))
    if ! configure_active_drones; then
        exit 1
    fi
    local target_csv
    target_csv=$(active_drones_csv)

    # Track PIDs for cleanup
    local monitor_pid=""
    local dashboard_pid=""
    local phase_state_file=""

    # Cleanup function for interrupts
    cleanup_on_exit() {
        echo ""
        log_warn "Interrupted! Cleaning up..."

        # Stop monitor
        if [ -n "$monitor_pid" ]; then
            kill $monitor_pid 2>/dev/null
            wait $monitor_pid 2>/dev/null
        fi
        if [ -n "$phase_state_file" ]; then
            rm -f "$phase_state_file" "${phase_state_file}.tmp" 2>/dev/null
        fi

        # Stop planners on all drones
        if [ "$SKIP_START_PLANNERS" = false ]; then
            stop_all_planners
        fi

        # Stop dashboard
        if [ -n "$dashboard_pid" ]; then
            kill $dashboard_pid 2>/dev/null
        fi

        log_info "Cleanup complete."
        exit 1
    }

    trap cleanup_on_exit SIGINT SIGTERM

    echo "============================================"
    echo "Test 10: Network Congestion Test"
    echo "============================================"
    echo ""
    log_info "Configuration:"
    echo "  Baseline duration:   ${BASELINE_DURATION}s"
    echo "  Transition duration: ${TRANSITION_DURATION}s"
    echo "  Loaded duration:     ${LOADED_DURATION}s"
    echo "  Total test time:     ${total_duration}s"
    echo "  Sample rate:         ${SAMPLE_RATE}Hz"
    echo "  Output directory:    $OUTPUT_DIR"
    echo "  Target drones:       $target_csv"
    echo "  Skip planner start:  $SKIP_START_PLANNERS"
    echo "  Diagnostics enabled: $ENABLE_DIAGNOSTICS"
    echo ""

    # Create output directory
    mkdir -p "$OUTPUT_DIR/graphs"

    # Output files
    local jsonl_file="$OUTPUT_DIR/congestion_data.jsonl"
    local report_file="$OUTPUT_DIR/congestion_report.md"
    phase_state_file="$OUTPUT_DIR/current_phase.txt"
    DIAG_DIR="$OUTPUT_DIR/diagnostics"

    # Atomic phase state writer for monitor synchronization
    set_phase() {
        local phase="$1"
        local tmp_file="${phase_state_file}.tmp"
        printf '%s\n' "$phase" > "$tmp_file"
        mv "$tmp_file" "$phase_state_file"
        log_info "Phase state -> $phase"
    }

    # ==========================================================================
    # PHASE 0: PRE-CHECK
    # ==========================================================================

    log_info "Phase 0: Pre-flight checks..."
    echo ""

    # Check mesh connectivity
    local reachable_count=0
    local total_targets=${#ACTIVE_DRONES[@]}
    while IFS= read -r drone; do
        if check_drone_reachable "$drone"; then
            log_success "$drone reachable"
            reachable_count=$((reachable_count + 1))
        else
            log_warn "$drone not reachable"
        fi
    done < <(active_drones_list)

    if [ $reachable_count -eq 0 ]; then
        log_error "No drones reachable! Ensure mesh network is active."
        exit 1
    fi

    echo ""
    log_info "Reachable drones: $reachable_count / $total_targets"
    echo ""

    # Check if planners already running
    local planners_running=$(check_planners_running)
    if [ $planners_running -gt 0 ]; then
        log_warn "Detected $planners_running planner(s) already running"
        if [ "$SKIP_START_PLANNERS" = false ]; then
            log_info "Will stop them before baseline measurement"
            stop_all_planners
        fi
    fi

    # ==========================================================================
    # START CONTINUOUS MONITOR
    # ==========================================================================

    log_info "Starting continuous monitor (runs throughout all phases)..."
    echo ""

    # Initialize shared phase state before monitor start
    set_phase "baseline"

    # Start monitor in background (no duration - runs until killed)
    python3 "$SCRIPT_DIR/09_congestion_monitor.py" \
        -o "$jsonl_file" \
        --rate "$SAMPLE_RATE" \
        --phase "baseline" \
        --include-drones "$target_csv" \
        --phase-file "$phase_state_file" &
    monitor_pid=$!

    # Give monitor time to start
    sleep 2

    # Start live dashboard if requested
    if [ "$LIVE_DASHBOARD" = true ]; then
        python3 "$SCRIPT_DIR/../lib/live_dashboard.py" \
            --input "$jsonl_file" \
            --follow &
        dashboard_pid=$!
    fi

    # ==========================================================================
    # PHASE 1: BASELINE
    # ==========================================================================

    log_info "Phase 1: Baseline measurement (${BASELINE_DURATION}s)..."
    echo ""
    capture_diagnostics_snapshot "baseline_start"

    sleep "$BASELINE_DURATION"

    echo ""

    # ==========================================================================
    # PHASE 2: TRANSITION (starting planners)
    # ==========================================================================

    set_phase "transition"
    capture_diagnostics_snapshot "transition_start"
    if [ "$SKIP_START_PLANNERS" = false ]; then
        log_info "Phase 2: Starting planners (${TRANSITION_DURATION}s transition)..."
        echo ""

        # Write phase change marker
        echo "{\"timestamp\": $(date +%s.%N), \"phase\": \"transition\", \"event\": \"planners_starting\"}" >> "$jsonl_file"

        # Start planners
        start_all_planners

        # Wait for transition period
        sleep "$TRANSITION_DURATION"

        echo ""
    else
        log_info "Phase 2: Skipped (--skip-start-planners)"
        # Still mark the transition in data
        echo "{\"timestamp\": $(date +%s.%N), \"phase\": \"transition\", \"event\": \"planners_assumed_running\"}" >> "$jsonl_file"
        echo ""
    fi

    # ==========================================================================
    # PHASE 3: LOADED
    # ==========================================================================

    log_info "Phase 3: Loaded measurement (${LOADED_DURATION}s)..."
    echo ""

    set_phase "loaded"
    capture_diagnostics_snapshot "loaded_start"

    # Write phase change marker
    echo "{\"timestamp\": $(date +%s.%N), \"phase\": \"loaded\", \"event\": \"loaded_phase_start\"}" >> "$jsonl_file"

    sleep "$LOADED_DURATION"

    echo ""

    # ==========================================================================
    # PHASE 4: CLEANUP
    # ==========================================================================

    # Stop the monitor
    log_info "Stopping monitor..."
    kill $monitor_pid 2>/dev/null
    wait $monitor_pid 2>/dev/null
    rm -f "$phase_state_file" "${phase_state_file}.tmp" 2>/dev/null

    if [ "$SKIP_START_PLANNERS" = false ]; then
        log_info "Phase 4: Stopping planners..."
        stop_all_planners
    fi

    # Stop live dashboard if running
    if [ -n "${dashboard_pid:-}" ]; then
        kill $dashboard_pid 2>/dev/null
    fi

    capture_diagnostics_snapshot "test_end"

    echo ""

    # ==========================================================================
    # PHASE 5: REPORT GENERATION
    # ==========================================================================

    log_info "Phase 5: Generating report..."
    echo ""

    python3 "$SCRIPT_DIR/11_congestion_report.py" \
        --input "$jsonl_file" \
        --output-dir "$OUTPUT_DIR" \
        --report "$report_file"

    echo ""

    # ==========================================================================
    # SUMMARY
    # ==========================================================================

    log_success "Congestion test complete!"
    echo ""
    log_info "Results:"
    echo "  Data file:    $jsonl_file"
    echo "  Report:       $report_file"
    echo "  Graphs:       $OUTPUT_DIR/graphs/"
    if [ "$ENABLE_DIAGNOSTICS" = true ]; then
        echo "  Diagnostics:  $DIAG_DIR/"
    fi
    echo ""

    # Print summary from report if available
    if [ -f "$report_file" ]; then
        log_info "Quick Summary:"
        # Extract summary section from markdown report
        sed -n '/## Summary/,/## /p' "$report_file" | head -20
    fi
}

# =============================================================================
# RUN
# =============================================================================

run_congestion_test
