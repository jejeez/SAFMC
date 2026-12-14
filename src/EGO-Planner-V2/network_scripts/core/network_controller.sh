#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Network Controller
# Main script for switching between IBSS and mesh network modes
# Dual-radio safe: only manages WIFI_INTERFACE, leaves other adapters alone
# Usage: ./network_controller.sh [mesh|ibss|status|test|stop|preflight]
# =============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/mesh_common.sh"

# Load device-specific configuration
CONFIG_DIR="$SCRIPT_DIR/../configs"
if [[ -f "$CONFIG_DIR/local_config.conf" ]]; then
    source "$CONFIG_DIR/local_config.conf"
elif [[ -n "${DEVICE_CONFIG:-}" && -f "$CONFIG_DIR/$DEVICE_CONFIG" ]]; then
    source "$CONFIG_DIR/$DEVICE_CONFIG"
else
    log_error "No device configuration found!"
    log_error "Copy appropriate config to local_config.conf:"
    log_error "  cp $CONFIG_DIR/drone0.conf $CONFIG_DIR/local_config.conf"
    exit 1
fi

# Optional second radio for router/LAN access
RADIO2_INTERFACE="${RADIO2_INTERFACE:-}"

# ---- Helper Functions ----

nm_unmanage_mesh_interface() {
    if command -v nmcli >/dev/null 2>&1; then
        sudo nmcli device set "$WIFI_INTERFACE" managed no 2>/dev/null || true
        sudo nmcli device disconnect "$WIFI_INTERFACE" 2>/dev/null || true
    fi
}

nm_manage_mesh_interface() {
    if command -v nmcli >/dev/null 2>&1; then
        sudo nmcli device set "$WIFI_INTERFACE" managed yes 2>/dev/null || true
        sudo nmcli device connect "$WIFI_INTERFACE" 2>/dev/null || true
    fi
}

show_dual_radio_hint() {
    if [[ -n "$RADIO2_INTERFACE" ]]; then
        log_msg "Dual-radio hint: mesh radio=$WIFI_INTERFACE, secondary radio=$RADIO2_INTERFACE"
    fi
}

stop_networking() {
    log_msg "Stopping networking only on mesh interface $WIFI_INTERFACE..."
    show_dual_radio_hint

    nm_unmanage_mesh_interface

    if check_interface_exists "$MESH_INTERFACE"; then
        sudo ip link set "$MESH_INTERFACE" down 2>/dev/null || true
        sudo batctl if del "$WIFI_INTERFACE" 2>/dev/null || true
    fi

    sudo iw dev "$WIFI_INTERFACE" ibss leave 2>/dev/null || true
    sudo ip addr flush dev "$WIFI_INTERFACE" 2>/dev/null || true
    sudo ip link set "$WIFI_INTERFACE" down 2>/dev/null || true

    set_current_mode "stopped"
    log_success "Networking stopped on $WIFI_INTERFACE only"
}

recover_managed_mode() {
    log_msg "Recovering managed LAN mode on $WIFI_INTERFACE..."

    sudo iw dev "$WIFI_INTERFACE" ibss leave 2>/dev/null || true
    sudo ip link set "$WIFI_INTERFACE" down 2>/dev/null || true
    sudo iw dev "$WIFI_INTERFACE" set type managed 2>/dev/null || true
    sudo ip link set "$WIFI_INTERFACE" up 2>/dev/null || true

    # Full NM restart to clear stale IBSS state — nmcli connect alone
    # often fails to re-associate with the WiFi AP after mesh teardown
    if command -v systemctl >/dev/null 2>&1; then
        log_msg "Restarting NetworkManager to ensure clean WiFi re-association..."
        sudo systemctl restart NetworkManager 2>/dev/null || true
    fi

    nm_manage_mesh_interface

    set_current_mode "stopped"
    log_success "Managed LAN recovery complete on $WIFI_INTERFACE"
}

show_mesh_preflight() {
    local freq
    local status_and_reason
    local status
    local reason
    local channel
    local selected
    local candidates

    candidates="$(get_mesh_candidate_frequencies)"
    reset_iw_list_cache

    echo "============================================"
    echo "EGO-Planner-V2 Mesh Preflight"
    echo "============================================"
    echo "Device: $DEVICE_NAME ($DEVICE_TYPE)"
    echo "WiFi Interface: $WIFI_INTERFACE"
    [[ -n "$RADIO2_INTERFACE" ]] && echo "Secondary Radio: $RADIO2_INTERFACE"
    echo "Preferred mesh: ${MESH_PREFERRED_FREQUENCY} MHz (channel ${MESH_PREFERRED_CHANNEL})"
    echo "Candidate Frequencies: $candidates"
    echo ""

    for freq in $candidates; do
        status_and_reason="$(evaluate_frequency_usability "$freq" || true)"
        status="${status_and_reason%%|*}"
        reason="${status_and_reason#*|}"
        channel="$(get_frequency_channel "$freq")"

        if [[ "$status" == "ok" ]]; then
            echo "  ✓ ${freq} MHz (ch ${channel}): usable"
        elif [[ "$reason" == *"no IR"* ]]; then
            echo "  ⚠ ${freq} MHz (ch ${channel}): ${reason}"
            echo "    (join attempt is still allowed if another node is already beaconing)"
        else
            echo "  ✗ ${freq} MHz (ch ${channel}): ${reason}"
        fi
    done

    echo ""
    if selected="$(select_mesh_frequency)"; then
        channel="$(get_frequency_channel "$selected")"
        echo "Selected frequency: ${selected} MHz (ch ${channel})"
        echo "Result: PASS"
        echo "============================================"
        return 0
    fi

    echo "Selected frequency: none"
    echo "Result: FAIL (no usable candidate frequency)"
    echo "============================================"
    return 1
}

preflight_select_mesh_frequency() {
    local freq
    local status_and_reason
    local status
    local reason
    local channel

    reset_iw_list_cache
    log_msg "Running mesh preflight candidate checks on $WIFI_INTERFACE..." >&2

    for freq in $(get_mesh_candidate_frequencies); do
        status_and_reason="$(evaluate_frequency_usability "$freq" || true)"
        status="${status_and_reason%%|*}"
        reason="${status_and_reason#*|}"
        channel="$(get_frequency_channel "$freq")"

        if [[ "$status" == "ok" ]]; then
            log_msg "Preflight: ${freq} MHz (ch ${channel}) is usable" >&2
            echo "$freq"
            return 0
        fi

        if [[ "$reason" == *"no IR"* ]]; then
            log_msg "Preflight: ${freq} MHz (ch ${channel}) has no-IR restriction; will still attempt as joiner" >&2
            echo "$freq"
            return 0
        fi

        log_msg "Preflight: ${freq} MHz (ch ${channel}) rejected (${reason})" >&2
    done

    return 1
}

try_join_mesh_ibss() {
    local frequency=$1
    local join_error
    local join_status

    JOIN_LAST_ERROR=""
    sudo iw dev "$WIFI_INTERFACE" ibss leave 2>/dev/null || true

    if command -v timeout >/dev/null 2>&1; then
        join_error="$(timeout "$MESH_ACTIVATION_TIMEOUT" \
            sudo iw dev "$WIFI_INTERFACE" ibss join "$MESH_NETWORK_ID" "$frequency" 2>&1)"
        join_status=$?
    else
        join_error="$(sudo iw dev "$WIFI_INTERFACE" ibss join "$MESH_NETWORK_ID" "$frequency" 2>&1)"
        join_status=$?
    fi

    if [[ $join_status -eq 0 ]]; then
        sleep 2
        return 0
    fi

    if [[ $join_status -eq 124 ]]; then
        JOIN_LAST_ERROR="mesh join timed out after ${MESH_ACTIVATION_TIMEOUT}s"
        return 1
    fi

    JOIN_LAST_ERROR="$(echo "$join_error" | tr '\n' ' ' | sed 's/[[:space:]]\+/ /g; s/^ //; s/ $//')"
    return 1
}

start_ibss_mode() {
    log_msg "Starting IBSS mode on $DEVICE_NAME..."
    show_dual_radio_hint

    stop_networking

    # Configure interface for IBSS
    sudo ip link set "$WIFI_INTERFACE" down
    sudo iw dev "$WIFI_INTERFACE" set type ibss
    sudo ip link set "$WIFI_INTERFACE" up

    # Join IBSS network
    sudo iw dev "$WIFI_INTERFACE" ibss join "$IBSS_NETWORK_ID" "$IBSS_FREQUENCY"
    sleep 2

    # Assign IP address
    sudo ip addr flush dev "$WIFI_INTERFACE"
    sudo ip addr add "$IBSS_IP/24" dev "$WIFI_INTERFACE"

    # Enable IP forwarding
    sudo sysctl -w net.ipv4.ip_forward=1 &>/dev/null

    set_current_mode "ibss"
    log_success "IBSS mode active: $DEVICE_NAME @ $IBSS_IP"
}

start_mesh_mode() {
    log_msg "Starting mesh mode on $DEVICE_NAME..."
    show_dual_radio_hint

    local selected_frequency
    local candidate_frequency
    local status_and_reason
    local status
    local reason
    local channel

    # Preflight before tearing down mesh radio access.
    if ! selected_frequency="$(preflight_select_mesh_frequency)"; then
        log_error "Mesh preflight failed: no usable candidate frequencies"
        log_error "Run './network_controller.sh preflight' for detailed diagnostics"
        return 1
    fi
    log_success "Preflight selected ${selected_frequency} MHz for first mesh attempt"

    stop_networking

    # Load batman-adv module
    if ! load_batman_module; then
        log_error "Cannot start mesh without batman-adv module"
        recover_managed_mode
        return 1
    fi

    # Configure interface for IBSS (underlying transport for batman-adv)
    if ! sudo ip link set "$WIFI_INTERFACE" down; then
        log_error "Failed to bring down $WIFI_INTERFACE"
        recover_managed_mode
        return 1
    fi
    if ! sudo iw dev "$WIFI_INTERFACE" set type ibss; then
        log_error "Failed to set $WIFI_INTERFACE to IBSS mode"
        recover_managed_mode
        return 1
    fi
    if ! sudo ip link set "$WIFI_INTERFACE" up; then
        log_error "Failed to bring up $WIFI_INTERFACE in IBSS mode"
        recover_managed_mode
        return 1
    fi

    selected_frequency=""
    for candidate_frequency in $(get_mesh_candidate_frequencies); do
        status_and_reason="$(evaluate_frequency_usability "$candidate_frequency" || true)"
        status="${status_and_reason%%|*}"
        reason="${status_and_reason#*|}"
        channel="$(get_frequency_channel "$candidate_frequency")"

        if [[ "$status" != "ok" && "$reason" != *"no IR"* ]]; then
            log_msg "Skipping ${candidate_frequency} MHz (ch ${channel}): ${reason}"
            continue
        fi

        if [[ "$status" != "ok" && "$reason" == *"no IR"* ]]; then
            log_msg "Attempting ${candidate_frequency} MHz (ch ${channel}) despite no-IR restriction (join-only mode)..."
        else
            log_msg "Attempting mesh join on ${candidate_frequency} MHz (ch ${channel})..."
        fi

        if try_join_mesh_ibss "$candidate_frequency"; then
            selected_frequency="$candidate_frequency"
            log_success "Joined mesh IBSS network on ${candidate_frequency} MHz (ch ${channel})"
            break
        fi

        if [[ -n "${JOIN_LAST_ERROR:-}" ]]; then
            log_error "Join failed on ${candidate_frequency} MHz (ch ${channel}): ${JOIN_LAST_ERROR}"
        else
            log_error "Join failed on ${candidate_frequency} MHz (ch ${channel})"
        fi
    done

    if [[ -z "$selected_frequency" ]]; then
        log_error "All mesh frequency attempts failed"
        recover_managed_mode
        return 1
    fi

    # Add interface to batman-adv
    if ! sudo batctl if add "$WIFI_INTERFACE"; then
        log_error "Failed to add $WIFI_INTERFACE to batman-adv"
        recover_managed_mode
        return 1
    fi

    # Bring up bat0 interface
    if ! sudo ip link set "$MESH_INTERFACE" up; then
        log_error "Failed to bring up $MESH_INTERFACE"
        recover_managed_mode
        return 1
    fi

    # Assign mesh IP to bat0
    if ! sudo ip addr flush dev "$MESH_INTERFACE"; then
        log_error "Failed to flush IP addresses on $MESH_INTERFACE"
        recover_managed_mode
        return 1
    fi
    if ! sudo ip addr add "$MESH_IP/24" dev "$MESH_INTERFACE"; then
        log_error "Failed to assign $MESH_IP to $MESH_INTERFACE"
        recover_managed_mode
        return 1
    fi

    # Enable IP forwarding
    sudo sysctl -w net.ipv4.ip_forward=1 &>/dev/null

    set_current_mode "mesh"
    channel="$(get_frequency_channel "$selected_frequency")"
    log_success "Mesh mode active: $DEVICE_NAME @ $MESH_IP (${selected_frequency} MHz / ch ${channel})"

    # Wait for mesh to stabilize
    log_msg "Waiting ${MESH_STABILIZE_TIME}s for mesh stabilization..."
    sleep "$MESH_STABILIZE_TIME"
}

show_status() {
    echo "============================================"
    echo "EGO-Planner-V2 Network Status"
    echo "============================================"
    echo "Device: $DEVICE_NAME ($DEVICE_TYPE)"
    echo "Device ID: $DEVICE_ID"
    echo "Current Mode: $(get_current_mode)"
    echo ""

    echo "---- Interface Status ----"
    if check_interface_exists "$WIFI_INTERFACE"; then
        ip addr show "$WIFI_INTERFACE" 2>/dev/null | head -5
    else
        echo "$WIFI_INTERFACE: NOT FOUND"
    fi
    echo ""

    if [[ -n "$RADIO2_INTERFACE" ]]; then
        echo "---- Secondary Radio Status ----"
        if check_interface_exists "$RADIO2_INTERFACE"; then
            ip addr show "$RADIO2_INTERFACE" 2>/dev/null | head -5
        else
            echo "$RADIO2_INTERFACE: NOT FOUND"
        fi
        echo ""
    fi

    if check_interface_exists "$MESH_INTERFACE"; then
        echo "---- Mesh Interface ----"
        ip addr show "$MESH_INTERFACE" 2>/dev/null | head -5
        echo ""

        echo "---- Mesh Neighbors ----"
        sudo batctl n 2>/dev/null || echo "No neighbors"
        echo ""

        echo "---- Mesh Interfaces ----"
        sudo batctl if 2>/dev/null || echo "No interfaces"
    fi
    echo ""

    echo "---- IP Addresses ----"
    echo "IBSS IP: $IBSS_IP"
    echo "Mesh IP: $MESH_IP"
    [[ -n "$RADIO2_INTERFACE" ]] && echo "Radio2 Interface: $RADIO2_INTERFACE"
    echo "============================================"
}

test_connectivity() {
    echo "Testing connectivity to swarm members..."
    echo ""

    local mode
    mode="$(get_current_mode)"

    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip <<< "$entry"

        if [[ "$id" == "$DEVICE_ID" ]]; then
            echo "$name (ID $id): THIS DEVICE"
            continue
        fi

        if [[ "$mode" == "mesh" ]]; then
            if ping_check "$mesh_ip"; then
                echo "$name (ID $id) @ $mesh_ip: OK"
            else
                echo "$name (ID $id) @ $mesh_ip: UNREACHABLE"
            fi
        elif [[ "$mode" == "ibss" ]]; then
            local ibss_ip="${IBSS_SUBNET}.$((id + 1))"
            if ping_check "$ibss_ip"; then
                echo "$name (ID $id) @ $ibss_ip: OK"
            else
                echo "$name (ID $id) @ $ibss_ip: UNREACHABLE"
            fi
        else
            echo "$name (ID $id): NETWORK NOT ACTIVE"
        fi
    done
}

print_usage() {
    echo "Usage: $0 [command]"
    echo ""
    echo "Commands:"
    echo "  mesh      - Switch to batman-adv mesh mode (192.168.200.x)"
    echo "  ibss      - Switch to legacy IBSS mode (192.168.100.x)"
    echo "  status    - Show current network status"
    echo "  test      - Test connectivity to other nodes"
    echo "  stop      - Stop networking on mesh interface only"
    echo "  preflight - Show read-only mesh frequency diagnostics"
    echo ""
}

main() {
    case "${1:-}" in
        mesh)
            start_mesh_mode
            ;;
        ibss)
            start_ibss_mode
            ;;
        status)
            show_status
            ;;
        test)
            test_connectivity
            ;;
        stop)
            stop_networking
            recover_managed_mode
            ;;
        preflight)
            show_mesh_preflight
            ;;
        *)
            print_usage
            exit 1
            ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
