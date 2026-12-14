#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Mesh Network Status
# Check mesh connectivity and status for all swarm members
# Usage: ./mesh_status.sh
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../core/mesh_common.sh"

# Load device configuration
if [[ -f "$SCRIPT_DIR/../configs/local_config.conf" ]]; then
    source "$SCRIPT_DIR/../configs/local_config.conf"
fi

echo "============================================"
echo "EGO-Planner-V2 Mesh Network Status"
echo "============================================"
echo "Timestamp: $(date)"
echo "Device: ${DEVICE_NAME:-Unknown}"
echo "Mode: $(get_current_mode)"
echo ""

# Check batman-adv module
echo "---- Batman-adv Status ----"
if check_batman_module; then
    echo "Module: LOADED"
else
    echo "Module: NOT LOADED"
fi

# Check bat0 interface
if check_interface_exists "$MESH_INTERFACE"; then
    echo "Interface: $MESH_INTERFACE UP"
    local_ip=$(ip addr show "$MESH_INTERFACE" 2>/dev/null | grep "inet " | awk '{print $2}' | cut -d'/' -f1)
    echo "Local IP: ${local_ip:-N/A}"
else
    echo "Interface: $MESH_INTERFACE NOT FOUND"
fi
echo ""

# Show mesh interfaces
echo "---- Mesh Interfaces ----"
sudo batctl if 2>/dev/null || echo "  (none)"
echo ""

# Show mesh neighbors (direct links)
echo "---- Mesh Neighbors (Direct Links) ----"
sudo batctl n 2>/dev/null || echo "  (none)"
echo ""

# Show originator table (routing)
echo "---- Mesh Routing Table ----"
sudo batctl o 2>/dev/null | head -15 || echo "  (none)"
echo ""

# Ping test to all drones
echo "---- Drone Connectivity ----"
echo ""

for entry in "${DRONE_REGISTRY[@]}"; do
    IFS=':' read -r id name mesh_ip ssh_user lan_ip <<< "$entry"

    if [[ "$id" == "${DEVICE_ID:-}" ]]; then
        echo "$name (ID $id) @ $mesh_ip: THIS DEVICE"
        continue
    fi

    echo -n "$name (ID $id) @ $mesh_ip: "

    # Ping and measure latency
    result=$(ping -c 3 -W 2 "$mesh_ip" 2>&1)

    if echo "$result" | grep -q "3 received"; then
        latency=$(echo "$result" | grep "rtt" | awk -F'/' '{print $5}')
        echo "OK (${latency}ms avg)"
    elif echo "$result" | grep -q "received"; then
        packets=$(echo "$result" | grep -oP '\d+ received' | awk '{print $1}')
        echo "DEGRADED ($packets/3 packets)"
    else
        echo "UNREACHABLE"
    fi
done

echo ""

# Check GCS
echo "---- GCS Status ----"
gcs_ip="${MESH_SUBNET}.20"
echo -n "GCS @ $gcs_ip: "
if ping_check "$gcs_ip"; then
    echo "OK"
else
    if [[ "${MESH_IP:-}" == "$gcs_ip" ]]; then
        echo "THIS DEVICE"
    else
        echo "UNREACHABLE"
    fi
fi

echo ""
echo "============================================"
echo "UDP Ports for EGO-Planner-V2:"
echo "  Trajectory Exchange: 8081 (swarm_bridge)"
echo "  Telemetry (AeroView): 5555 (swarm_comm)"
echo "============================================"
