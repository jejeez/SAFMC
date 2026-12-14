#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Emergency Network Recovery
# Immediately switches back to IBSS mode for reliable connectivity
# Usage: ./emergency_recovery.sh
# =============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/mesh_common.sh"

# Load device-specific configuration
CONFIG_DIR="$SCRIPT_DIR/../configs"
if [[ -f "$CONFIG_DIR/local_config.conf" ]]; then
    source "$CONFIG_DIR/local_config.conf"
else
    # Emergency fallback - try to detect interface
    WIFI_INTERFACE=$(ip link | grep -oP 'wl\w+' | head -1)
    DEVICE_NAME="Unknown"
    DEVICE_ID=99
    IBSS_IP="192.168.100.99"
fi

echo "============================================"
echo "EMERGENCY NETWORK RECOVERY"
echo "============================================"
echo ""
echo "Device: $DEVICE_NAME"
echo "This will immediately switch to IBSS mode."
echo ""

log_msg "EMERGENCY RECOVERY initiated on $DEVICE_NAME"

# Stop mesh networking
echo "[1/4] Stopping mesh networking..."
if check_interface_exists "$MESH_INTERFACE"; then
    sudo ip link set "$MESH_INTERFACE" down 2>/dev/null || true
    sudo batctl if del "$WIFI_INTERFACE" 2>/dev/null || true
    log_msg "Mesh interface removed"
fi

# Bring down wifi
echo "[2/4] Resetting WiFi interface..."
sudo ip link set "$WIFI_INTERFACE" down 2>/dev/null || true
sudo iw dev "$WIFI_INTERFACE" ibss leave 2>/dev/null || true
sleep 1

# Configure for IBSS
echo "[3/4] Configuring IBSS mode..."
sudo iw dev "$WIFI_INTERFACE" set type ibss
sudo ip link set "$WIFI_INTERFACE" up
sudo iw dev "$WIFI_INTERFACE" ibss join "$IBSS_NETWORK_ID" "$IBSS_FREQUENCY"
sleep 2

# Assign IBSS IP
echo "[4/4] Assigning IP address..."
sudo ip addr flush dev "$WIFI_INTERFACE"
sudo ip addr add "$IBSS_IP/24" dev "$WIFI_INTERFACE"

# Enable IP forwarding
sudo sysctl -w net.ipv4.ip_forward=1 &>/dev/null

# Update state
set_current_mode "ibss"

echo ""
echo "============================================"
echo "RECOVERY COMPLETE"
echo "============================================"
echo "Mode: IBSS"
echo "IP: $IBSS_IP"
echo "Network: $IBSS_NETWORK_ID"
echo ""
echo "Test connectivity with:"
echo "  ping 192.168.100.1   # Drone 0"
echo "  ping 192.168.100.2   # Drone 1"
echo "  ping 192.168.100.3   # Drone 2"
echo "============================================"

log_success "Emergency recovery complete - IBSS mode @ $IBSS_IP"
