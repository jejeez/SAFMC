#!/bin/bash
# =============================================================================
# EGO-Planner-V2 cloned drone personalization helper
#
# Usage:
#   sudo ./personalize_cloned_drone.sh --drone-id <0-5>
#
# This script is intended to be run on a freshly booted SSD clone before the
# drone joins the shared LAN or mesh. It assigns the correct per-drone config,
# hostname, machine identity, SSH host keys, and optional Radio 2 static IP.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EGO_PATH="$(cd "$SCRIPT_DIR/../.." && pwd)"
CONFIG_DIR="$EGO_PATH/network_scripts/configs"
LOCAL_CONFIG="$CONFIG_DIR/local_config.conf"

TARGET_DRONE_ID=""
TARGET_HOSTNAME=""
TARGET_LAN_IP=""
TARGET_MESH_IP=""
TARGET_IBSS_IP=""
TARGET_CONFIG=""

die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "  $*"; }
ok() { echo "  ✓ $*"; }

usage() {
    cat <<'EOF'
Usage:
  sudo ./personalize_cloned_drone.sh --drone-id <0-5>

Example:
  sudo ./personalize_cloned_drone.sh --drone-id 4
EOF
}

require_root() {
    [[ $EUID -eq 0 ]] || die "This script must be run as root (use sudo)"
}

parse_args() {
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --drone-id)
                shift
                [[ $# -gt 0 ]] || die "--drone-id requires a value"
                TARGET_DRONE_ID="$1"
                ;;
            -h|--help)
                usage
                exit 0
                ;;
            *)
                die "Unknown argument: $1"
                ;;
        esac
        shift
    done

    [[ -n "$TARGET_DRONE_ID" ]] || die "Missing required --drone-id"
    [[ "$TARGET_DRONE_ID" =~ ^[0-5]$ ]] || die "--drone-id must be between 0 and 5"
}

derive_identity() {
    TARGET_HOSTNAME="drone${TARGET_DRONE_ID}"
    TARGET_LAN_IP="192.168.0.$((100 + TARGET_DRONE_ID))"
    TARGET_MESH_IP="192.168.200.$((TARGET_DRONE_ID + 1))"
    TARGET_IBSS_IP="192.168.100.$((TARGET_DRONE_ID + 1))"
    TARGET_CONFIG="$CONFIG_DIR/drone${TARGET_DRONE_ID}.conf"

    [[ -f "$TARGET_CONFIG" ]] || die "Config file not found: $TARGET_CONFIG"
}

capture_interface_overrides() {
    CURRENT_WIFI_INTERFACE=""
    CURRENT_RADIO2_INTERFACE=""

    if [[ -f "$LOCAL_CONFIG" ]]; then
        # shellcheck disable=SC1090
        source "$LOCAL_CONFIG"
        CURRENT_WIFI_INTERFACE="${WIFI_INTERFACE:-}"
        CURRENT_RADIO2_INTERFACE="${RADIO2_INTERFACE:-}"
    fi
}

apply_config() {
    cp "$TARGET_CONFIG" "$LOCAL_CONFIG"
    ok "Copied $(basename "$TARGET_CONFIG") to local_config.conf"

    if [[ -n "${CURRENT_WIFI_INTERFACE:-}" ]]; then
        sed -i "s/^export WIFI_INTERFACE=.*/export WIFI_INTERFACE=\"${CURRENT_WIFI_INTERFACE}\"/" "$LOCAL_CONFIG"
        ok "Preserved mesh WiFi interface: ${CURRENT_WIFI_INTERFACE}"
    fi

    if [[ -n "${CURRENT_RADIO2_INTERFACE:-}" ]]; then
        sed -i "s/^export RADIO2_INTERFACE=.*/export RADIO2_INTERFACE=\"${CURRENT_RADIO2_INTERFACE}\"/" "$LOCAL_CONFIG"
        ok "Preserved Radio 2 interface: ${CURRENT_RADIO2_INTERFACE}"
    fi

    # shellcheck disable=SC1090
    source "$LOCAL_CONFIG"
}

update_hostname() {
    hostnamectl set-hostname "$TARGET_HOSTNAME"
    printf "%s\n" "$TARGET_HOSTNAME" > /etc/hostname

    if grep -q '^127\.0\.1\.1[[:space:]]' /etc/hosts; then
        sed -i "s/^127\.0\.1\.1[[:space:]].*/127.0.1.1 ${TARGET_HOSTNAME}/" /etc/hosts
    else
        printf "127.0.1.1 %s\n" "$TARGET_HOSTNAME" >> /etc/hosts
    fi

    ok "Updated hostname to ${TARGET_HOSTNAME}"
}

regenerate_machine_identity() {
    rm -f /var/lib/dbus/machine-id
    : > /etc/machine-id
    systemd-machine-id-setup

    if command -v dbus-uuidgen >/dev/null 2>&1; then
        dbus-uuidgen --ensure=/var/lib/dbus/machine-id
    fi

    ok "Regenerated machine identity"
}

regenerate_ssh_host_keys() {
    rm -f /etc/ssh/ssh_host_*
    ssh-keygen -A
    ok "Regenerated SSH host keys"
}

install_wifi_udev_rule() {
    local udev_rule="/etc/udev/rules.d/70-swarm-wifi.rules"

    cat > "$udev_rule" <<'EOF'
# EGO-Planner-V2: pin USB WiFi (external LAN adapter) to wlan1.
# The built-in mesh radio gets wlan0 by default.
# This rule is generic — no MAC addresses needed, works on any swarm drone.
SUBSYSTEM=="net", ACTION=="add", SUBSYSTEMS=="usb", KERNEL=="wlan*", NAME="wlan1"
EOF

    udevadm control --reload-rules
    ok "Installed WiFi udev rule: USB adapter → wlan1, built-in → wlan0"
}

install_mesh_service() {
    local installer="$SCRIPT_DIR/install_mesh_service.sh"
    [[ -f "$installer" ]] || { info "install_mesh_service.sh not found, skipping"; return; }
    bash "$installer"
}

setup_mesh_chrony() {
    local installer="$SCRIPT_DIR/setup_mesh_chrony.sh"
    [[ -f "$installer" ]] || { info "setup_mesh_chrony.sh not found, skipping"; return; }
    bash "$installer"
}

setup_mesh_internet() {
    local installer="$SCRIPT_DIR/setup_mesh_internet.sh"
    [[ -f "$installer" ]] || { info "setup_mesh_internet.sh not found, skipping"; return; }
    bash "$installer"
}

update_radio2_connection() {
    if ! command -v nmcli >/dev/null 2>&1; then
        info "nmcli not found; skipping optional aeromaze-supervisor update"
        return
    fi

    if ! nmcli -t -f NAME connection show | grep -Fxq "aeromaze-supervisor"; then
        info "aeromaze-supervisor connection not present; skipping optional Radio 2 update"
        return
    fi

    nmcli connection modify "aeromaze-supervisor" \
        ipv4.method manual \
        ipv4.addresses "${TARGET_LAN_IP}/24" \
        ipv4.never-default yes \
        connection.autoconnect yes

    if [[ -n "${RADIO2_INTERFACE:-}" ]]; then
        nmcli connection modify "aeromaze-supervisor" connection.interface-name "${RADIO2_INTERFACE}"
    fi

    nmcli connection reload
    ok "Updated aeromaze-supervisor static IP to ${TARGET_LAN_IP}/24"
}

print_summary() {
    echo ""
    echo "Personalization complete for ${TARGET_HOSTNAME}"
    echo "  Drone ID:    ${TARGET_DRONE_ID}"
    echo "  LAN IP:      ${TARGET_LAN_IP}"
    echo "  Mesh IP:     ${TARGET_MESH_IP}"
    echo "  IBSS IP:     ${TARGET_IBSS_IP}"
    echo "  Config:      ${TARGET_CONFIG}"
    echo "  Hostname:    ${TARGET_HOSTNAME}"
    echo "  WiFi iface:  ${WIFI_INTERFACE:-unknown}"
    echo "  Radio2 iface:${RADIO2_INTERFACE:-unset}"
    echo ""
    echo "Required next step: reboot this drone before connecting another unpersonalized clone."
}

main() {
    require_root
    parse_args "$@"
    derive_identity

    echo "============================================"
    echo "EGO-Planner-V2 cloned drone personalization"
    echo "============================================"
    echo "Target drone ID: ${TARGET_DRONE_ID}"
    echo "Target hostname: ${TARGET_HOSTNAME}"
    echo ""

    capture_interface_overrides
    apply_config
    update_hostname
    regenerate_machine_identity
    regenerate_ssh_host_keys
    install_wifi_udev_rule
    install_mesh_service
    setup_mesh_chrony
    setup_mesh_internet
    update_radio2_connection
    print_summary
}

main "$@"
