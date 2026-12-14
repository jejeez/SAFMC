#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Swarm Mesh Service Installer
# Installs swarm-mesh.service as a systemd unit so drones auto-join mesh on boot.
#
# Usage (run as root or with sudo on each drone):
#   sudo ./install_mesh_service.sh            # install
#   sudo ./install_mesh_service.sh --uninstall  # remove
#
# From GCS, deploy to all drones at once:
#   for ip in 192.168.0.100 192.168.0.101 192.168.0.102; do
#     ssh swarm@$ip "cd ~/aeromaze/planner_ws/src/EGO-Planner-V2 && sudo ./network_scripts/deployment/install_mesh_service.sh"
#   done
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EGO_PATH="$(cd "$SCRIPT_DIR/../.." && pwd)"
SERVICE_TEMPLATE="$SCRIPT_DIR/swarm-mesh.service"
SERVICE_DEST="/etc/systemd/system/swarm-mesh.service"
SERVICE_NAME="swarm-mesh"

# ---- Helpers ----

die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "  $*"; }
ok() { echo "  ✓ $*"; }

check_root() {
    if [[ $EUID -ne 0 ]]; then
        die "This script must be run as root (use sudo)"
    fi
}

# ---- Uninstall ----

do_uninstall() {
    echo "Uninstalling $SERVICE_NAME service..."

    if systemctl is-active --quiet "$SERVICE_NAME" 2>/dev/null; then
        info "Stopping $SERVICE_NAME..."
        systemctl stop "$SERVICE_NAME" || true
    fi

    if systemctl is-enabled --quiet "$SERVICE_NAME" 2>/dev/null; then
        info "Disabling $SERVICE_NAME..."
        systemctl disable "$SERVICE_NAME" || true
    fi

    if [[ -f "$SERVICE_DEST" ]]; then
        rm -f "$SERVICE_DEST"
        systemctl daemon-reload
        ok "Removed $SERVICE_DEST"
    else
        info "$SERVICE_DEST not found, nothing to remove"
    fi

    echo ""
    echo "Service uninstalled. Mesh will no longer auto-start on boot."
}

# ---- Install ----

do_install() {
    echo "Installing EGO-Planner-V2 auto-mesh service..."
    echo "  EGO_PATH: $EGO_PATH"
    echo ""

    # 1. Validate prerequisites
    [[ -f "$SERVICE_TEMPLATE" ]] || die "Service template not found: $SERVICE_TEMPLATE"

    local config_file="$EGO_PATH/network_scripts/configs/local_config.conf"
    if [[ ! -f "$config_file" ]]; then
        die "No local_config.conf found at $config_file
  Copy the appropriate drone config first, e.g.:
    cp $EGO_PATH/network_scripts/configs/drone0.conf $config_file"
    fi
    ok "local_config.conf present"

    local controller="$EGO_PATH/network_scripts/core/network_controller.sh"
    [[ -f "$controller" ]] || die "network_controller.sh not found: $controller"
    [[ -x "$controller" ]] || chmod +x "$controller"
    ok "network_controller.sh executable"

    # 2. Ensure batman-adv loads at boot
    if ! grep -q "^batman-adv" /etc/modules 2>/dev/null; then
        echo "batman-adv" >> /etc/modules
        ok "Added batman-adv to /etc/modules"
    else
        ok "batman-adv already in /etc/modules"
    fi

    # 3. Generate service file with correct EGO_PATH
    sed "s|@@EGO_PATH@@|${EGO_PATH}|g" "$SERVICE_TEMPLATE" > "$SERVICE_DEST"
    ok "Installed $SERVICE_DEST"

    # 4. Enable the service
    systemctl daemon-reload
    systemctl enable "$SERVICE_NAME"
    ok "Enabled $SERVICE_NAME (will start on next boot)"

    # 5. Show result
    echo ""
    echo "Done. To verify or control the service:"
    echo "  sudo systemctl status $SERVICE_NAME"
    echo "  sudo systemctl start  $SERVICE_NAME   # start mesh now without rebooting"
    echo "  sudo systemctl stop   $SERVICE_NAME   # stop mesh and restore managed WiFi"
    echo "  sudo journalctl -u    $SERVICE_NAME   # view service logs"
    echo "  cat /tmp/mesh_activation.log          # view mesh activation output"
    echo ""
    echo "To start mesh immediately (no reboot required):"
    echo "  sudo systemctl start $SERVICE_NAME"
}

# ---- Main ----

check_root

case "${1:-}" in
    --uninstall|-u)
        do_uninstall
        ;;
    ""|--install)
        do_install
        ;;
    *)
        echo "Usage: sudo $0 [--install|--uninstall]"
        exit 1
        ;;
esac
