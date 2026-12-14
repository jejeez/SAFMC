#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Mesh Chrony Setup
# Configures chrony for mesh-based clock synchronisation:
#   - Drones  → sync to the GCS (192.168.200.20) or gcs_tiny, the GCS laptop
#               (192.168.200.21), as local NTP server
#   - GCS     → serve time to all drones over the mesh subnet (gcs_tiny too)
#
# Usage (run as root or with sudo):
#   sudo ./setup_mesh_chrony.sh            # install
#   sudo ./setup_mesh_chrony.sh --uninstall  # remove
#
# Must be run after local_config.conf is in place.
# Run once per device. Re-running replaces the block, so it also updates an older install.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EGO_PATH="$(cd "$SCRIPT_DIR/../.." && pwd)"
CONFIG_DIR="$EGO_PATH/network_scripts/configs"

CHRONY_CONF="/etc/chrony/chrony.conf"
CHRONY_CONF_BACKUP="/etc/chrony/chrony.conf.pre-swarm"
MARKER_BEGIN="# BEGIN EGO-Planner-V2 mesh chrony"
MARKER_END="# END EGO-Planner-V2 mesh chrony"

# ---- Helpers ----

die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "  $*"; }
ok() { echo "  ✓ $*"; }

check_root() {
    [[ $EUID -eq 0 ]] || die "This script must be run as root (use sudo)"
}

load_config() {
    local config_file="$CONFIG_DIR/local_config.conf"
    [[ -f "$config_file" ]] || die "No local_config.conf found at $config_file
  Run install_mesh_service.sh first, or copy the appropriate drone/gcs config."
    # shellcheck source=/dev/null
    source "$config_file"
}

already_installed() {
    grep -qF "$MARKER_BEGIN" "$CHRONY_CONF" 2>/dev/null
}

# ---- Uninstall ----

do_uninstall() {
    echo "Removing EGO-Planner-V2 chrony config..."

    if ! already_installed; then
        info "No EGO-Planner-V2 chrony config found, nothing to remove"
        return 0
    fi

    # Remove the marked block using sed
    sed -i "/$MARKER_BEGIN/,/$MARKER_END/d" "$CHRONY_CONF"
    ok "Removed mesh chrony config block from $CHRONY_CONF"

    systemctl restart chrony 2>/dev/null || systemctl restart chronyd 2>/dev/null || true
    ok "Restarted chrony"

    echo ""
    echo "Chrony mesh config removed. Drones will no longer sync to GCS."
    if [[ -f "$CHRONY_CONF_BACKUP" ]]; then
        echo "Original backup is at: $CHRONY_CONF_BACKUP"
    fi
}

# ---- Install ----

build_drone_block() {
    cat <<EOF
$MARKER_BEGIN
# Sync to a GCS as local NTP source over the mesh subnet (no internet required):
# the GCS on .20 or gcs_tiny, the GCS laptop, on .21, whichever is on the mesh.
# makestep 1.0 3: step clock if offset > 1s for first 3 updates (handles
# the 6-7s boot drift before first sync).
server 192.168.200.20 iburst prefer
server 192.168.200.21 iburst prefer
makestep 1.0 3
$MARKER_END
EOF
}

build_gcs_block() {
    cat <<EOF
$MARKER_BEGIN
# Serve time to drones over the mesh subnet (192.168.200.0/24).
# local stratum 10: act as time source even when upstream NTP is unreachable
# (mesh network has no internet access).
local stratum 10
allow 192.168.200.0/24
$MARKER_END
EOF
}

do_install() {
    load_config

    echo "Configuring mesh chrony on $DEVICE_NAME ($DEVICE_TYPE)..."
    echo ""

    [[ -f "$CHRONY_CONF" ]] || die "$CHRONY_CONF not found. Is chrony installed?
  Install with: sudo apt install chrony"

    # Replace an existing block, so re-running updates an older install (e.g. one
    # from before gcs_tiny).
    if already_installed; then
        sed -i "/$MARKER_BEGIN/,/$MARKER_END/d" "$CHRONY_CONF"
        ok "Removed the old mesh chrony block from $CHRONY_CONF (re-applying)"
    fi

    # Backup
    if [[ ! -f "$CHRONY_CONF_BACKUP" ]]; then
        cp "$CHRONY_CONF" "$CHRONY_CONF_BACKUP"
        ok "Backed up $CHRONY_CONF → $CHRONY_CONF_BACKUP"
    else
        ok "Backup already exists at $CHRONY_CONF_BACKUP"
    fi

    # Append the appropriate block
    case "$DEVICE_TYPE" in
        Jetson)
            build_drone_block >> "$CHRONY_CONF"
            ok "Configured drone chrony: will sync from GCS (192.168.200.20) or gcs_tiny (192.168.200.21) over mesh"
            ;;
        GroundStation)
            build_gcs_block >> "$CHRONY_CONF"
            ok "Configured GCS chrony: serving time to 192.168.200.0/24"
            ;;
        *)
            die "Unknown DEVICE_TYPE '$DEVICE_TYPE' in local_config.conf (expected Jetson or GroundStation)"
            ;;
    esac

    # Restart chrony
    if systemctl restart chrony 2>/dev/null || systemctl restart chronyd 2>/dev/null; then
        ok "Restarted chrony"
    else
        info "Warning: could not restart chrony — restart it manually: sudo systemctl restart chrony"
    fi

    echo ""
    if [[ "$DEVICE_TYPE" == "GroundStation" ]]; then
        echo "Done. After mesh is active, verify drones are syncing:"
        echo "  chronyc clients          # shows connected drone IPs"
        echo "  chronyc tracking         # shows this machine's sync status"
    else
        echo "Done. After mesh is active and clock syncs, verify with:"
        echo "  chronyc sources          # should show 192.168.200.20 or .21 as preferred"
        echo "  chronyc tracking         # should show offset < 0.1s"
    fi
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
