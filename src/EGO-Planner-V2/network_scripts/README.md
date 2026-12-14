# EGO-Planner-V2 Mesh Network Scripts

This directory contains scripts for deploying EGO-Planner-V2 on a batman-adv mesh network for real-world drone swarm operations.

## Network Architecture

```
┌─────────────────────────────────────────────────────┐
│           Batman-adv Mesh Network                   │
│           Subnet: 192.168.200.0/24                  │
│           Port 8081: Trajectory Exchange            │
└─────────────────────────────────────────────────────┘
         │              │              │              │
    ┌────▼────┐    ┌────▼────┐    ┌────▼────┐    ┌────▼────┐
    │  Drone 0  │    │  Drone 1 │    │  Drone 2 │    │   GCS   │
    │ ID: 0   │    │  ID: 1  │    │  ID: 2  │    │ ID: 999 │
    │ .200.1  │    │  .200.2 │    │  .200.3 │    │ .200.20 │
    └─────────┘    └─────────┘    └─────────┘    └─────────┘
```

## Drone Registry

| drone_id | Name   | Mesh IP        | IBSS IP (fallback) | Device |
|----------|--------|----------------|-------------------|--------|
| 0        | Drone 0  | 192.168.200.1  | 192.168.100.1     | NUC    |
| 1        | Drone 1 | 192.168.200.2  | 192.168.100.2     | Jetson |
| 2        | Drone 2 | 192.168.200.3  | 192.168.100.3     | -      |
| 999      | GCS    | 192.168.200.20 | 192.168.100.10    | -      |

## Directory Structure

```
network_scripts/
├── configs/
│   ├── drone0.conf      # Drone 0 (NUC) configuration
│   ├── drone1.conf     # Drone 1 (Jetson) configuration
│   ├── drone2.conf     # Drone 2 configuration
│   └── gcs.conf        # Ground Control Station
├── core/
│   ├── mesh_common.sh         # Shared constants and functions
│   ├── network_controller.sh  # Main mesh/IBSS controller
│   └── emergency_recovery.sh  # Emergency fallback to IBSS
├── deployment/
│   ├── activate_swarm_mesh.sh # Activate mesh on all drones (from GCS)
│   └── mesh_status.sh         # Check mesh connectivity
└── README.md
```

## Quick Start

### 1. Device Setup (One-Time)

On each drone and GCS, copy the appropriate config file:

```bash
# On Drone 0 (NUC):
cd ~/EGO-Planner-V2/network_scripts/configs
cp drone0.conf local_config.conf

# On Drone 1 (Jetson):
cp drone1.conf local_config.conf

# On Drone 2:
cp drone2.conf local_config.conf

# On GCS:
cp gcs.conf local_config.conf
```

Verify the WiFi interface name matches your hardware:
```bash
ip link show | grep -E "wlan|wlo|wlp"
# Edit local_config.conf if different
```

### 2. Activate Mesh Network (From GCS)

```bash
cd ~/EGO-Planner-V2/network_scripts/deployment
./activate_swarm_mesh.sh
```

This will:
1. SSH to each drone and activate mesh mode
2. Wait for network stabilization
3. Switch GCS to mesh mode
4. Verify connectivity to all drones

### 3. Launch EGO Planner

On each drone:
```bash
# Set ROS environment
export ROS_MASTER_URI=http://192.168.200.X:11311
export ROS_IP=192.168.200.X
source ~/catkin_ws/devel/setup.bash

# Launch planner
roslaunch ego_planner drone_mesh.launch drone_id:=X
```

On GCS (for RViz monitoring):
```bash
export ROS_MASTER_URI=http://192.168.200.20:11311
export ROS_IP=192.168.200.20
roslaunch ego_planner gcs_mesh.launch
```

### 4. Monitor with AeroView

```bash
# Terminal 1: Backend
cd ~/aeroview/aeroview-dashboard/src/backend
python gcs_server.py

# Terminal 2: Frontend
cd ~/aeroview/aeroview-dashboard
npm run dev
# Open http://localhost:8080
```

## Manual Commands

### Switch Network Modes

```bash
cd ~/EGO-Planner-V2/network_scripts/core

# Switch to mesh mode
./network_controller.sh mesh

# Switch to IBSS mode (fallback)
./network_controller.sh ibss

# Check status
./network_controller.sh status

# Test connectivity
./network_controller.sh test

# Stop networking
./network_controller.sh stop
```

### Check Mesh Status

```bash
cd ~/EGO-Planner-V2/network_scripts/deployment
./mesh_status.sh
```

### Emergency Recovery

If mesh fails and you lose connectivity:
```bash
cd ~/EGO-Planner-V2/network_scripts/core
./emergency_recovery.sh
```

This immediately switches back to IBSS mode.

## GCS Laptop (gcs_tiny)

gcs_tiny is the GCS laptop on `192.168.200.21`. Its onboard WiFi runs the mesh; a USB WiFi
adapter keeps its own internet, which the drones borrow over the mesh (see below). Its config
is backed up as `configs/gcs_tiny.conf`. To set a laptop up as gcs_tiny again:

```bash
# Copy network_scripts from a drone, without that drone's own config
# (drone5: 192.168.0.105 over the router, or 192.168.200.6 over the mesh)
rsync -a --exclude local_config.conf --exclude benchmarks --exclude tests \
  swarm@192.168.0.105:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts ~/Desktop/meshactivate/
cd ~/Desktop/meshactivate/network_scripts
cp configs/gcs_tiny.conf configs/local_config.conf  # check WIFI_INTERFACE / RADIO2_INTERFACE with: ip -br link
sudo apt install batctl iw chrony
sudo ./core/network_controller.sh mesh             # join the mesh; at every boot: sudo ./deployment/install_mesh_service.sh
sudo ./deployment/setup_mesh_chrony.sh             # serve time to the drones
sudo ./deployment/setup_mesh_internet.sh           # share its internet with the drones (mesh-gateway.service)
```

The laptop's own WiFi profiles (passwords) are not kept here.

## Internet over the Mesh

A drone keeps internet (VSCode Remote, AI tools, git, apt) when its own uplink (USB WiFi
`wlan1`) is unplugged or offline, by borrowing the GCS laptop's internet over the mesh.
Run once on each drone and on the GCS, after `local_config.conf` is in place:

```bash
sudo ./network_scripts/deployment/setup_mesh_internet.sh              # install
sudo ./network_scripts/deployment/setup_mesh_internet.sh --uninstall  # remove
```

- **Drone:** adds `default via $MESH_INTERNET_GW dev bat0 metric 900` each time
  `swarm-mesh.service` starts, plus fallback DNS (8.8.8.8, 1.1.1.1). `wlan1`'s default route
  (metric 600) wins whenever it is up and online.
- **GCS:** installs `mesh-gateway.service`, which NATs `192.168.200.0/24` out of the GCS's
  own internet connection.

`MESH_INTERNET_GW` in `core/mesh_common.sh` is the GCS the drones use: gcs_tiny on
`192.168.200.21`. To use the GCS on `.20`, change it there and re-run the script on every drone.

## Batman-adv Commands

```bash
# Show mesh neighbors (direct links)
sudo batctl n

# Show routing table (all reachable nodes)
sudo batctl o

# Show mesh interfaces
sudo batctl if

# Show mesh statistics
sudo batctl s
```

## Network Ports

| Port | Protocol | Purpose                    |
|------|----------|----------------------------|
| 8081 | UDP      | EGO trajectory exchange    |
| 5555 | UDP      | AeroView telemetry         |
| 8000 | TCP      | AeroView backend WebSocket |

## Troubleshooting

### "batman-adv module not loaded"
```bash
sudo modprobe batman-adv
```

### "Interface not found"
Check your WiFi interface name:
```bash
ip link show
# Update WIFI_INTERFACE in local_config.conf
```

### "No mesh neighbors"
1. Verify all drones are on the same channel (6 / 2437 MHz)
2. Check WiFi signal strength
3. Ensure all devices joined same mesh network ID

### "Cannot reach drone via SSH"
1. Check LAN IP is correct in config
2. Verify SSH key is authorized
3. Try IBSS mode first for recovery

## Adding New Drones

1. Create new config file:
```bash
cp configs/drone2.conf configs/drone_X.conf
# Edit DEVICE_ID, DEVICE_NAME, IPs
```

2. Update `core/mesh_common.sh`:
```bash
export DRONE_REGISTRY=(
    # ... existing entries ...
    "X:DroneName:192.168.200.Y:username:192.168.0.Z"
)
```

3. Update AeroView drone registry (if using)
