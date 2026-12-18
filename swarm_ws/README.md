# swarm_ws

ROS 2 Jazzy workspace for a Raspberry Pi 5 drone (SAFMC 2027): LiDAR odometry, planners, flight
controller, drivers, flight scripts and the exploration layer.

| Part | Path | What it is |
|---|---|---|
| Exploration layer | `src/fsm_safmc_swarm` (**submodule**) | chooses where to look; see its own README |
| LiDAR odometry | `src/FAST_LIO` | FAST-LIO for the Livox MID-360L, with the flight-controller frame output |
| LiDAR driver | `src/livox_ros_driver2`, `deps/Livox-SDK2` | Livox driver and SDK |
| Planners | `src/ego_planner` (used), `src/epic_planner` | |
| Controller | `src/px4ctrl` | RC-switched controller on top of PX4 (through MAVROS) |
| Messages, shim | `src/quadrotor_msgs`, `src/traj_utils`, `src/ros1_compat` | |
| Scripts | `scripts/` | start and stop the stack, calibration, bench tests |
| Settings | `config/` | `drone_config.yaml` (`drone_id`), MAVROS plugin lists |

## Get it

```bash
git clone --recurse-submodules https://github.com/1007san/swarm_ws.git ~/swarm_ws
# already cloned without submodules:
git -C ~/swarm_ws submodule update --init
```

The scripts expect the workspace at `~/swarm_ws`.

## Build

Install the Livox SDK once (CMake: build `deps/Livox-SDK2`, then `sudo make install`). Then, **without**
sourcing any other workspace:

```bash
source /opt/ros/jazzy/setup.bash && cd ~/swarm_ws
MAKEFLAGS=-j2 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
```

Full parallelism runs out of memory on the Pi (the compiler gets killed).

MAVROS is not part of this repo (`scripts/px4.sh` uses the apt package, or `~/mavros_ws` if asked to).
The camera detector expects a Python environment at `~/aruco_venv` and a calibration file in `~/calib/`.

## Scripts

| Script | Does |
|---|---|
| `lio.sh` | LiDAR driver + FAST-LIO |
| `px4.sh` | MAVROS |
| `fsm.sh` | px4ctrl (refuses if FAST-LIO is not giving the flight-controller frame) |
| `planner.sh` / `planner.sh goals` | EGO-Planner on preset waypoints / on goals from the explorer |
| `aruco.sh` | ArUco detector on the USB camera |
| `mapping.sh` | bench: LIO, detector and `map_node` |
| `safmc.sh` | bench: the whole exploration stack, without MAVROS and px4ctrl |
| `takeoff.sh`, `execute.sh`, `land.sh`, `marker_land.sh` | **flight**: these command the drone |
| `byebye.sh` | stop the stack and restore system settings |

## Safety

- `takeoff.sh` **arms** the drone. Bench work is done with props off and px4ctrl not running.
- Another computer on the same network and ROS domain can exchange messages with this one. For bench
  work: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The flight scripts do not set this.

## Known faults

- **EGO-Planner can freeze** in its path optimiser (`traj_opt/include/optimizer/lbfgs.hpp`: the step
  counter only advances when `ys > DBL_EPSILON`, so the 200-step limit can be bypassed). Seen in 2 of 3
  bench runs with goals. Not fixed. Affects preset-waypoint flights too (same code).
- The Pi runs at 81-82 °C on the bench without a fan while the full stack is up.

## Third-party code

Stored as plain files, with local changes. FAST-LIO's demo media are left out.

| Component | Taken from | Commit |
|---|---|---|
| FAST-LIO | hku-mars/FAST_LIO, branch `ROS2` | `cc3c9e8` |
| ikd-Tree | hku-mars/ikd-Tree | `e2e3f4e` |
| livox_ros_driver2 | Livox-SDK/livox_ros_driver2 | `2144554` |
| Livox-SDK2 | Livox-SDK/Livox-SDK2 | `c0796f0` |

FAST-LIO, the driver and the SDK keep their licence files; the ikd-Tree copy came without one.
