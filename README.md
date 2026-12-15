# swarm_ws (branch `noetic`)

ROS 1 Noetic workspace for the SAFMC drones (Ubuntu 20.04, Jetson Orin NX), cloned at `~/SAFMC/swarm_ws`.
Branch `main` is the ROS 2 Jazzy workspace for the Raspberry Pi 5 drone; this branch replaces its ROS 2
packages with the ROS 1 code these drones already fly, copied from `~/aeromaze` (2026-12-15, aeromaze
`1cb9c68` plus its uncommitted changes on drone0: the SAFMC route in `ego_exp.launch`, `mid360.yaml`).

| Part | Path | From |
|---|---|---|
| Exploration layer | `src/fsm_safmc_swarm` (**submodule**, branch `noetic`) | its own README |
| LiDAR odometry | `src/FAST_LIO` | `aeromaze/lidar_ws/src/FAST_LIO` |
| LiDAR drivers, SDKs | `src/livox_ros_driver2`, `src/livox_ros_driver`, `src/Livox-SDK2`, `src/Livox-SDK` | `aeromaze/lidar_ws/src` |
| Planner, `traj_server`, messages | `src/EGO-Planner-V2` | `aeromaze/planner_ws/src/EGO-Planner-V2` |
| Controller | `src/px4ctrl` | `aeromaze/planner_ws/src/px4ctrl` |
| ArUco detector (the one used) | `utils/aruco_detect.py` | `main`'s `scripts/aruco_detect.py`, ported to ROS 1 |
| Camera driver, YOLO detector (not used) | `src/usb_cam`, `src/marker_detection_ros` | `aeromaze/cam_ws/src` |
| Start and stop scripts | `utils/` | written for this stack, CPU layout from aeromaze's `utils/super_setup` |

Nothing outside `~/SAFMC` is used except ROS and system packages: `~/aeromaze` and `~/ros` are not
touched, and this workspace does not extend them (`utils/` reads the drone's id from
`~/ros/drone_config/drone_config.yaml`). Not copied: MAVROS
(apt `ros-noetic-mavros-msgs` is used; autostart still runs MAVROS from `~/ros`), the prior-map PCDs and
the KISS-Matcher build output (both gitignored in aeromaze too).

## Get it

```bash
git clone -b noetic --recurse-submodules https://github.com/1007san/swarm_ws.git ~/SAFMC/swarm_ws
# already cloned without submodules:
git -C ~/SAFMC/swarm_ws submodule update --init
```

## Build

The Livox SDKs must be installed system-wide once (`src/Livox-SDK2`, `src/Livox-SDK`: CMake, then
`sudo make install`; already done on drone0). `catkin build` (catkin_tools), never `catkin_make`:

```bash
source /opt/ros/noetic/setup.bash && cd ~/SAFMC/swarm_ws
catkin config --extend /opt/ros/noetic --cmake-args -DROS_EDITION=ROS1   # once
catkin build -j4
source devel/setup.bash
```

`livox_ros_driver2/package.xml` must be the ROS 1 one (`package_ROS1.xml`), as it is here.

## Run

`utils/` starts each part pinned to its CPU cores with real-time priorities, as aeromaze measured them
(the map is in `utils/common.sh`), and puts everything back afterwards. The ROS master and MAVROS are not
started or stopped here: `roslaunch_autostart.service` starts them at boot. Keep the drone still on its
start spot when starting: FAST-LIO's map origin is where it starts. Logs go to `~/ros_log`.

| Script | Does |
|---|---|
| `autolaunch.sh [bench]` | all of the below in order, stopping at the first failure; `bench` leaves out px4ctrl |
| `lio.sh` | `perf.sh on`, Livox driver (core 1, FIFO 80), FAST-LIO without the prior map (cores 4-6, FIFO 50) |
| `cam.sh [options]` | ArUco detector on the camera (core 7): `/aruco/detections` on every frame, also with no tag |
| `px4.sh` | checks MAVROS is connected to the FCU; moves it to core 3, FIFO 60 |
| `fsm.sh` | px4ctrl (core 3, FIFO 70); refuses unless FAST-LIO publishes in the FCU frame |
| `planner.sh` | EGO-Planner in goal mode + traj_server (core 2) |
| `explore.sh` | `fsm_safmc_swarm` map_node + explorer_node (core 2) |
| `takeoff.sh [--check]` | pre-flight checks, then px4ctrl takeoff (**arms**) |
| `execute.sh [norec]` | sends "start" to the explorer and records a bag in `rosbag/` (Ctrl+C stops the recording only) |
| `hold.sh [start]` | sends "stop" (or "start") to the explorer |
| `land.sh` | px4ctrl land |
| `byebye.sh` | stops all of the above, MAVROS back to normal scheduling, `perf.sh off` |
| `perf.sh on/off` | performance governor, `jetson_clocks`, UDP buffers, no THP, RT budgets, eth0 IRQ on core 0; and back |

Flight: `autolaunch.sh`, `takeoff.sh`, `execute.sh`, `hold.sh`, `land.sh`, `byebye.sh`. Shortcuts: add
`source ~/SAFMC/swarm_ws/utils/aliases.sh` to `~/.bashrc` (`astart`, `lio`, `cam`, `takeoff`, `execute`,
`hold`, `land`, `byebye`, ...; `hold`, not `halt`, which would shut the computer down).

FAST-LIO crashes on start if `src/FAST_LIO/Log/` is missing; it is kept in git (empty).
The exploration layer's README has the bench checklist.

## Exploration test flight

Lands by itself at 95 % covered or 5 minutes after "start" (also on explorer DONE, battery below
21.0 V, no /position_cmd for 2.5 s, explorer FAULT). If the pilot flips an RC switch it stops
exploring and does not land. Tags the detector reads go to `rosbag/explore_d<id>_<time>_tags.csv`.
The grid in `fsm_safmc.yaml` must match the arena (cells beyond a wall can never be covered).

```bash
utils/px4.sh; utils/lio.sh; utils/cam.sh; utils/fsm.sh; utils/planner.sh; utils/explore.sh
utils/record.sh --raw       # own terminal
utils/takeoff.sh
utils/explore_test.sh       # --check first; --minutes, --coverage, --min-volt
```

## Yaw sweep flight test

3 m straight ahead at 0.3 m/s while the heading sweeps +-30 deg (peak 20 deg/s), flown the way a
mission is (EGO-Planner, `traj_server`, px4ctrl). Clear space: 4 m ahead, 1 m either side.
Hover switch HIGH before `fsm.sh`; command switch HIGH before takeoff; sticks centred.

```bash
utils/px4.sh
utils/lio.sh                      # drone still for 60 s
utils/fsm.sh
MAX_VEL=0.3 utils/planner.sh      # not explore.sh
utils/record.sh                   # own terminal: whole-flight bag, Ctrl+C after landing
utils/takeoff.sh --test           # ARMS, climbs to 0.5 m
utils/yawtest.sh
utils/land.sh
```

Stop: command switch down (hover), hover switch down (manual), or Ctrl+C in `yawtest.sh`. Each stops
the test by shutting the planner down; run `planner.sh` again afterwards. Bags are in `rosbag/`.

## Flight box (fence)

No target is outside the explorer's grid pulled in by `fence/margin` (`grid` and `fence` in
`src/fsm_safmc_swarm/config/fsm_safmc.yaml`; default 18 x 18 m with 0.5 m, so x and y in -8.5 .. 8.5 m from
the start spot). Read at start by all three; restart them to apply a change.

- **px4ctrl** (`src/fence.h`) limits every target, from the planner, the RC in hover, takeoff or landing. A
  drone already outside is led back in 0.3 m steps. It does not start if the settings are missing.
- **EGO-Planner** treats the box's sides as walls (`grid_map`): a goal outside it is not flown. The walls are off while the drone
  itself is outside (or within 5 cm of a side), so that it can plan back in.
- **explorer_node** picks no goal or route within the margin.

It limits targets, not the drone: overshoot, wind, a fault or odometry drift (the box is in FAST-LIO's
frame) can still carry it past, and in a manual flight mode nothing limits it. Only a net stops that.

**The preset route in `ego_exp.launch` goes to x = 17 m and does not fit in the default box.** For it,
enlarge `grid` or set `fence/enable: false`.

## Changes to the copied code

- `src/EGO-Planner-V2/planner/plan_manage/src/traj_server.cpp`: the external heading input and position
  hold from `main`'s ROS 2 `traj_server` (`/fsm_safmc/yaw_ref`), which `fsm_safmc_swarm` needs.
- `src/FAST_LIO/launch/mapping_mid360_noprior.launch`: from `~/SAFMC/lio/` (FAST-LIO without the prior map).
- Build fixes, because MAVROS source is not in this workspace and one `catkin build` has to do: px4ctrl
  finds `mavros_msgs` (all it includes) instead of `mavros`, and `EIGEN3_INCLUDE_DIR` (its
  `EIGEN_INCLUDE_DIRS` was never set); `odom_visualization` declares its `quadrotor_msgs` dependency.

- The flight box: `px4ctrl/src/fence.h` and its use, walls in EGO's `grid_map`, the settings loaded by
  `run_ctrl.launch` and `advanced_param_exp.xml` (both now need `fsm_safmc_swarm` in the workspace).

## Checked on drone0 (2026-12-15)

All 30 packages build; the 74 tests of `fsm_safmc_swarm` pass. Its `scripts/sim/sitl.sh` (made-up drone,
own roscore) flew 63 m in 150 s and covered 61 % of the floor through map_node, explorer_node, EGO-Planner
and this traj_server, the nose following the explorer's heading; with faults (camera silent, stop/start,
odometry lost) every hold and stop behaved.

`utils/autolaunch.sh bench` with the real LiDAR and camera (no px4ctrl, drone on the floor): every node
on its cores with its priority (MAVROS too); `/Odometry_hf` 200 Hz, `/aruco/detections` 15 Hz (26 ms and
40 % of core 7), map 5 Hz; the explorer stays in `WAIT_HOVER` on the floor after "start"; `byebye.sh`
leaves the system settings as they were. Not yet: a tag in view, px4ctrl, flight.

## Safety

- px4ctrl arms only on the RC switch; bench work is done with props off and px4ctrl not running.
- Another computer that points `ROS_MASTER_URI` at this drone can exchange messages with it.

## Known faults

- **EGO-Planner can freeze** in its path optimiser (`traj_opt/include/optimizer/lbfgs.hpp`: the step
  counter only advances when `ys > DBL_EPSILON`, so the 200-step limit can be bypassed).
