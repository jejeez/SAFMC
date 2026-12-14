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
| Camera, detector | `src/usb_cam`, `src/marker_detection_ros` | `aeromaze/cam_ws/src` |

Nothing outside `~/SAFMC` is used except ROS and system packages: `~/aeromaze` and `~/ros` are not
touched, and this workspace does not extend them. Not copied: aeromaze's start scripts (`utils/`), MAVROS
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

## Run (bench, props off)

Each in its own terminal, after `source ~/SAFMC/swarm_ws/devel/setup.bash`. The aeromaze `lio.sh` also
pins CPUs and sets real-time priorities; these plain commands do not.

```bash
roscore
roslaunch livox_ros_driver2 msg_MID360.launch
roslaunch fast_lio mapping_mid360_noprior.launch    # map origin = where it starts; mapping_mid360.launch uses the prior map
roslaunch fsm_safmc_swarm ego_goals.launch drone_id:=0
roslaunch fsm_safmc_swarm fsm_safmc.launch drone_id:=0
```

FAST-LIO crashes on start if `src/FAST_LIO/Log/` is missing; it is kept in git (empty).
The exploration layer's README has the bench checklist and the start/stop commands.

## Changes to the copied code

- `src/EGO-Planner-V2/planner/plan_manage/src/traj_server.cpp`: the external heading input and position
  hold from `main`'s ROS 2 `traj_server` (`/fsm_safmc/yaw_ref`), which `fsm_safmc_swarm` needs.
- `src/FAST_LIO/launch/mapping_mid360_noprior.launch`: from `~/SAFMC/lio/` (FAST-LIO without the prior map).
- Build fixes, because MAVROS source is not in this workspace and one `catkin build` has to do: px4ctrl
  finds `mavros_msgs` (all it includes) instead of `mavros`, and `EIGEN3_INCLUDE_DIR` (its
  `EIGEN_INCLUDE_DIRS` was never set); `odom_visualization` declares its `quadrotor_msgs` dependency.

## Checked on drone0 (2026-12-15)

All 30 packages build; the 74 tests of `fsm_safmc_swarm` pass. Its `scripts/sim/sitl.sh` (made-up drone,
own roscore) flew 63 m in 150 s and covered 61 % of the floor through map_node, explorer_node, EGO-Planner
and this traj_server, the nose following the explorer's heading; with faults (camera silent, stop/start,
odometry lost) every hold and stop behaved. Not yet run with the real LiDAR, camera or px4ctrl.

## Safety

- px4ctrl arms only on the RC switch; bench work is done with props off and px4ctrl not running.
- Another computer that points `ROS_MASTER_URI` at this drone can exchange messages with it.

## Known faults

- **EGO-Planner can freeze** in its path optimiser (`traj_opt/include/optimizer/lbfgs.hpp`: the step
  counter only advances when `ys > DBL_EPSILON`, so the 200-step limit can be bypassed).
