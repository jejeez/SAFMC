# fsm_safmc_swarm

The exploration layer for one drone (SAFMC 2027). The LiDAR marks obstacles, the downward camera marks
the floor it has covered, and the drone picks where to look next. It sends EGO-Planner waypoints and
`traj_server` headings. **It never arms, takes off or lands.**

```
FAST-LIO ──/Odometry_hf, /cloud_registered──> map_node ──/fsm/local_map, /fsm/seen_map──> explorer_node
detector ──/aruco/detections─────────────────────┘                                             │
              ┌──────────────/move_base_simple/goal────────────────────────────────────────────┤
              ▼                                                                                │
         EGO-Planner ──> traj_server <──────────────/fsm_safmc/yaw_ref─────────────────────────┘
                              └──/position_cmd──> px4ctrl
```

**Status:** plan.md steps 1 to 6 are written and bench checked. It has not flown. Two faults are open
(see the end).

## Layout

| Path | Contents |
|---|---|
| `map_env/`, `exploration/` | map, camera footprint, target choice, look-ahead (C++, no ROS) |
| `explore_manage/` | states, `map_node`, `explorer_node` |
| `scripts/core/`, `scripts/sim/` | the same logic in Python, and the simulators |
| `msg/TriStateMap.msg` | the shared map (proposed for map merging) |
| `config/fsm_safmc.yaml` | every setting |
| `plan.md`, `DECISIONS.md` | design and the record of decisions and tests |

## Build and test

It lives in the `swarm_ws` workspace as `src/fsm_safmc_swarm`.

```bash
source /opt/ros/jazzy/setup.bash && cd ~/swarm_ws
MAKEFLAGS=-j2 colcon build --packages-select fsm_safmc_swarm --parallel-workers 1
colcon test --packages-select fsm_safmc_swarm && colcon test-result --test-result-base build/fsm_safmc_swarm
```

`scripts/sim/sitl.sh` runs the real `map_node`, `explorer_node`, EGO-Planner and `traj_server` against a
made-up drone. `scripts/sim/golden.py` rewrites the reference files after a change to the Python logic.

## Run (bench, props off)

Uses `~/swarm_ws/scripts/safmc.sh`, which refuses to run while px4ctrl is running.

```bash
safmc.sh up rec     # drone lying still on the floor: that spot is the map origin
safmc.sh watch      # second terminal
safmc.sh go         # waits for a still hover at flight height before it sends anything
safmc.sh halt       # no more goals or headings; the waypoint in progress is still finished
safmc.sh down
```

---

## New drone checklist: LIO and EGO-Planner

Checks that a new drone offers what this package needs. To hand it to an agent, paste:

> Work through "New drone checklist" in `src/fsm_safmc_swarm/README.md` on this drone. Report every item
> as PASS, FAIL or NOT RUN, with the value you saw. Props are off. Do not arm, do not start px4ctrl, and
> do not change any file without asking me. For items marked [hands], tell me what to do and wait.

Expected values were measured on the first drone (Pi 5, MID-360L, 2026-12-15) unless marked *not yet run*.

### 0. Before starting

- [ ] **Props are off.**
- [ ] px4ctrl is not running: `pgrep -f '[p]x4ctrl_node'` prints nothing.
- [ ] In every terminal: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, then `ros2 daemon stop` once,
      then source ROS and the workspace. This keeps other computers out.
- [ ] The drone stands still on a level floor. `WS=~/swarm_ws`

### 1. Code (no hardware)

- [ ] EGO takes goals: `grep -nE "flight_type|move_base_simple" $WS/src/ego_planner/launch/ego_exp.launch.py`
      shows both a `flight_type` argument and `/goal` remapped to `/move_base_simple/goal`.
- [ ] `planner.sh` has the goal mode: `grep -n "goals" $WS/scripts/planner.sh`
- [ ] `traj_server` takes our heading:
      `grep -nE "extYawCallback|holdPosition|ext_led_" $WS/src/ego_planner/plan_manage/src/traj_server.cpp`
      shows all three.
- [ ] Its settings: `grep -nE "external_yaw|hold_max_error|odom_topic" $WS/src/ego_planner/config/traj_server.yaml`
      shows topic `/fsm_safmc/yaw_ref`, timeout 0.5, rate 45, from-travel 100, hold error 0.5, `/Odometry_hf`.
- [ ] Heights agree: EGO's `default_flight_height` (`config/ego_planner_node.yaml`), `camera.flight_height`
      here and px4ctrl's `takeoff_height` are the same (0.5 m), and `max_flight_height` is not below it.
      EGO replaces a goal height above the maximum, or below 0.1 m, with the default.
- [ ] LIO publishes the high-rate odometry (upstream FAST-LIO does not):
      `grep -nE "Odometry_hf|hf_odom_en" $WS/src/FAST_LIO/src/laserMapping.cpp`
- [ ] LIO settings: `transform_to_fcu_frame`, `hf_odom_en`, `scan_publish_en` and `dense_publish_en` are
      `true` in the FAST-LIO config that `scripts/lio.sh` passes.
- [ ] The package builds and its 69 tests pass (commands above).

### 2. LIO (running)

- [ ] `$WS/scripts/lio.sh` ends with `FAST-LIO initialised: Output map frame 'map' initialised at the first
      FCU pose (FCU roll … pitch … deg vs gravity)`. Roll and pitch match how the drone really sits
      (a few degrees). Around 19° of pitch means the LiDAR mount transform is not applied.
- [ ] Rates, with `ros2 topic hz <topic>`:

      | Topic | Expected |
      |---|---|
      | `/livox/lidar` | 100 Hz |
      | `/livox/imu` | 200 Hz |
      | `/Odometry` | 100 Hz |
      | `/Odometry_hf` | 200 Hz |
      | `/cloud_registered` | 100 Hz |

- [ ] Types and frames: `/Odometry_hf` is `nav_msgs/msg/Odometry`, `header.frame_id` `map`,
      `child_frame_id` `fcu`. `/cloud_registered` is `sensor_msgs/msg/PointCloud2`, frame `map`.
      (`ros2 topic echo --once <topic> --field header.frame_id`)
- [ ] `ros2 param get /laser_mapping mapping.transform_to_fcu_frame` and `... publish.hf_odom_en` are `True`.
- [ ] At rest, the position in `/Odometry` is within 0.02 m of zero and moves less than 0.01 m in 30 s.
- [ ] *Not yet run* [hands]: move the drone by hand. Forward raises `x`, left raises `y`, up raises `z`, turning left
      (seen from above) makes `orientation.z` positive.
- [ ] [hands] Carry it round and put it back on the same spot: within 0.05 m (first drone: 0.01 m after 59 m).
- [ ] *Not yet run:* stop the LiDAR driver (`pkill -9 -f '[l]ivox_ros_driver2_node'`): `/Odometry_hf` goes
      silent within about 1 s, so px4ctrl would see the odometry time out. Restart `lio.sh` afterwards.

### 3. EGO-Planner (with LIO running)

- [ ] `$WS/scripts/planner.sh goals` reports the drone's `drone_id`, and `~/ros_log/planner.log` shows
      `flight_type : 1 (Rviz Manual Goal)`.
- [ ] Topics exist: `/move_base_simple/goal` (`geometry_msgs/msg/PoseStamped`), `/position_cmd`
      (`quadrotor_msgs/msg/PositionCommand`), `/drone_<id>_ego_planner_node/grid_map/occupancy_inflate`.
- [ ] The planner receives the cloud and odometry: `occupancy_inflate` publishes at about 8 Hz.
- [ ] Before any goal or heading, `/position_cmd` publishes nothing.
- [ ] **Heading hold** (do this before sending a goal). In one terminal
      `ros2 topic echo /position_cmd --field yaw`, in another
      `ros2 topic pub -r 20 /fsm_safmc/yaw_ref std_msgs/msg/Float64 "{data: 1.0}"`.
      `yaw` ramps to 1.00 rad at 45°/s while the commanded position stays at the drone. Stop the second
      command (Ctrl-C): `/position_cmd` stops.
- [ ] **A goal**, with 1.5 m of clear space ahead:

      ```bash
      ros2 topic pub --once -w 1 /move_base_simple/goal geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.5}, orientation: {w: 1.0}}}"
      ```

      The log shows `Received goal`; `/position_cmd` runs at 200 Hz for about 3 s, from the drone to
      (1.0, 0.0, 0.5), staying within 0.05 m of `y = 0`.
- [ ] *Not yet run* [hands]: restart the planner, put a box at least 0.7 m tall 1.5 m ahead, send a goal at
      `x: 3.0`. The commanded path bends round the box.
- [ ] `$WS/scripts/planner.sh stop`

### 4. Camera input

The map needs it, and the explorer holds after 2 s without it.

- [ ] `$WS/scripts/aruco.sh bg --ros --size 0.18`: `/aruco/detections` (`std_msgs/msg/String`) publishes
      steadily, at least 5 Hz (first drone: 15 Hz), **also with no tag in view**.
- [ ] [hands] A tag laid in view appears in `ros2 topic echo /aruco/detections`.

### 5. The whole chain

- [ ] Run `$WS/scripts/byebye.sh`, then the bench sequence above. On the floor it stays `WAIT_HOVER` and
      sends nothing, even after `go`.
- [ ] [hands] Held still at flight height it changes to `EXPLORE`; goals have `z` 0.5 and `/position_cmd`
      appears. After `halt` the commands stop within a few seconds. After `down` nothing is left running.

### Values to set for each drone (do not copy them)

| What | Where |
|---|---|
| `drone_id` (0-5) | `config/drone_config.yaml` |
| LiDAR and host IP addresses | `src/livox_ros_driver2/config/MID360l_pi_config.json`, and the Pi's `eth0` |
| LiDAR-to-its-IMU offset (differs by LiDAR model) | `mapping.extrinsic_T` in the FAST-LIO config |
| LiDAR mount tilt and position | `extrinsic_R_fcu`, `extrinsic_T_fcu`: measure with `scripts/calib_tilt.py`, check with `scripts/verify_fcu_frame.py` |
| LiDAR position used by the map | `map_node.lidar_in_body` in `config/fsm_safmc.yaml` |
| Camera view of the floor | `camera.*` in `config/fsm_safmc.yaml` and `~/calib/decxin_cam_1280x800.yaml`: measure with `scripts/calib_cam.py` |
| Mass and hover thrust | `src/px4ctrl/config/ctrl_param_fpv.yaml` |

---

## Open faults

- **EGO-Planner can freeze** in `lbfgs.hpp`: the step counter only advances when `ys > DBL_EPSILON`, so the
  200-step limit can be bypassed. `/position_cmd` stops and `explorer_node` does not notice.
- **False `FAULT`:** when another ROS program joins, `explorer_node` can stall for about 0.7 s and take it
  for lost odometry. `stop`, then `start`, recovers.
