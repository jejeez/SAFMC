# fsm_safmc_swarm decisions

Newest answers override `~/fsm_safmc_swarm_context.md`.

## 2026-12-14 (user)

- **Workspace:** all work is in `~/swarm_ws`. LIO/planner changes only there.
- **Grid coverage (D3):** not a concern for testing. Keep origin and size configurable.
- **Camera tilt:** none for now. User will test the projection later.
- **Footprint:** 0.2 m near edge is a placeholder awaiting that calibration. Keep it a parameter.
  (Estimate, untested: a level camera at ~1 m first sees the floor about 1.3 m ahead.)
- **FCU height on the ground:** a few cm, negligible. Slice heights are map z directly.
- **Goals near obstacles:** do not send them (EGO would shift them).
  Approved: at least 0.75 m clearance (EGO shifts goals within about 0.7 m), with viewing poses chosen away from walls
  so the footprint still covers the cells beside them.

- **Occupied map (changes D7, settles D22 for our map):** we keep our own 2D map from
  `/cloud_registered`, not EGO's or FAST-LIO's. Each LiDAR beam decides:

  | Beam | Cell |
  |---|---|
  | stops there | occupied |
  | passes through it | empty (an occupied cell is freed) |
  | never reaches it | unchanged |

  No time decay. Applied within 8.5 m of the drone; cells beyond keep their last value.
  The global map must be rebuilt from the latest local maps, or freed cells stay occupied in it.

## Implementation proposals (not yet decided)

- Combine ~200 ms of clouds before ray casting; only points in the height band count.
  An empty direction changes nothing.
- A hit beats a pass-through in the same window, and freeing needs several windows in a row,
  so that beams grazing a pillar edge do not erase it.

Why clouds are combined: one message is ~10 ms of points. Measured on
`~/calib/stageB/bag_20261125_193428` (first 4000 messages, band -0.2..+0.6 m around the drone):

| accumulation | slice points | 1-degree directions with a return |
|---|---|---|
| 10 ms | 65 | 18 % |
| 100 ms | 618 | 75 % |
| 200 ms | 1255 | 80 % |
| 1 s | 6534 | 83 % |

## Notes
- Livox-SDK2 is installed system-wide (`/usr/local`), outside the workspace. Source copy is in
  `deps/`. Changing the SDK would need a decision first.

Full implementation plan, awaiting review: `plan.md`.
- LiDAR is pitched 19 deg nose-down: obstacles level with the drone are visible only within about
  +/-112 deg of the nose. Context section 11's "360 degrees, so safety does not depend on heading"
  is not right for this mount. See plan.md P10.
- **[user, 2026-12-14]** While moving, the nose stays within 100 deg of the direction of travel.
  A full turn only when stopped. (Replaces the 90 deg suggested in plan.md P10.)
- **[user, 2026-12-14]** While moving, headings are 11 steps of 20 deg within +/-100 deg of travel.
  Sequence score = new cells - 0.2 per degree turned - 0.05 per degree away from forward per step.
  Both weights are starting values to tune.
- **[user, 2026-12-14]** Two ROS nodes: map_node (map + camera coverage) and explorer_node
  (target, waypoints, yaw, states). Core logic stays ROS-free and shared by both.
- **[user, 2026-12-14]** plan.md proposals P1 to P9 all approved. P1 changes D11: the goal is a safe
  viewing pose, not the frontier cell.
- **[user, 2026-12-14]** Package follows the layout of ego_planner / FAST-LIO (plan.md section 10).
- **2026-12-14, step 1 written** (scripts/core, scripts/sim, test). OPEN: the approved removal rule
  (P7) erases parts of real walls on recorded data: it kept 49 % and 58 % of long-lived cells on two
  recordings. Height-aware clearing plus a 0.3 m margin kept 70 % and 81 %, and removed 89 % and 76 %
  of short-lived cells (the current rule: 100 %). Waiting for the user's decision; code still follows P7.
- **[user, 2026-12-14]** Removal rule E adopted (height-aware, 0.3 m margin), on top of P7. Closes the
  OPEN item above. Step 2 (simulator and target choice) approved.
- **2026-12-14, step 2 written** (frontier, path search, target choice, explorer states, simulator).
  Added beyond the plan: routes prefer 0.75 m clearance (goals EGO had to shift went from 15-18 per
  run to 0 on two arenas). `min_gain` is a setting, still 1. OPEN: with 1 the simulated drone never
  finishes. Simulator check: no cell was marked covered without really being in view (two arenas).
- **[user, 2026-12-14]** Step 2 comparison stopped as too much. Only 12 flights ran (min_gain 1,
  arenas 0-11, face forward): 99 % at median 254 s, none finished within 600 s, 7 shifted goals,
  0 close passes. Gain 25, the other scoring rules and stickiness were NOT compared.
  Raw results: ~/swarm_ws/results/step2/runs.jsonl.
- **2026-12-14, step 3 written** (core/yaw_planner.py, `lookahead: true` in the settings). One arena
  only, min_gain 10: finished at 371 s against 401 s facing forward, path 282 m against 309 m, but
  reached 99 % later (240 s against 223 s). Not conclusive.
- **[user, 2026-12-14]** min_gain = 30 cells. Exploration ends when no frontier view adds at least
  that. (Replaces "even small areas count", 1 cell.) The fallback to non-frontier cells was removed.
- **2026-12-14, look-ahead result, 6 arenas** (0-2 at min_gain 10, 3-5 at 30), look-ahead vs forward:
  mean finish 307 s vs 342 s, mean path 239 m vs 267 m; sooner in 5 of 6, 99 % sooner in 4 of 6.
  At 30 cells coverage at finish was 99.5-99.9 %. Look-ahead stays on. ~/swarm_ws/results/step3/.
- **2026-12-14, bug fixed:** only 200 candidate spots were tried, so exploration could end while a spot
  still offered min_gain cells. Now every safe spot is tried before finishing (53 tests pass). Rechecked
  arena 3 look-ahead (finish 267 -> 269 s) and arena 5 forward (262 -> 293 s). Other flights, including
  arena 4 and the min_gain 10 ones, not re-flown. Pictures in results/step3 are from before the fix.
- **2026-12-14, step 4 done:** C++ version in map_env/, exploration/, explore_manage/ (no ROS yet).
  Matches Python on all saved cases and, step for step, on two short and three full recorded flights.
  Time on the Pi (one core, otherwise idle): map window < 1.5 ms; explorer update mean 0.7 ms,
  choosing steps ~11 ms, worst 37 ms (budget 100 ms). Built with -ffp-contract=off (needed to match).
  Only the "discount" scoring rule was ported. After changing the Python or the settings it reads, rerun
  `python3 scripts/sim/golden.py` before `colcon test`.
  Real clouds too (60 s each of bag_20261210_131230 and bag_20261126_183337, ~5000 points per 200 ms,
  rebuilt from /livox/lidar as in replay_bag.py): C++ map matches Python; ~0.7 ms per window, was 30+ in Python.
- **2026-12-14, many-wall arenas** (12 walls, some joined into L and U shapes, gaps still 2 m; seeds 1, 2, 5,
  look-ahead on): all finished by themselves in 257-283 s, 99.7-99.8 %, no close passes. C++ matched
  step for step and used ~1.05 % of one core (core logic only). Pictures in ~/swarm_ws/results/step4/.
- **2026-12-14, [user] flight height is now always 0.5 m** (was 1.0), camera is a new unit, still mounted level
  as understood. NOT yet applied to fsm_safmc.yaml or the simulator: flight_height 1.0 and LiDAR band
  0.8-1.6 are stale (the band is above the drone, so nothing under 0.8 m is mapped). EGO's
  default_flight_height is already 0.5. Calibration will use ArUco tags, no checkerboard.
- **2026-12-14, camera calibration tools** (~/swarm_ws/scripts/cam_bag.py, calib_cam.py): [user] 4x4 tags,
  180 mm; floor IDs 2 22 23 14 24 115, hand-held vertical ID 21. On a made-up recording with a known lens
  all values came back within 1 % (tangential distortion held at zero, which was needed). Not yet run on
  the real camera. aruco_detect.py still looks for 5x5 tags.
- **2026-12-15, first real calibration** (~/calib/camera/bag_20261214_234723), PROVISIONAL: fx 716 fy 708
  cx 707 cy 366, about 84 x 54 deg; pitch 2 deg down; floor seen only from 0.93 m ahead at 0.5 m height.
  Tag 24 comes out 1.12 m along the floor and central, matching the tape if 111 cm was along the floor.
  Open: black-square side, lens height, how 111 cm was measured; lens centre 67 px right of middle to be
  checked with a tape. calib_cam.py now fits lens and floor jointly (the first version gave cx 779).
  Proposed to tilt the camera about 20 deg down before re-recording. Detector should keep reading the
  camera itself: ROS raw image topics cost 40-83 % of a core, compressed ~7 %.
- **2026-12-15, camera calibration** (~/calib/camera/bag_20261215_001555; values in
  ~/calib/camera/decxin_new_1280x720.yaml): fx 717 fy 718 cx 701 cy 369, k1 +0.034 k2 -0.079, about
  84 x 53 deg, pitch 2.5 deg down. Agrees with the previous recording (near edge 0.93 m both times).
  Floor at 0.5 m height seen from 0.93 m; reach L/R from the centre line 1.12/0.85 m at 1 m, 2.10/1.65 m
  at 2 m. Tape check: tag 24 at 1.15 m computed 1.10 m, so plan with near = 1.0 m. [user] mount is fixed.
  NOT yet applied: fsm_safmc.yaml (near 0.2, flight_height 1.0, band 0.8-1.6), simulator, and
  aruco_detect.py (still reads the old decxin_cam_1280x720.yaml and looks for 5x5).
- **2026-12-15, [user] view looks uneven left/right**: confirmed, the lens centre sits 61 px right of the
  picture centre. Not a software crop: no camera mode shows more to the right. 1280x800 is the full sensor,
  40 px more above and below than 720p (same lens values, cy + 40): floor from 0.83 m instead of 0.93 m.
- **2026-12-15, [user] camera now 1280x800** (aruco_detect.py, cam.sh, cam_bag.py; calib
  ~/calib/decxin_cam_1280x800.yaml). Live check: tag 24 reads 1.22 m straight-line (tape about 1.25).
  Flat 180 mm 4x4 tags: full-size decode reads all six to 2.0 m (84-100 % of frames, 36 % of a core);
  half size (default, 19 %) missed tag 24 always and tag 2 with one pass; 3 passes 33 % reads all but 24.
  4x4 gives a few false IDs from the background. Detector still 5x5. Floor view at 0.5 m is a wedge:
  from 0.83 m; L/R 1.00/0.73 at 0.85 m, 1.12/0.85 at 1 m, 2.10/1.65 at 2 m. Code takes only a rectangle.
- **2026-12-15 wedge footprint and 0.5 m settings applied** (Python + C++): near 0.9, far 1.7,
  L/R 1.03/0.77 at near, 1.80/1.41 at far, edge_margin 0.1, flight_height 0.5, LiDAR band 0.3-0.8 m
  [the band is my choice, TUNE]. Projection stays provisional until the final calibration.
- **2026-12-15 far limit measured** (bag_20261215_003910, user moved 7 flat 18 cm tags; full-size
  detector, drone still): 100 % to 1.5 m, 0 % at 1.94 and 2.11 m, 0-8 % beyond. 1.7 m (100 %) is from a
  live check the same night. With markers of another size the limit changes.
- **2026-12-15 arenas with the measured view** (0.5 m, wedge 0.9-1.7 m, 12 walls, seeds 1, 2, 5,
  look-ahead): all finished by themselves in 311-343 s (before, 1 m and 2.2 m view: 257-283 s),
  99.45-99.70 % covered, 0.9-1.6 m2 viewable floor missed, no close passes. 59 tests pass.
  Simulated detection is perfect inside the wedge. ~/swarm_ws/results/wedge_0.5m/.
- **2026-12-15 [user] answers:** competition markers are 4x4, 180 mm (same as the tested tags, so far =
  1.7 m holds); no obstacle lower than 0.5 m; single drone only today (TriStateMap not yet agreed);
  recording found markers comes later.
- **2026-12-15 step 5 written:** msg/TriStateMap.msg (proposed), explore_manage/src/map_node.cpp,
  launch/map.launch.py, map_node section in the config, scripts/mapping.sh (rec | stop; bench only, no
  mavros). Foxglove not started [user]; map_node draws its view only if something subscribes. Replay of
  bag_20261214_172501 through FAST-LIO: 100 clouds/s, all topics at rate. On the bench: LiDAR driver
  11 %, FAST-LIO 43 %, detector 36 %, map_node 7 % of a core; Pi at 77 C (soft limit reached since boot).
- **2026-12-15 WARNING, open:** a machine at 192.168.0.204 runs MAVROS on ROS domain 0, visible from this
  Pi. FAST-LIO publishes /mavros/vision_pose/pose and px4ctrl reads /mavros topics, so the normal flight
  scripts could mix the two. mapping.sh is local-only (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST); the
  flight scripts are unchanged.
- **2026-12-15 step 5 carry test** (~/calib/mapping/bag_20261215_012838, 132 s carried, 59 m, ~0.7 m
  high): back within 1 cm of the start; all 10 tags laid [user: 3,4,6,11,12,21,22,23,24,115] read and at
  floor height; false reads of 38, 85, 116, 158, 190 (filter by floor height when markers are recorded).
  Read rate while moving: 93 % at 1.5-1.7 m, 82 % at 1.7-2.0, 62 % at 2.0-2.5 (camera higher than in
  flight). Fitted lens position: 0.10 m ahead of the FCU. Map picture: results/step5/carry_map.png.
- **2026-12-15 view follows height** (Footprint at_height/atHeight, used by map_node): near x
  max(1, z/flight_height), far x min(1, sqrt(z/flight_height)). Found on the carry test: floor was
  marked that the camera could not see. 60 tests pass.
- **2026-12-15 camera.near 1.1** (L/R 1.22/0.93 there, same side edges). Proposed after the carry test
  (tag wholly in the picture while inside the marked wedge: 86 %, was 50 %); [user] ruled out only the
  arena re-runs, told the value would change. Arenas not re-run with it.
- **2026-12-15 [user] camera.shrink_percent** (default 0): for real runs, the marked and planned wedge has
  that much less area, pulled in equally from all four edges towards its middle.
- **2026-12-15 step 6 written:** explorer_node; BOOT/WAIT_HOVER/HOLD/FAULT in supervisor.h; commands
  "start"/"stop" on /fsm_safmc/command; traj_server takes a heading on /fsm_safmc/yaw_ref and holds
  position while it arrives; `planner.sh goals` (flight_type 1; plain planner.sh flies presets as before);
  scripts/safmc.sh (bench). Differences from plan.md: one thread (slowest decision 19 ms in simulation, 110 ms on the drone); no Foxglove
  target view; no merged global map yet (local only). Checked with sim/sitl.sh (real nodes, made-up
  drone) and once on the real sensors, drone at rest (waits, sends nothing). Bench check of goals and
  /position_cmd at flight height done, see below.
- Step 6 limits seen: "stop" sends nothing more but EGO still finishes the waypoint it has (up to 3 m);
  nose was over 105 deg off the travel direction 0.4 s in ~70 s of simulated movement; with odometry
  lost, EGO's own emergency stop commands the position of 1 s earlier (px4ctrl has left command mode by
  then, odom timeout 0.5 s).
- **2026-12-15 step 6 bench check** (run by [user], ~/calib/safmc/bag_20261215_045833): EXPLORE at 0.50 m;
  29 goals, z 0.5, 0.6-1.8 m away, at most 46 deg off the nose; heading 20 Hz (longest gap 111 ms);
  /position_cmd 200 Hz, started 2 mm from the drone, ended 2.5 s after "halt". The drone did not move, so
  goals were given up (9) and the command went back to the drone at each path end, both as expected.
- **2026-12-15 fixed:** after "stop" mid-path, traj_server turned at 161 deg/s with its own heading; it now
  keeps the explorer's last heading to the end of the path (simulation: 45 deg/s).
- **2026-12-15 [user] px4ctrl takeoff_height 0.5 m** (was 1.0), rebuilt.
- **2026-12-15 bench load test** (~/calib/safmc/load_20261215_050839, bag_20261215_050935; no mavros/px4ctrl):
  exploring 52 % of 4 cores (about 41 % without watch and recorder), 1.2 GB of 7.9 GB used, no swap.
  Soft temperature limit 2 min after start, clock cut to as low as 1.5 GHz at 2 min 20 s, peak 85 C (bench,
  no airflow; the freeze below added load). Output rates held.
- **OPEN, blocks flight: EGO-Planner froze** 20 s into exploring: "Replan 43" never finished, one thread
  spinning (CPU 25 -> 80 %), /position_cmd stopped, explorer did not notice. Planner node source is the same
  as ros2_ws. Not seen in the first bench run or in simulation. Cause unknown (planner.log in the load folder).
- **2026-12-15 bench load test 2** (load_20261215_051827, bag_20261215_051932; no watch, 180 s exploring):
  exploring 38 % of 4 cores (cores 16/13/47/76), 1.2 GB used (idle 0.6). Temperature settled 81-82 C, peak 84,
  soft limit active 35 of 189 s, never capped. EGO froze again 82 s into exploring; recovered by restart.
- **Freeze cause (stacks in that folder + code; counter not observed):** lbfgs.hpp advances the step counter
  only when ys > DBL_EPSILON, so max_iterations 200 is bypassed and lbfgs_optimize need not return. Same file
  in ros2_ws, so preset-waypoint flights have it too. Fix proposed, not applied.
- **OPEN:** false EXPLORE -> FAULT when `halt` was sent: the new `ros2 topic pub` stalled ROS programs for
  ~0.7 s (odometry itself had no gap). Fix proposed, not applied.
