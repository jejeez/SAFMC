# fsm_safmc_swarm: implementation plan

Approved 2026-12-14. **Written so far: steps 1 to 6 (map, camera coverage, target choice, look-ahead and states, in Python and C++; simulator; `map_node`; `explorer_node` and the EGO changes). Step 6's bench check passed on 2026-12-15; step 7 (flights) not started.**

Each item is marked:
**[YOURS]** you decided it · **[PROPOSED]** my suggestion, needs your yes · **[TUNE]** starting value,
to be adjusted in testing · **[TEST]** unknown until tested.

---

## 1. Choices you approved

**You approved P1 to P9 on 2026-12-14 [YOURS].** P10 is your 100 deg limit. P1 replaces the earlier
"a frontier is the goal position".

| # | Proposal | Why | Section |
|---|---|---|---|
| P1 | The goal is a **safe spot that looks at the frontier**, not the frontier cell itself. | A frontier next to a wall is too close to send as a goal. It also still works if calibration shows the camera sees much further ahead than 0.2 m. Changes your "a frontier is the goal position". | 6 |
| P2 | Goals stay at least **0.75 m** from obstacles. | EGO shifts goals that are closer than about 0.7 m. **I told you 0.55 m earlier; that was too small.** | 6 |
| P3 | We send EGO a **waypoint about 3 m ahead along our own path**, then the next one when 1.5 m remain. | EGO plans a straight line and bends it around nearby obstacles. It is not built to find a route around long walls. | 7 |
| P4 | We make a **small change to EGO's `traj_server`** (in `swarm_ws`) so it takes our yaw. | As it is, it cannot turn the drone once it has stopped. | 8 |
| P5 | Yaw is sent as **one current value** at 20 Hz, not a list of future yaws. | EGO flies its own curve and speed, so a timed list would drift out of step. | 8 |
| P6 | Exploring needs a **start command** as well as a stable hover. | Otherwise the drone moves off by itself 2 s after take-off. | 9 |
| P7 | A cell is freed only after beams pass through it in **3 windows in a row**. A hit always wins. | Stops grazing beams from erasing pillar edges. | 4 |
| P8 | Gain counts only cells the **LiDAR has already seen**. | So we never chase space that may be behind a wall. | 6 |
| P9 | If the camera stops for more than 2 s, the drone **holds position**. | Flying on without the camera covers nothing. | 9 |
| ~~P10~~ | **[YOURS]** While moving, the nose stays within **100 deg** of the direction of travel. | The tilted LiDAR cannot see obstacles at drone height behind it. | 8 |

---

## 2. What has been decided

| Topic | Decision [YOURS] |
|---|---|
| Purpose | Decide where one drone explores. Built so it can grow to a swarm. |
| Language | Python to test, C++ for the final version. |
| Map | 18 x 18 m, 0.1 m cells. Origin at take-off for now. Full field coverage not a concern for testing. |
| Cell states | occupied / explored / unexplored. LiDAR gives occupied. Only the camera footprint gives explored. Explored never goes back. |
| Unexplored | Anything not occupied and not explored, including what LiDAR has not seen. |
| Occupied cells | Our own map from `/cloud_registered`. Beam stops = occupied; passes through = empty; never reaches = unchanged. No expiry with time. Applied within 8.5 m. |
| Height band | 0.8 to 1.6 m (FCU height on the ground is negligible). |
| Camera footprint | 2 x 2 m on the floor, from 0.2 m ahead, at fixed height, ignoring roll and pitch. **Placeholder** until you test the projection. Camera has no tilt now. |
| Marking | Driven by odometry, while camera frames are arriving. |
| Markers | Not handled here. |
| Choosing a target | Several yaws tried per position. Cost is path length. Score = `gain x exp(-distance / lambda)` with hysteresis. |
| Finished | When the camera has seen everything inside the LiDAR boundary, even small areas. |
| Start | When the drones are hovering stably. |
| Speed | 1 m/s, yaw at most 45 deg/s. |
| Look-ahead | Plan a few steps ahead using LiDAR; send short, yaw-aware waypoints continuously. |
| Goals | Not sent near obstacles. |
| Swarm | Target assignment left out. Map merging is your teammate's job. |
| Workspace | All work in `~/swarm_ws`. LIO and planner changes only there. |
| Nodes | Two ROS nodes: map and explorer. |

---

## 3. How it works

Two ROS nodes [YOURS], in one package.

```
 cloud, odometry, camera ──► [map node] ── shared map (1 Hz) ──► teammate's merge node
                                 │                                       │
                    local map + seen grid (5 Hz)                    global map
                                 ▼                                       ▼
                          [explorer node] ◄──────────────────────────────┘
                                 │  waypoint + yaw
                                 ▼
                     EGO-Planner ──► px4ctrl ──► drone
```

| Node | Does | Can move the drone? |
|---|---|---|
| `map_node` | step 1 (map), step 2 (camera coverage) | no |
| `explorer_node` | step 3 (choose target), step 4 (drive and yaw), states | yes |

- You can run `map_node` alone, for example to test the camera projection.
- The explorer combines its own drone's local map with the global map, taking the higher value
  per cell. With no merge node running, it uses the local map only.
- Inside the explorer, target choice runs in its own thread so it never delays the yaw stream.

---

## 4. Step 1: the map

Grids of 180 x 180 cells:

| Grid | Meaning | Can it go back? | Shared? |
|---|---|---|---|
| `occupied` | a LiDAR beam stopped here | yes, when beams pass through | yes |
| `seen` | the LiDAR has checked this cell | no | no |
| `explored` | the camera has covered it | no | yes |
| `pass_count` | windows with beams passing through since the last hit | resets | no |
| `hit_lo`, `hit_hi` | heights at which the cell was hit | reset when freed | no |

**Each cloud message** (every ~10 ms):
1. Keep points between 0.8 and 1.6 m high.
2. Trace a line from the LiDAR's position at that moment to each point, stopping at 8.5 m. Only the
   part of the line inside the height band counts (this matters on the ground and during take-off).
3. Note every cell crossed as "passed", and the end cell as "hit" if it is within 8.5 m.
4. **Rule E** [YOURS]: a pass counts towards erasing only if the beam crosses the cell within 0.1 m
   of the heights of the earlier hits, and more than 0.3 m short of the beam's own end. [TUNE]

**Every 200 ms** (20 messages), apply the notes [TUNE]:

| In this window the cell was | Result |
|---|---|
| hit (even if also passed) | occupied; `pass_count` = 0 |
| passed only, and the pass counts | `pass_count` + 1; freed once it reaches 3 (P7) |
| neither | nothing changes |

Any hit or passed cell is also marked `seen`.

Why rule E: on recorded data the plain rule erased parts of real walls. It kept 49 % and 58 % of
long-lived cells on two recordings; rule E kept 70 % and 81 %, and cleared 89 % and 76 % of
short-lived ones. An object that leaves from just in front of a wall (within 0.3 m) can stay marked.

Why 200 ms: one message holds about 65 points in the height band and covers 18 % of
directions; 200 ms covers 80 % (measured on one of your bags).

Published state: 2 if occupied, else 1 if explored, else 0. A cell freed after a drone leaves
returns to whatever it was before (explored or unexplored).

---

## 5. Step 2: camera coverage (10 Hz)

Runs only when the drone is at flight height and a `/aruco/detections` message arrived in the
last 0.5 s.

A cell becomes explored if:
1. its centre is inside the footprint at the drone's **actual** position and yaw, and
2. it is not occupied, and
3. a straight line from the drone to it crosses no occupied cell.

The footprint is a wedge in the config: near and far distance, and the left and right reach at
each, so the calibration result goes straight in (`calib_cam.py` prints the lines). The same function is used to predict gain in step 3, so what we plan
and what we mark always agree.

---

## 6. Step 3: choosing a target (every 2 s, or when the current one is done)

1. **Reachable area:** cells that are `seen`, not occupied, and at least 0.35 m from obstacles [TUNE].
2. **Path lengths:** one search outward from the drone gives the distance and path to every reachable cell.
   Routes prefer to stay 0.75 m from obstacles where there is room (cells closer than that count three
   times when choosing the route [TUNE]); the distance used for scoring is the route's real length.
   Added in step 2: with plain shortest paths about 8 % of waypoints landed close to obstacles.
3. **Frontiers:** unexplored cells that are `seen`, not occupied, and next to an explored cell.
   Cells near walls **are included**, so strips along walls are not forgotten.
4. **Candidate spots (P1):** reachable cells at least **0.75 m** from obstacles (P2) and within
   about 2 m of a frontier, sampled every 0.4 m, at most 200. [TUNE]
5. **Gain:** for each spot, try 16 yaws. Gain = number of unexplored, seen cells the camera would
   cover from there with nothing in the way. Keep the best yaw.
6. **Score:** `gain x exp(-path_length / 5 m)` [TUNE]. Spots with zero gain are dropped.
7. **Stick to the current target** unless another scores 25 % higher and 2 s have passed [TUNE].

**When the target changes.** It is not fixed until reached:

| Event | Checked | Effect |
|---|---|---|
| the camera has already covered everything the target was chosen for | 5 times a second | new target at once |
| it can no longer be reached, or is now too close to an obstacle | 5 times a second | new target at once |
| another spot scores 25 % higher, after at least 2 s on this one | every 2 s | switch |
| 3 failed tries, or 20 s with nothing newly explored | continuously | blacklist, new target |

On a change, the first waypoint of the new path is sent at once, without waiting for the 1.5 m
rule. If it lies more than 100 deg from the nose, the drone first finishes its current waypoint,
stops and turns. So the drone should often fly through a series of targets without stopping.
[TEST]

**Minimum gain and the end** [YOURS]. A spot is worth flying to only if it adds at least **30 cells**
(0.3 m2). When no spot near a frontier does, exploration ends. Smaller patches are left uncovered.

The same map and position always give the same answer (ties go to the lowest cell number).

Narrow gaps (for example 1 m between pillars) can be flown through but never contain a goal.

---

## 7. Step 4a: driving there (waypoints)

- Take the path from step 3.
- Pick the furthest point, up to **3 m** ahead, that keeps 0.75 m clearance and has a clear
  straight line from the drone (P3). In a narrow stretch, pick the first clear point beyond it.
- Publish it on `/move_base_simple/goal` at height 1.0 m. Never above: EGO replaces higher values with 0.5 m.
- Send the next one when **1.5 m** remain, and only if it is at least 0.5 m further along the
  path, so the same goal is not sent over and over at a corner. [TUNE]
- EGO plans each goal to end at rest. At its acceleration limit it needs about 0.33 m to brake,
  but its smooth curve may slow down earlier. Whether the drone holds 1 m/s between waypoints
  is unknown. [TEST]
- EGO heads for the new waypoint from wherever the drone is, so it need not pass through the old
  one. The clear-straight-line rule stops it cutting through a wall.
- Do not send a waypoint that lies more than 100 deg from the nose. Let the drone stop, turn, then send it.
- If the drone has not moved for 1 s after a new goal, send it again (EGO can drop a goal).

**The hand-over, on a straight 8 m path to a target at x = 8** (waypoint = drone + 3 m):

| Drone at x | Left to current waypoint | Sent |
|---|---|---|
| 0.0 | (none yet) | x = 3.0 |
| 1.5 | 1.5 m | x = 4.5 |
| 3.0 | 1.5 m | x = 6.0 |
| 4.5 | 1.5 m | x = 7.5 |
| 6.0 | 1.5 m | x = 8.0 (the target) |

**The goal message** (`/move_base_simple/goal`, `geometry_msgs/PoseStamped`):

```
header:  {stamp: <now>, frame_id: map}
pose:
  position:    {x: 3.0, y: 0.0, z: 1.0}
  orientation: {x: 0, y: 0, z: 0, w: 1}     # EGO ignores this
```

---

## 8. Step 4b: turning the camera (yaw)

**Planning the yaw (2 Hz).** Look at the next 3 m of path in 0.5 m steps.

- While moving there are **11 headings, 20 deg apart, from -100 to +100 deg of the direction of
  travel** [YOURS: divide the allowed range only].
- Between steps the nose itself may turn at most 22.5 deg (45 deg/s at 1 m/s). At a corner the
  direction of travel changes, so this check uses the real nose angle, not the notch number.
- Direction of travel is taken toward a point about 1 m ahead, to smooth the grid path's 45 deg
  zigzags. [TUNE]
- Keep the 8 best sequences as we go ("beam search"), counting each newly covered cell only once.
- **Score of a sequence** = new cells - 0.2 x degrees the nose turns [TUNE]. There is no distance
  cost, because every sequence flies the same path.
- [YOURS] a much smaller cost, 0.05 per degree away from forward per step, so the nose drifts
  back once there is nothing more to see on that side.
- If nothing new can be seen, face the direction of travel. At the target, turn to its yaw.

Choosing targets (section 6) still uses 16 headings around the full circle.

**Sending it (20 Hz).** Send the yaw that belongs to where the drone is now on that path,
limited to 45 deg/s.

**The yaw message** (`/fsm_safmc/yaw_ref`, new, `std_msgs/Float64`): radians in the map frame,
0 = the drone's forward direction at start, positive = turned left.

```
data: 0.785          # 45 deg to the left
```

**Limit while moving (P10).** The LiDAR is tilted 19 deg nose-down. Obstacles level with the
drone are visible only within about 112 deg either side of the nose (from the mount angle and the
sensor's -7 deg lower limit). On a recorded bag, the rear 150-180 deg sector had no points near
level, and nothing below 7 deg above level. So while moving, the nose stays within **100 deg** of
the direction of travel [YOURS]. A full turn is allowed only when stopped. `traj_server` also
enforces this against the velocity EGO is really flying, in case its curve leaves our path.

**Change to `traj_server`, in `swarm_ws` only (P4):**
- While our yaw is fresh (under 0.5 s old), use it instead of "face the velocity".
- After a trajectory ends, keep holding the end position while our yaw is fresh, so the drone can turn.
- If our yaw stops arriving, behave exactly as before.

Note: while it is holding this way, `/position_cmd` keeps flowing, and px4ctrl refuses LAND.
Stop the node (or send "stop") before landing.

---

## 9. States

The states live in `explorer_node`. Each holds its own transition rules (team convention).
`map_node` stops publishing if the cloud stops for 1 s [TUNE], so the explorer goes to FAULT.

```
 BOOT ─► WAIT_HOVER ─► SELECT ─► NAVIGATE ─► REACHED ─► SELECT
                         ▲           │
                         └ BLACKLIST ┘
 SELECT ─► DONE (nothing left)          any state ─► HOLD / FAULT
```

| State | What happens | Leaves when |
|---|---|---|
| BOOT | waits for odometry, local map, camera | all present |
| WAIT_HOVER | map builds; nothing is sent | speed < 0.1 m/s and yaw rate < 5 deg/s for 2 s at flight height, **and** start command (P6) |
| SELECT | step 3 | target found, or none (DONE) |
| NAVIGATE | steps 4a and 4b | reached, invalid or stuck |
| REACHED | within 0.3 m and 10 deg | at once, to SELECT |
| BLACKLIST | give up on a target after 3 failed tries, or 20 s with nothing newly explored [TUNE] | at once, to SELECT |
| HOLD | camera silent for 2 s (P9) | camera returns |
| DONE | stop sending; drone hovers | stays |
| FAULT | odometry or local map lost; stop sending | stays |

FAULT only stops our messages. EGO still finishes its current waypoint (at most about 3 m), and
EGO's and px4ctrl's own safety behaviour is left untouched. This package never arms, takes off
or lands.

---

## 10. Files

One ROS 2 package, laid out like `ego_planner`: each part has its own `include/` and `src/` [YOURS].

```
~/swarm_ws/src/fsm_safmc_swarm/
├── CMakeLists.txt
├── package.xml
├── config/            fsm_safmc.yaml
├── launch/            map.launch.py, explorer.launch.py, fsm_safmc.launch.py (both)
├── msg/               TriStateMap.msg
├── map_env/           the map and camera coverage (no ROS)
│   ├── include/map_env/     coverage_map.h, camera_footprint.h
│   └── src/                 coverage_map.cpp, camera_footprint.cpp
├── exploration/       choosing where to go and look (no ROS)
│   ├── include/exploration/ frontier.h, path_search.h, target_selector.h, yaw_planner.h
│   └── src/                 the matching .cpp files
├── explore_manage/    the ROS nodes and states
│   ├── include/explore_manage/  explorer_fsm.h
│   └── src/                     map_node.cpp, explorer_node.cpp, explorer_fsm.cpp
├── scripts/           Python only, never run on the drone
│   ├── core/                Python version of map_env and exploration (built first)
│   └── sim/                 random arena, simulated LiDAR, camera, drone, experiments
├── test/
├── DECISIONS.md
└── plan.md
```

- The C++ code is checked against outputs saved from the Python version.
- The `traj_server` change stays inside `ego_planner`.

| Node | Reads | Writes |
|---|---|---|
| `map_node` | `/Odometry_hf`, `/cloud_registered`, `/aruco/detections` | local map (`TriStateMap`, 5 Hz), seen grid (5 Hz), shared map (`TriStateMap`, 1 Hz), Foxglove map view |
| `explorer_node` | `/Odometry_hf`, `/aruco/detections`, local map, seen grid, global map | `/move_base_simple/goal`, yaw to `traj_server` (std_msgs/Float64), Foxglove target view, current state |

The seen grid stays on the drone; it is not shared.

Other changes, all in `swarm_ws`:

| Where | Change |
|---|---|
| `ego_planner_node.yaml` | `flight_type` 2 -> 1, so EGO accepts goals |
| `traj_server.cpp` | yaw input (section 8) |
| `foxglove_bridge.yaml` | allow our view topics |
| `~/swarm_ws/scripts/` | start, explore and stop scripts |

The ArUco detector must be started with `aruco.sh bg --ros`; `autolaunch.sh` does not start it.

---

## 11. Build order, with a check for you at each step

| # | Build | You can check |
|---|---|---|
| 1 | Python map and camera coverage, with tests | pictures of the map in small made-up rooms, including a drone flying through |
| 2 | Simulator and target choice | replay of a full exploration; coverage over time on 30 random arenas |
| 3 | Yaw look-ahead | with and without, side by side |
| 4 | C++ version | same outputs as Python; run time on the Pi |
| 5 | `map_node` | carry the drone around, props off, and watch the map in Foxglove |
| 6 | `explorer_node` and EGO changes | bench, props off, **px4ctrl not running**: check goals and yaw on `/position_cmd` |
| 7 | Flights, supervised | one goal, then yaw, then exploring a small area |

Step 6 cannot arm the drone because px4ctrl is not running. Flights happen only when you run them.

The simulator copies EGO's habits we found: it stops at each goal, shifts goals near obstacles,
and reacts with a delay.

**Measured in the simulator:** time to 95 / 99 / 100 % coverage, path length, target switches,
blacklisted targets, run time, yaw-rate limit kept. **Compared:** four ways of scoring targets,
with and without stickiness; look-ahead against always facing forward.

---

## 12. Starting values

| Setting | Value |
|---|---|
| grid / origin | 180 x 180 at 0.1 m, (-9, -9) |
| height band | 0.8 to 1.6 m |
| update range / window / free after | 8.5 m / 200 ms / 3 windows |
| clear margin / height tolerance (rule E) | 0.3 m / 0.1 m |
| footprint | 0.2 to 2.2 m ahead, +/-1.0 m |
| flight height | 1.0 m |
| clearance: path / goal | 0.35 / 0.75 m |
| yaw directions / candidate spacing / max candidates | 16 / 0.4 m / 200 |
| distance weight lambda / switch margin / dwell | 5 m / 25 % / 2 s |
| look-ahead | 3 m, 0.5 m steps, 8 sequences |
| headings while moving | 11, from -100 to +100 deg of travel |
| turning cost / look-away cost | 0.2 / 0.05 cells per deg |
| waypoint distance / send next at | 3 m / 1.5 m |
| rates | coverage 10 Hz, map apply 5 Hz, target 0.5 Hz, look-ahead 2 Hz, yaw 20 Hz, local map 5 Hz, shared map 1 Hz |

All in `config/fsm_safmc.yaml`.

---

## 13. Not yet known

| Item | Effect | When it gets settled |
|---|---|---|
| Real camera footprint [TEST] | If wrong, cells get marked explored that the camera never saw, and victims could be missed. A level camera at 1 m should first see floor about 1.3 m ahead (my estimate). Markers on the floor may also be hard to detect at such a flat angle. | your projection test, before real flights |
| Map message and merging | Teammate must agree. With "take the maximum" merging, a cell one drone freed stays occupied if another drone still has it. | before multi-drone |
| Spots the LiDAR never sees (behind pillars) | They produce no frontier, so they could be left out. | counted in the simulator |
| Time from goal to movement | decides waypoint timing | step 6 |
| CPU with everything running | may force lower rates | steps 4 to 6 |

**Not in this plan:** map merging, sharing targets between drones, landing, marker handling,
take-off, localisation, trajectory planning.
