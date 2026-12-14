# swarm_ws (branch noetic)

- ROS 1 Noetic, Ubuntu 20.04, Jetson Orin NX. Workspace at `~/SAFMC/swarm_ws`.
- Change nothing on the drone outside `~/SAFMC`. `~/aeromaze` and `~/ros` are read-only: do not edit,
  build in, or delete anything there.
- LIO, planner and camera code is changed ONLY here (`src/`).
- Exploration layer: `src/fsm_safmc_swarm` (submodule, branch `noetic`); settled answers in its `DECISIONS.md`.

## Building
    source /opt/ros/noetic/setup.bash && cd ~/SAFMC/swarm_ws
    catkin build -j4        # catkin_tools; never catkin_make
