# swarm_ws

- All work happens inside this workspace.
- Changes to LIO or planner code and config are made ONLY here. Do not modify `~/ros2_ws`.
  `~/mavros_ws` was deliberately not copied; scripts still use it where they did before.
- Design context: `~/fsm_safmc_swarm_context.md` (section 20 = what the drone code really does).
- Settled answers since then: `src/fsm_safmc_swarm/DECISIONS.md`.

## Building (verified 2026-12-14, all 8 packages)
Do not source `~/ros2_ws` first. Full parallelism runs out of memory on the Pi (compiler gets killed).

    source /opt/ros/jazzy/setup.bash && cd ~/swarm_ws
    MAKEFLAGS=-j2 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
