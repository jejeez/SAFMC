#!/usr/bin/env python3
"""One simulated exploration. `python3 scripts/sim/run.py SEED [OUTPUT_DIR]`."""
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint, visible_cells       # noqa: E402
from core.config import load_config                              # noqa: E402
from core.coverage_map import CoverageMap                        # noqa: E402
from core.explorer import Explorer, Observation                  # noqa: E402
from core.grid import Grid                                       # noqa: E402
from core.path_search import near                                # noqa: E402
from sim import arena as arenas                                  # noqa: E402
from sim.drone import Drone                                      # noqa: E402
from sim.world import lidar_message                              # noqa: E402

DT = 0.1
LIDAR_EVERY = 2                 # steps: one 200 ms cloud per map window
LIDAR_POINTS = 500              # per 200 ms, under 7 cm apart at the 8.5 m update range
TIME_LIMIT = 600.0              # the 10-minute run


def run(seed, changes=None, time_limit=TIME_LIMIT, record=None, arena=None, stop_at=None):
    """changes: overrides for the exploration settings. record: list to append frames to.
    stop_at: end early once this fraction of the viewable floor is covered."""
    cfg = load_config()
    cfg['exploration'].update(changes or {})
    grid = Grid.from_config(cfg['grid'])
    fp = Footprint.from_config(cfg['camera'])
    arena = arena or arenas.make(seed, grid, fp)
    rng = np.random.default_rng(1000 + seed)
    cmap = CoverageMap.from_config(grid, cfg['lidar_map'])
    drone = Drone(grid, arena.occupied, *arenas.START)
    explorer = Explorer(grid, cfg['camera'], cfg['exploration'])
    close = near(arena.occupied, 0.2, grid.resolution)

    height = cfg['camera']['flight_height']
    band = (cfg['lidar_map']['z_min'], cfg['lidar_map']['z_max'])

    def scan():
        cloud = lidar_message(drone.x, drone.y, drone.yaw, arena.walls, arena.pillars, rng, band, LIDAR_POINTS)
        cmap.add_cloud(cloud, (drone.x, drone.y, height))
        cmap.apply_window()

    def look():
        cmap.mark_explored(visible_cells(grid, cmap.occupied, drone.x, drone.y, drone.yaw, fp))

    for _ in range(10):         # hovering before the start: the map builds up
        scan()
        look()

    curve, spent, close_passes, was_close = [], [], 0, False
    moving_steps = aside_steps = 0
    total = arena.viewable.sum()
    path = [(drone.x, drone.y)]
    yaws = [drone.yaw]
    path99 = None
    def snapshot(t, coverage):
        return dict(t=t, occupied=cmap.occupied.copy(), seen=cmap.seen.copy(), explored=cmap.explored.copy(),
                    pose=(drone.x, drone.y, drone.yaw), path=list(path), yaws=list(yaws),
                    target=explorer.target, state=explorer.state.name, coverage=coverage)

    for step in range(int(time_limit / DT)):
        t = step * DT
        if step % LIDAR_EVERY == 0:
            scan()
        look()
        start = time.perf_counter()
        cmd = explorer.update(Observation(t, drone.x, drone.y, drone.yaw, drone.speed,
                                          cmap.occupied, cmap.seen, cmap.explored))
        spent.append(time.perf_counter() - start)
        drone.command(t, cmd.goal, cmd.yaw)
        before = (drone.x, drone.y)
        drone.step(t, DT)
        dx, dy = drone.x - before[0], drone.y - before[1]
        if np.hypot(dx, dy) > 0.02:             # how often is the nose well away from forward?
            moving_steps += 1
            off = (drone.yaw - np.arctan2(dy, dx) + np.pi) % (2 * np.pi) - np.pi
            aside_steps += abs(off) > np.radians(30)

        ix, iy = grid.cell(drone.x, drone.y)
        is_close = bool(close[iy, ix])
        close_passes += is_close and not was_close
        was_close = is_close
        if step % 10 == 0:
            path.append((drone.x, drone.y))
            yaws.append(drone.yaw)
            curve.append((cmap.explored & arena.viewable).sum() / total)
            if path99 is None and curve[-1] >= 0.99:
                path99 = round(drone.travelled, 1)
            if record is not None:
                record.append(snapshot(t, curve[-1]))
        if explorer.state.name == 'DONE':
            break
        if stop_at is not None and curve and curve[-1] >= stop_at:
            break

    curve.append((cmap.explored & arena.viewable).sum() / total)
    if record is not None:              # the finished state
        record.append(snapshot(t, curve[-1]))

    def reached(fraction):
        return next((float(k) for k, v in enumerate(curve) if v >= fraction), None)

    spent = np.array(spent) * 1000
    heavy = spent[spent > 5]
    return dict(seed=seed, done=explorer.state.name == 'DONE', time=round(t, 1), coverage=float(curve[-1]),
                t95=reached(0.95), t99=reached(0.99), t100=reached(0.9999), path=round(drone.travelled, 1), path99=path99,
                close_passes=close_passes, goal_shifts=drone.shifts, **explorer.counts,
                aside=round(aside_steps / max(moving_steps, 1), 3),
                choose_ms_mean=float(heavy.mean()) if len(heavy) else 0.0,
                choose_ms_max=float(spent.max()), curve=[round(float(v), 4) for v in curve])


if __name__ == '__main__':
    started = time.time()
    result = run(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
    result.pop('curve')
    print(result)
    print(f'computed in {time.time() - started:.0f} s')
