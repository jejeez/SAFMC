#!/usr/bin/env python3
"""Step 1 check: fly a fixed route through a made-up room and draw what the map holds.

    python3 scripts/sim/demo_map.py OUTPUT_DIR
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint, marking_allowed, visible_cells  # noqa: E402
from core.config import load_config                                         # noqa: E402
from core.coverage_map import CoverageMap                                   # noqa: E402
from core.grid import Grid                                                  # noqa: E402
from sim.draw import Panel, grid_image                                      # noqa: E402
from sim.world import box, lidar_message                                    # noqa: E402

WALLS = box(-4, -4, 6, 4) + [(2, -4, 2, 0.5), (2, 2, 2, 4)]   # a room split by a wall with a 1.5 m door
PILLARS = [(-1.5, 1.5, 0.2), (0.5, -2.0, 0.2), (4.0, -1.5, 0.25)]
ROUTE = [(0, 0), (-2.5, -0.5), (-2.5, 2.6), (0.6, 1.25), (3.4, 1.25), (4.8, 2.6), (4.8, -2.8), (3.0, -3.0)]
SPEED, YAW_RATE, DT = 1.0, np.radians(45), 0.01
SNAPSHOTS = (4.0, 9.0, 17.0)                                   # seconds, plus the end


def person(t):
    """Stands 2.5 m ahead for 3 s, walks south at 0.8 m/s, then leaves the room's far corner."""
    return (-2.0, float(np.clip(-0.5 - 0.8 * max(t - 3.0, 0.0), -3.5, -0.5)), 0.25) if t < 7.0 else (-3.5, -3.5, 0.25)


def fly():
    """Yield (t, x, y, yaw): along the route, nose following the direction of travel."""
    x, y, yaw, t = 0.0, 0.0, np.pi, 0.0
    for tx, ty in ROUTE[1:]:
        while np.hypot(tx - x, ty - y) > 0.02:
            heading = np.arctan2(ty - y, tx - x)
            err = (heading - yaw + np.pi) % (2 * np.pi) - np.pi
            yaw += np.clip(err, -YAW_RATE * DT, YAW_RATE * DT)
            if abs(err) <= np.radians(100):
                step = min(SPEED * DT, np.hypot(tx - x, ty - y))
                x, y = x + step * np.cos(heading), y + step * np.sin(heading)
            t += DT
            yield t, x, y, yaw


def main(out_dir):
    cfg = load_config()
    grid = Grid.from_config(cfg['grid'])
    cmap = CoverageMap.from_config(grid, cfg['lidar_map'])
    cam = cfg['camera']
    fp = Footprint.from_config(cam)
    rng = np.random.default_rng(7)
    window_steps = round(cfg['lidar_map']['window_s'] / DT)
    camera_steps = round(1.0 / cam['rate_hz'] / DT)

    panels, path, pending = [], [], list(SNAPSHOTS)
    height = cam['flight_height']
    band = (cfg['lidar_map']['z_min'], cfg['lidar_map']['z_max'])

    def snapshot(t, x, y, yaw):
        p = Panel(cmap, (-4.5, -4.5, 6.5, 4.5), 6, f't = {t:.0f} s')
        p.line(path)
        p.drone(x, y, yaw, fp)
        px, py, r = person(t)
        p.circle(px, py, r)
        panels.append(p)

    for i, (t, x, y, yaw) in enumerate(fly(), 1):
        cmap.add_cloud(lidar_message(x, y, yaw, WALLS, PILLARS + [person(t)], rng, band), (x, y, height))
        if i % window_steps == 0:
            cmap.apply_window()
        if i % camera_steps == 0 and marking_allowed(height, t, t, cam):
            cmap.mark_explored(visible_cells(grid, cmap.occupied, x, y, yaw, fp))
        if i % 10 == 0:
            path.append((x, y))
        if pending and t >= pending[0]:
            pending.pop(0)
            snapshot(t, x, y, yaw)
    snapshot(t, x, y, yaw)

    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out = Path(out_dir) / 'step1_made_up_room.png'
    grid_image(panels, 2, 'Step 1: map and camera coverage, made-up room, drone flying a fixed route').save(out)
    print(out)
    print(f'explored {cmap.explored.sum() * grid.resolution ** 2:.1f} m2, occupied cells {cmap.occupied.sum()}')
    cx, cy = grid.center(*np.meshgrid(np.arange(grid.width), np.arange(grid.height)))
    left_by_person = (np.hypot(cx + 2.0, cy + 0.5) < 0.3)
    print(f'occupied cells left where the person first stood: {int((cmap.occupied & left_by_person).sum())}')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else '.')
