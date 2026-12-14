#!/usr/bin/env python3
"""One flight in an arena with many walls, look-ahead on: `complex.py SEED OUTPUT_DIR [FLIGHT_DIR]`.

Draws the flight. With FLIGHT_DIR it also saves it for the C++ comparison and timing.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint                      # noqa: E402
from core.config import load_config                              # noqa: E402
from core.grid import Grid                                       # noqa: E402
from sim import arena as arenas                                  # noqa: E402
from sim.compare_yaw import KEY, UNCOVERED                       # noqa: E402
from sim.draw import grid_image                                  # noqa: E402
from sim.golden import flight                                    # noqa: E402
from sim.replay import panel                                     # noqa: E402

WALLS = 12


def main(seed, out_dir, flight_dir):
    cfg = load_config()
    grid = Grid.from_config(cfg['grid'])
    fp = Footprint.from_config(cfg['camera'])
    arena = arenas.make(seed, grid, fp, n_walls=WALLS, joined=True)
    frames = []
    r, _ = flight(Path(flight_dir) / f'flight_complex{seed}.bin', seed, arena=arena, record=frames)

    end = len(frames) - 1
    panels = [panel(grid, frames[end * k // 4], fp, 4) for k in (1, 2, 3, 4)]
    left = ~arena.occupied & ~frames[-1]['explored']
    last = panels[-1]
    for iy, ix in zip(*np.nonzero(left)):
        a, b = last.px(*grid.center(ix, iy))
        last.draw.rectangle((a - 2, b - 2, a + 1, b + 1), fill=UNCOVERED)
    walls = len(arena.walls) - 6                # less the outer and doorway walls
    out = Path(out_dir) / f'complex_seed{seed}.png'
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    grid_image(panels, 2, f'Complex arena {seed}: {walls} walls, {len(arena.pillars)} pillars, look-ahead on',
               KEY).save(out)
    print(f'complex {seed}: walls {walls}, pillars {len(arena.pillars)}, finished {r["done"]} at {r["time"]} s, '
          f'{100 * r["coverage"]:.2f} %, path {r["path"]} m, close passes {r["close_passes"]}, '
          f'goal shifts {r["goal_shifts"]}, never covered {left.sum() * 0.01:.1f} m2 (counted '
          f'{(left & arena.viewable).sum() * 0.01:.1f})')
    print(out)


if __name__ == '__main__':
    main(int(sys.argv[1]), sys.argv[2], sys.argv[3])
