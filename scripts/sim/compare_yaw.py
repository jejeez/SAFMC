#!/usr/bin/env python3
"""One arena with and without the yaw look-ahead, side by side: `compare_yaw.py SEED OUTPUT_DIR [MIN_GAIN]`."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint                      # noqa: E402
from core.config import load_config                              # noqa: E402
from core.grid import Grid                                       # noqa: E402
from sim import arena as arenas                                  # noqa: E402
from sim.draw import (DRONE, EXPLORED, NEVER_SEEN, OCCUPIED, SEEN, font, grid_image)  # noqa: E402
from sim.replay import NOSE, TARGET, panel                                     # noqa: E402
from sim.run import run                                          # noqa: E402

TIMES = (60, 150)       # plus the finished flight
UNCOVERED = (220, 45, 45)
KEY = ((NEVER_SEEN, 'not checked'), (SEEN, 'LiDAR: empty'), (EXPLORED, 'camera covered'), (OCCUPIED, 'occupied'),
       (DRONE, 'drone and path'), (NOSE, 'nose direction'), (TARGET, 'target'), (UNCOVERED, 'never covered (end)'))


def main(seed, out_dir, min_gain):
    cfg = load_config()
    grid = Grid.from_config(cfg['grid'])
    fp = Footprint.from_config(cfg['camera'])
    arena = arenas.make(seed, grid, fp)
    panels = []
    for name, ahead in (('face forward', False), ('look-ahead', True)):
        frames = []
        r = run(seed, {'min_gain': min_gain, 'lookahead': ahead}, record=frames, arena=arena)
        for t in TIMES:
            panels.append(panel(grid, frames[min(t, len(frames) - 1)], fp, 3))
        last = frames[-1]
        p = panel(grid, last, fp, 3)
        left = ~arena.occupied & ~last['explored']
        for iy, ix in zip(*np.nonzero(left)):
            a, b = p.px(*grid.center(ix, iy))
            p.draw.rectangle((a - 1, b - 1, a + 1, b + 1), fill=UNCOVERED)
        panels.append(p)
        for q in panels[-3:]:
            q.draw.rectangle((0, q.image.height - 28, 150, q.image.height), fill=(255, 255, 255))
            q.draw.text((6, q.image.height - 26), name, fill=(0, 0, 0), font=font(19))
        strip = ~arena.occupied & ~arena.viewable
        print(f'arena {seed} min_gain {min_gain} {name}: finished {r["done"]} at {r["time"]} s, '
              f'{100 * r["coverage"]:.2f} %; never covered {left.sum() * 0.01:.1f} m2, of which counted '
              f'{(left & arena.viewable).sum() * 0.01:.1f} and not counted {(left & strip).sum() * 0.01:.1f} '
              f'(not counted total {strip.sum() * 0.01:.1f})', flush=True)
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out = Path(out_dir) / f'step3_compare_seed{seed}.png'
    grid_image(panels, 3, f'Arena {seed}, minimum gain {min_gain}: top faces forward, bottom looks ahead', KEY).save(out)
    print(out)


if __name__ == '__main__':
    main(int(sys.argv[1]), sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 1)
