#!/usr/bin/env python3
"""Animation and snapshots of one simulated exploration: `replay.py SEED OUTPUT_DIR [MIN_GAIN]`."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint                      # noqa: E402
from core.config import load_config                              # noqa: E402
from core.grid import Grid                                       # noqa: E402
from sim import arena as arenas                                  # noqa: E402
from sim.draw import Panel, grid_image                           # noqa: E402
from sim.run import run                                          # noqa: E402

TARGET = (200, 40, 160)
NOSE = (240, 110, 0)


class Layers:
    def __init__(self, grid, frame):
        self.grid = grid
        self.occupied, self.seen, self.explored = frame['occupied'], frame['seen'], frame['explored']


def panel(grid, frame, fp, scale):
    p = Panel(Layers(grid, frame), (-9, -9, 9, 9), scale,
              f"t = {frame['t']:.0f} s   {100 * frame['coverage']:.1f} % covered   {frame['state']}")
    p.line(frame['path'])
    for (x, y), yaw in list(zip(frame['path'], frame['yaws']))[::2]:     # where the nose pointed
        p.line([(x, y), (x + 0.45 * np.cos(yaw), y + 0.45 * np.sin(yaw))], NOSE, 2)
    target = frame['target']
    if target is not None and frame['state'] != 'DONE':
        p.circle(target.x, target.y, 0.25, TARGET)
        p.line([(target.x, target.y),
                (target.x + 0.6 * np.cos(target.yaw), target.y + 0.6 * np.sin(target.yaw))], TARGET, 3)
    p.drone(*frame['pose'], fp)
    return p


def main(seed, out_dir, min_gain):
    cfg = load_config()
    grid = Grid.from_config(cfg['grid'])
    fp = Footprint.from_config(cfg['camera'])
    arena = arenas.make(seed, grid, fp)
    frames = []
    result = run(seed, {'min_gain': min_gain}, record=frames, arena=arena)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    images = [panel(grid, f, fp, 3).image for f in frames[::2]]        # one picture per 2 s
    images[0].save(out / f'step2_replay_seed{seed}.gif', save_all=True, append_images=images[1:],
                   duration=[120] * (len(images) - 1) + [4000], loop=0, optimize=True)

    picks = [frames[int(round(k))] for k in np.linspace(len(frames) / 6, len(frames) - 1, 6)]
    grid_image([panel(grid, f, fp, 3) for f in picks], 3,
               f'Step 2: one exploration, arena {seed} (purple = current target and its heading)'
               ).save(out / f'step2_snapshots_seed{seed}.png')
    result.pop('curve')
    print(result)


if __name__ == '__main__':
    main(int(sys.argv[1]), sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 1)
