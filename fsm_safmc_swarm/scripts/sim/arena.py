"""Random arenas following the field description in the design notes (section 2).

18 x 18 m. Start area 18 x 5 m along the south edge; known search area 11 x 6.5 m and victim
reporting area 7 x 6.5 m above it; unknown search area 18 x 6.5 m behind a doorway in the north.
Gaps between walls at least 2 m, around pillars at least 1.5 m.

Assumptions: the doorway is open and 2 m wide, the start and reporting areas are empty, and there
is a solid outer wall. Wall ends sit on cell centres.
"""
from dataclasses import dataclass

import numpy as np

from core.camera_footprint import ViewTemplates
from core.grid import traverse
from core.path_search import dijkstra, near
from sim.world import box

START = (0.05, -6.45, np.pi / 2)        # x, y, yaw
DOOR_WALL_Y = 2.55
PILLAR_RADIUS, PILLAR_BASE = 0.15, 0.25
WALL_GAP, PILLAR_GAP = 2.0, 1.5


@dataclass
class Arena:
    walls: list             # (x0, y0, x1, y1)
    pillars: list           # (x, y, radius)
    occupied: np.ndarray    # true occupancy on the grid
    viewable: np.ndarray    # free cells the camera could cover from somewhere safe


def snap(v):
    return float(np.floor(v / 0.1) * 0.1 + 0.05)


def point_segment(px, py, s):
    ax, ay, bx, by = s
    dx, dy = bx - ax, by - ay
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / max(dx * dx + dy * dy, 1e-12), 0, 1)
    return float(np.hypot(px - ax - t * dx, py - ay - t * dy))


def segment_gap(a, b):
    """Distance between two segments that do not cross (all walls here are axis aligned)."""
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    if (min(ax0, ax1) <= max(bx0, bx1) and min(bx0, bx1) <= max(ax0, ax1)
            and min(ay0, ay1) <= max(by0, by1) and min(by0, by1) <= max(ay0, ay1)):
        return 0.0
    return min(point_segment(ax0, ay0, b), point_segment(ax1, ay1, b),
               point_segment(bx0, by0, a), point_segment(bx1, by1, a))


def layout(rng, n_walls=4, n_pillars=6, joined=False):
    """joined: about half the walls start at the end of another, making corners and alcoves."""
    walls = box(-8.95, -8.95, 8.95, 8.95)
    door = snap(rng.uniform(-6, 6))
    walls += [(-8.95, DOOR_WALL_Y, door - 1.0, DOOR_WALL_Y), (door + 1.0, DOOR_WALL_Y, 8.95, DOOR_WALL_Y)]
    areas = ((-9, -4, 2, 2.5), (-9, 2.5, 9, 9))          # known search, unknown search

    def spot():
        x0, y0, x1, y1 = areas[rng.integers(2)]
        return rng.uniform(x0, x1), rng.uniform(y0, y1), (x0, y0, x1, y1)

    inner = []
    for _ in range(2000):
        if len(inner) == n_walls:
            break
        parent = None
        if joined and inner and rng.random() < 0.5:     # perpendicular, from one end of a wall
            parent = inner[rng.integers(len(inner))]
            x, y = parent[:2] if rng.random() < 0.5 else parent[2:]
            x0, y0, x1, y1 = areas[0] if parent[1] < DOOR_WALL_Y else areas[1]
            d = rng.uniform(2.05, 3.5) * (1 if rng.random() < 0.5 else -1)
            if parent[1] == parent[3]:
                seg = (x, min(y, snap(y + d)), x, max(y, snap(y + d)))
            else:
                seg = (min(x, snap(x + d)), y, max(x, snap(x + d)), y)
        else:
            x, y, (x0, y0, x1, y1) = spot()
            length = rng.uniform(1.5, 4.0)
            if rng.random() < 0.5:
                seg = (snap(x), snap(y), snap(x + length), snap(y))
            else:
                seg = (snap(x), snap(y), snap(x), snap(y + length))
        if seg[0] < x0 or seg[1] < y0 or seg[2] > x1 or seg[3] > y1:
            continue
        if all(segment_gap(seg, w) >= WALL_GAP for w in walls + inner if w != parent):
            inner.append(seg)
    walls += inner
    pillars = []
    for _ in range(2000):
        if len(pillars) == n_pillars:
            break
        x, y, _area = spot()
        if (all(point_segment(x, y, w) - PILLAR_BASE >= PILLAR_GAP for w in walls)
                and all(np.hypot(x - px, y - py) - 2 * PILLAR_BASE >= PILLAR_GAP for px, py, _ in pillars)):
            pillars.append((float(x), float(y), PILLAR_RADIUS))
    return walls, pillars


def rasterise(grid, walls, pillars):
    occ = np.zeros(grid.shape, bool)
    w = np.array(walls)
    ix, iy, valid = traverse(grid, w[:, 0], w[:, 1], w[:, 2], w[:, 3])
    valid &= grid.inside(ix, iy)
    occ[iy[valid], ix[valid]] = True
    cx, cy = grid.center(*np.meshgrid(np.arange(grid.width), np.arange(grid.height)))
    for x, y, r in pillars:
        occ |= np.hypot(cx - x, cy - y) <= r
    return occ


def viewable_cells(grid, occupied, footprint, yaw_bins=16, stride=2):
    """Free cells some safe position and heading would cover. Cells touching an obstacle are left
    out: which side of the cell boundary a noisy point falls on decides those."""
    templates = ViewTemplates(grid, footprint, yaw_bins)
    start = tuple(int(v) for v in grid.cell(*START[:2]))
    dist, _ = dijkstra(~near(occupied, 0.35, grid.resolution), start, grid.resolution)
    free = ~occupied
    occupied_p, free_p = templates.padded(occupied), templates.padded(free)
    out = np.zeros(grid.shape, bool)
    for iy, ix in zip(*np.nonzero(np.isfinite(dist))):
        if ix % stride == 0 and iy % stride == 0:
            cells, by_yaw = templates.view(occupied_p, free_p, ix, iy)
            out.ravel()[cells[by_yaw.any(axis=0)]] = True
    return out & ~near(occupied, 0.15, grid.resolution)


def make(seed, grid, footprint, **layout_options):
    walls, pillars = layout(np.random.default_rng(seed), **layout_options)
    occ = rasterise(grid, walls, pillars)
    return Arena(walls, pillars, occ, viewable_cells(grid, occ, footprint))
