"""Choose where to look from next: a spot and a heading."""
from dataclasses import dataclass

import numpy as np

from .camera_footprint import Footprint, ViewTemplates
from .frontier import candidate_cells, frontier_cells
from .path_search import backtrace, dijkstra, near


@dataclass
class Target:
    cell: int               # flat index of the spot
    x: float
    y: float
    yaw: float
    gain: int               # unexplored cells the camera would cover from there
    distance: float         # path length, m
    score: float
    cells: np.ndarray       # the cells behind `gain`


@dataclass
class Choice:
    best: Target            # None: nothing to look at anywhere
    current: Target         # the current target re-evaluated, or None if no longer valid
    traversable: np.ndarray
    goal_ok: np.ndarray
    parent: np.ndarray

    def path(self, cell):
        return backtrace(self.parent, cell)


def score(rule, gain, distance, c, resolution):
    """Larger is better. `discount` is the chosen rule; the others are for comparison."""
    if rule == 'discount':
        return gain * np.exp(-distance / c['lambda'])
    if rule == 'nearest':
        return -distance
    if rule == 'weighted':
        return gain * resolution ** 2 - c['weighted_distance'] * distance
    if rule == 'ratio':
        return gain / max(distance, 0.5)
    raise ValueError(f'unknown rule {rule!r}')


def better_enough(best, current, hysteresis):
    """Is `best` more than the margin above `current`? Also right for negative scores."""
    return best - current > hysteresis * abs(current)


def count_around(mask, r):
    """For each cell, the number of True cells in the square of half-width r around it."""
    total = np.pad(mask.astype(np.int64), ((r + 1, r), (r + 1, r))).cumsum(0).cumsum(1)
    k = 2 * r + 1
    return total[k:, k:] - total[:-k, k:] - total[k:, :-k] + total[:-k, :-k]


class TargetSelector:

    def __init__(self, grid, camera, c):
        self.grid = grid
        self.c = c
        self.templates = ViewTemplates(grid, Footprint.from_config(camera), c['yaw_bins'])

    def fields(self, occupied, seen, drone):
        """(traversable, goal_ok, distance, parent) for the drone at (x, y)."""
        g = self.grid
        traversable = seen & ~near(occupied, self.c['path_clearance'], g.resolution)
        ix, iy = (int(v) for v in g.cell(*drone))
        ix, iy = min(max(ix, 0), g.width - 1), min(max(iy, 0), g.height - 1)
        # Let the drone leave the spot it is in even if something is now close to it.
        start = np.zeros(g.shape, bool)
        start[iy, ix] = True
        traversable |= near(start, 0.5, g.resolution) & ~occupied
        close = near(occupied, self.c['goal_clearance'], g.resolution)
        goal_ok = traversable & ~close
        distance, parent = dijkstra(traversable, (ix, iy), g.resolution, close, self.c['near_obstacle_cost'])
        return traversable, goal_ok & np.isfinite(distance), distance, parent

    def choose(self, occupied, seen, explored, drone, blacklist, current=None):
        """drone = (x, y). blacklist = boolean layer. current = flat index of the current spot."""
        g, c = self.grid, self.c
        traversable, goal_ok, distance, parent = self.fields(occupied, seen, drone)
        unexplored = seen & ~explored & ~occupied
        occupied_p = self.templates.padded(occupied)
        wanted_p = self.templates.padded(unexplored)
        allowed = goal_ok & ~blacklist
        spacing = max(1, round(c['candidate_spacing'] / g.resolution))

        def evaluate(cell):
            iy, ix = divmod(int(cell), g.width)
            cells, by_yaw = self.templates.view(occupied_p, wanted_p, ix, iy)
            gains = by_yaw.sum(axis=1)
            k = int(np.argmax(gains))
            if gains[k] < c['min_gain']:
                return None
            x, y = g.center(ix, iy)
            d = float(distance[iy, ix])
            return Target(int(cell), float(x), float(y), float(self.templates.yaws[k]), int(gains[k]), d,
                          float(score(c['rule'], int(gains[k]), d, c, g.resolution)), cells[by_yaw[k]])

        best = None
        edge = frontier_cells(occupied, seen, explored)
        if edge.any():
            zone = near(edge, c['candidate_reach'], g.resolution)
            cells = candidate_cells(allowed, zone, spacing, c['max_candidates'])
            # The drone's own cell: it may only need to turn.
            here = np.flatnonzero((distance == 0) & allowed)
            for cell in np.union1d(cells, here):
                target = evaluate(cell)
                if target is not None and (best is None or target.score > best.score):
                    best = target
            if best is None:
                # Only a sample was tried. Before giving up, try every spot that has enough
                # unexplored floor around it at all.
                reach = self.templates.pad - 1
                enough = count_around(unexplored, reach) >= c['min_gain']
                for cell in np.flatnonzero(allowed & zone & enough):
                    target = evaluate(cell)
                    if target is not None and (best is None or target.score > best.score):
                        best = target
        kept = None
        if current is not None and allowed.flat[current]:
            kept = evaluate(current)
        return Choice(best, kept, traversable, goal_ok, parent)
