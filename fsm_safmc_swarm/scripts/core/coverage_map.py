"""The map: occupied (from LiDAR), seen (LiDAR has checked it), explored (camera has covered it).

Beam rule: a beam that stops in a cell means occupied, one that passes through means empty, and a
cell no beam reaches is left alone. A pass only counts towards erasing an occupied cell if the beam
crosses it at about the height of the earlier hits (it did not just fly over the thing) and more
than clear_margin short of its own end point. See plan.md section 4.
"""
import numpy as np

from .grid import traverse

UNEXPLORED, EXPLORED, OCCUPIED = 0, 1, 2


class CoverageMap:

    def __init__(self, grid, z_min, z_max, update_range, free_after_windows,
                 clear_margin=0.0, clear_height_tolerance=np.inf):
        self.grid = grid
        self.clear_margin = clear_margin
        self.clear_height_tolerance = clear_height_tolerance
        self.z_min = z_min
        self.z_max = z_max
        self.update_range = update_range
        self.free_after_windows = free_after_windows
        self.occupied = np.zeros(grid.shape, bool)
        self.seen = np.zeros(grid.shape, bool)
        self.explored = np.zeros(grid.shape, bool)
        self.pass_count = np.zeros(grid.shape, np.int32)
        # Heights at which each cell has been hit (empty range: lo > hi).
        self.hit_lo = np.full(grid.shape, np.inf)
        self.hit_hi = np.full(grid.shape, -np.inf)
        self._new_window()

    def _new_window(self):
        self._hit = np.zeros(self.grid.shape, bool)
        self._hit_lo = np.full(self.grid.shape, np.inf)
        self._hit_hi = np.full(self.grid.shape, -np.inf)
        self._touched = np.zeros(self.grid.shape, bool)     # any beam, for `seen`
        self._passed = np.zeros(self.grid.shape, bool)      # passes that count towards erasing

    @classmethod
    def from_config(cls, grid, c):
        return cls(grid, c['z_min'], c['z_max'], c['update_range'], c['free_after_windows'],
                   c['clear_margin'], c['clear_height_tolerance'])

    def add_cloud(self, points, lidar_origin):
        """Collect one cloud: points (N, 3) and the LiDAR position (3,), both in the map frame."""
        p = np.asarray(points, float).reshape(-1, 3)
        o = np.asarray(lidar_origin, float)
        p = p[(p[:, 2] >= self.z_min) & (p[:, 2] <= self.z_max)]
        if len(p) == 0:
            return
        d = p - o
        dist = np.hypot(d[:, 0], d[:, 1])
        hit = dist <= self.update_range
        # Fraction of each beam that is within range.
        t_end = np.where(hit, 1.0, self.update_range / np.maximum(dist, 1e-9))
        # A beam only tells us about the band where it is inside the band. This matters when the
        # LiDAR itself is below or above it (on the ground, during take-off).
        t_start = np.zeros(len(p))
        for bound, outside in ((self.z_min, o[2] < self.z_min), (self.z_max, o[2] > self.z_max)):
            if outside:
                t_start = (bound - o[2]) / d[:, 2]
        keep = t_start <= t_end
        d, dist, hit, t_start, t_end = d[keep], dist[keep], hit[keep], t_start[keep], t_end[keep]
        if len(d) == 0:
            return

        ix, iy, valid = traverse(self.grid,
                                 o[0] + t_start * d[:, 0], o[1] + t_start * d[:, 1],
                                 o[0] + t_end * d[:, 0], o[1] + t_end * d[:, 1])
        last = valid.sum(axis=1) - 1
        is_end = np.zeros_like(valid)
        is_end[np.arange(len(d)), last] = hit
        inside = valid & self.grid.inside(ix, iy)

        ends = inside & is_end
        rows = np.nonzero(ends)[0]
        cells = (iy[ends], ix[ends])
        z = o[2] + d[rows, 2]
        self._hit[cells] = True
        np.minimum.at(self._hit_lo, cells, z)
        np.maximum.at(self._hit_hi, cells, z)

        passing = inside & ~is_end
        rows = np.nonzero(passing)[0]
        cells = (iy[passing], ix[passing])
        self._touched[cells] = True
        # Where along its beam each crossed cell lies: 0 at the LiDAR, 1 at the measured point.
        cx, cy = self.grid.center(cells[1], cells[0])
        s = ((cx - o[0]) * d[rows, 0] + (cy - o[1]) * d[rows, 1]) / np.maximum(dist[rows] ** 2, 1e-9)
        s = np.clip(s, 0.0, 1.0)
        z = o[2] + s * d[rows, 2]
        short_of_end = np.where(hit[rows], (1.0 - s) * dist[rows], np.inf)
        counts = short_of_end > self.clear_margin
        if np.isfinite(self.clear_height_tolerance):
            counts &= ((z >= self.hit_lo[cells] - self.clear_height_tolerance)
                       & (z <= self.hit_hi[cells] + self.clear_height_tolerance))
        self._passed[cells[0][counts], cells[1][counts]] = True

    def apply_window(self):
        """Apply what was collected since the last call. A hit always beats a pass-through."""
        hit, passed = self._hit, self._passed & ~self._hit
        self.seen |= self._hit | self._touched
        self.occupied[hit] = True
        self.pass_count[hit] = 0
        np.minimum(self.hit_lo, self._hit_lo, out=self.hit_lo)
        np.maximum(self.hit_hi, self._hit_hi, out=self.hit_hi)
        # Windows in which a cell was neither hit nor passed leave its count as it is.
        counting = passed & self.occupied
        self.pass_count[counting] += 1
        freed = counting & (self.pass_count >= self.free_after_windows)
        self.occupied[freed] = False
        self.pass_count[freed] = 0
        self.hit_lo[freed] = np.inf
        self.hit_hi[freed] = -np.inf
        self._new_window()

    def mark_explored(self, cells):
        """cells: flat indices the camera covers right now."""
        cells = cells[~self.occupied.ravel()[cells]]
        self.explored.ravel()[cells] = True

    def state(self):
        """Tri-state view. Occupied wins over explored; explored is never forgotten underneath."""
        s = np.full(self.grid.shape, UNEXPLORED, np.uint8)
        s[self.explored] = EXPLORED
        s[self.occupied] = OCCUPIED
        return s
