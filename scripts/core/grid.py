"""The 2D grid and exact ray traversal.

Arrays are indexed [iy, ix] (row-major, x fastest), like nav_msgs/OccupancyGrid.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float

    @classmethod
    def from_config(cls, c):
        return cls(round(c['size_x'] / c['resolution']), round(c['size_y'] / c['resolution']),
                   c['resolution'], c['origin_x'], c['origin_y'])

    @property
    def shape(self):
        return (self.height, self.width)

    def cell(self, x, y):
        """(ix, iy) of the cell containing (x, y). May be outside the grid."""
        ix = np.floor((np.asarray(x) - self.origin_x) / self.resolution).astype(np.int64)
        iy = np.floor((np.asarray(y) - self.origin_y) / self.resolution).astype(np.int64)
        return ix, iy

    def inside(self, ix, iy):
        return (ix >= 0) & (ix < self.width) & (iy >= 0) & (iy < self.height)

    def center(self, ix, iy):
        return (self.origin_x + (np.asarray(ix) + 0.5) * self.resolution,
                self.origin_y + (np.asarray(iy) + 0.5) * self.resolution)


def traverse(grid, x0, y0, x1, y1):
    """Every cell crossed by each segment (x0,y0)->(x1,y1), start and end cells included.

    Amanatides-Woo traversal, vectorised over segments. Successive cells share an edge, so a ray
    cannot slip between two diagonally touching obstacle cells.

    Returns (ix, iy, valid), each of shape (n_segments, longest_path). valid marks the used entries;
    cells may lie outside the grid.
    """
    u0 = (np.atleast_1d(x0).astype(float) - grid.origin_x) / grid.resolution
    v0 = (np.atleast_1d(y0).astype(float) - grid.origin_y) / grid.resolution
    u1 = (np.atleast_1d(x1).astype(float) - grid.origin_x) / grid.resolution
    v1 = (np.atleast_1d(y1).astype(float) - grid.origin_y) / grid.resolution
    u0, v0, u1, v1 = np.broadcast_arrays(u0, v0, u1, v1)

    cx = np.floor(u0).astype(np.int64)
    cy = np.floor(v0).astype(np.int64)
    ex = np.floor(u1).astype(np.int64)
    ey = np.floor(v1).astype(np.int64)
    rem_x = np.abs(ex - cx)
    rem_y = np.abs(ey - cy)
    steps = rem_x + rem_y
    n = int(steps.max(initial=0)) + 1

    sx = np.sign(ex - cx)
    sy = np.sign(ey - cy)
    du = u1 - u0
    dv = v1 - v0
    with np.errstate(divide='ignore', invalid='ignore'):
        t_dx = np.where(du != 0, 1.0 / np.abs(du), np.inf)
        t_dy = np.where(dv != 0, 1.0 / np.abs(dv), np.inf)
        t_x = np.where(du > 0, (cx + 1 - u0) * t_dx, (u0 - cx) * t_dx)
        t_y = np.where(dv > 0, (cy + 1 - v0) * t_dy, (v0 - cy) * t_dy)

    ix = np.empty((len(cx), n), dtype=np.int64)
    iy = np.empty((len(cx), n), dtype=np.int64)
    ix[:, 0] = cx
    iy[:, 0] = cy
    for k in range(1, n):
        step_x = (rem_x > 0) & ((rem_y == 0) | (t_x <= t_y + 1e-9))     # exact corners: x first
        step_y = ~step_x & (rem_y > 0)
        cx = cx + np.where(step_x, sx, 0)
        cy = cy + np.where(step_y, sy, 0)
        t_x = np.where(step_x, t_x + t_dx, t_x)
        t_y = np.where(step_y, t_y + t_dy, t_y)
        rem_x = rem_x - step_x
        rem_y = rem_y - step_y
        ix[:, k] = cx
        iy[:, k] = cy
    valid = np.arange(n)[None, :] <= steps[:, None]
    return ix, iy, valid
