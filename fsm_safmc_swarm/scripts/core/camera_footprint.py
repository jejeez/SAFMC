"""Which cells the camera covers from a pose. Used both to mark the map and (later) to predict gain."""
from dataclasses import dataclass

import numpy as np

from .grid import Grid, traverse


@dataclass(frozen=True)
class Footprint:
    """The floor the camera sees: a wedge from `near` to `far` ahead. Its half-widths are given at
    both ends and change evenly between them. Without the far ones it is a rectangle."""
    near: float
    far: float
    near_left: float
    near_right: float
    far_left: float = None
    far_right: float = None

    def __post_init__(self):
        for side in ('left', 'right'):
            if getattr(self, f'far_{side}') is None:
                object.__setattr__(self, f'far_{side}', getattr(self, f'near_{side}'))

    @classmethod
    def from_config(cls, c):
        m = c.get('edge_margin', 0.0)
        return cls(c['near'], c['far'], c['near_left'] - m, c['near_right'] - m,
                   c['far_left'] - m, c['far_right'] - m).shrunk(c.get('shrink_percent', 0.0))

    @property
    def corners(self):
        """(forward, left), going round."""
        return [(self.near, self.near_left), (self.far, self.far_left),
                (self.far, -self.far_right), (self.near, -self.near_right)]

    @property
    def reach(self):
        """Distance to the farthest point."""
        return max(float(np.hypot(x, y)) for x, y in self.corners)

    def shrunk(self, percent):
        """The wedge with `percent` less area: pulled in equally towards its middle, along and across."""
        if not 0.0 <= percent < 100.0:
            raise ValueError(f'shrink_percent must be 0 to less than 100, not {percent}')
        if percent == 0.0:
            return self
        k = float(np.sqrt(1.0 - percent / 100.0))
        middle = 0.5 * (self.near + self.far)
        near = middle - k * (middle - self.near)
        far = middle + k * (self.far - middle)

        def side(a, b, x):
            return k * (a + (b - a) * (x - self.near) / (self.far - self.near))

        return Footprint(near, far, side(self.near_left, self.far_left, near), side(self.near_right, self.far_right, near),
                         side(self.near_left, self.far_left, far), side(self.near_right, self.far_right, far))

    def at_height(self, ratio):
        """The wedge at `ratio` times the height it was measured at, never larger than it: higher up
        the floor comes into view further out; lower down, flat markers stop being read sooner.
        None if nothing is left."""
        near = self.near * max(1.0, ratio)
        far = self.far * min(1.0, float(np.sqrt(max(ratio, 0.0))))
        if near >= far:
            return None

        def side(a, b, x):
            return a + (b - a) * (x - self.near) / (self.far - self.near)

        return Footprint(near, far, side(self.near_left, self.far_left, near), side(self.near_right, self.far_right, near),
                         side(self.near_left, self.far_left, far), side(self.near_right, self.far_right, far))

    def contains(self, bx, by):
        eps = 1e-9
        along = (bx - self.near) / (self.far - self.near)
        left = self.near_left + (self.far_left - self.near_left) * along
        right = self.near_right + (self.far_right - self.near_right) * along
        return (bx >= self.near - eps) & (bx <= self.far + eps) & (by <= left + eps) & (by >= -right - eps)


def visible_cells(grid, occupied, x, y, yaw, fp):
    """Flat indices of free cells whose centre is in the footprint and in line of sight from (x, y)."""
    c, s = np.cos(yaw), np.sin(yaw)
    corners_b = np.array(fp.corners)
    corners_x = x + c * corners_b[:, 0] - s * corners_b[:, 1]
    corners_y = y + s * corners_b[:, 0] + c * corners_b[:, 1]
    lo_x, lo_y = grid.cell(corners_x.min(), corners_y.min())
    hi_x, hi_y = grid.cell(corners_x.max(), corners_y.max())
    ix, iy = np.meshgrid(np.arange(max(lo_x, 0), min(hi_x, grid.width - 1) + 1),
                         np.arange(max(lo_y, 0), min(hi_y, grid.height - 1) + 1))
    ix, iy = ix.ravel(), iy.ravel()

    cx, cy = grid.center(ix, iy)
    bx = c * (cx - x) + s * (cy - y)
    by = -s * (cx - x) + c * (cy - y)
    inside = fp.contains(bx, by)
    ix, iy, cx, cy = ix[inside], iy[inside], cx[inside], cy[inside]
    if len(ix) == 0:
        return np.empty(0, np.int64)

    rx, ry, valid = traverse(grid, x, y, cx, cy)
    check = valid & grid.inside(rx, ry)
    check[:, 0] = False  # the drone's own cell never blocks
    blocked = np.zeros(check.shape, bool)
    blocked[check] = occupied[ry[check], rx[check]]
    clear = ~blocked.any(axis=1)
    return iy[clear] * grid.width + ix[clear]


def marking_allowed(z, now, last_camera_msg, c):
    """True when the drone is at flight height and the camera was heard from recently."""
    return (abs(z - c['flight_height']) <= c['height_tolerance']
            and last_camera_msg is not None
            and now - last_camera_msg <= c['heartbeat_timeout'])


class ViewTemplates:
    """The same view computation, precomputed for a drone standing at a cell centre.

    The cells crossed on the way to each nearby cell are the same wherever the drone stands, so
    they are worked out once. Used to predict gain for many candidate spots and headings.
    """

    def __init__(self, grid, fp, yaw_bins):
        self.grid = grid
        self.yaws = 2 * np.pi * np.arange(yaw_bins) / yaw_bins
        reach = fp.reach
        r = int(np.ceil(reach / grid.resolution))
        dx, dy = (a.ravel() for a in np.meshgrid(np.arange(-r, r + 1), np.arange(-r, r + 1)))
        x, y = dx * grid.resolution, dy * grid.resolution
        c, s = np.cos(self.yaws)[:, None], np.sin(self.yaws)[:, None]
        bx, by = c * x + s * y, -s * x + c * y
        eps = 1e-9
        masks = fp.contains(bx, by)
        used = np.hypot(x, y) <= reach + eps        # everything any heading could cover
        dx, dy, self.masks = dx[used], dy[used], masks[:, used]
        self.fp = fp
        self.off_x, self.off_y = x[used], y[used]

        unit = Grid(1, 1, 1.0, 0.0, 0.0)
        px, py, valid = traverse(unit, 0.5, 0.5, dx + 0.5, dy + 0.5)
        valid[:, 0] = False                         # the drone's own cell never blocks
        self.pad = r + 1
        self.stride = grid.width + 2 * self.pad
        self.target = dy * self.stride + dx
        self.path = py * self.stride + px
        self.valid = valid

    def padded(self, mask):
        """A grid-sized boolean layer, padded and flattened for use below."""
        return np.pad(mask, self.pad).ravel()

    def _in_sight(self, occupied_p, wanted_p, ix, iy):
        base = (iy + self.pad) * self.stride + ix + self.pad
        k = np.nonzero(wanted_p[base + self.target])[0]
        if len(k):
            blocked = (occupied_p[base + self.path[k]] & self.valid[k]).any(axis=1)
            k = k[~blocked]
        offset = self.target[k] + base
        return k, (offset // self.stride - self.pad) * self.grid.width + offset % self.stride - self.pad

    def view_at(self, occupied_p, wanted_p, ix, iy, yaws):
        """Like view(), but for any list of headings."""
        k, cells = self._in_sight(occupied_p, wanted_p, ix, iy)
        x, y = self.off_x[k], self.off_y[k]
        c, s = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
        bx, by = c * x + s * y, -s * x + c * y
        return cells, self.fp.contains(bx, by)

    def view(self, occupied_p, wanted_p, ix, iy):
        """(cells, seen_by_yaw): wanted cells in line of sight from cell (ix, iy), as flat grid
        indices, and a (yaw_bins, len(cells)) mask of which headings cover each of them."""
        k, cells = self._in_sight(occupied_p, wanted_p, ix, iy)
        return cells, self.masks[:, k]
