import numpy as np

from core.camera_footprint import Footprint, marking_allowed, visible_cells
from core.config import load_config
from core.grid import Grid

GRID = Grid(180, 180, 0.1, -9.0, -9.0)
FP = Footprint(0.2, 2.2, 1.0, 1.0)


def view(occupied, x=0.0, y=0.0, yaw=0.0):
    mask = np.zeros(GRID.shape, bool)
    mask.ravel()[visible_cells(GRID, occupied, x, y, yaw, FP)] = True
    return mask


def at(array, x, y):
    ix, iy = GRID.cell(x, y)
    return array[iy, ix]


def free():
    return np.zeros(GRID.shape, bool)


def test_open_floor():
    m = view(free())
    assert m.sum() == 400                      # 2 m x 2 m of 0.1 m cells
    assert at(m, 1.05, 0.05) and at(m, 2.15, 0.95) and at(m, 0.25, -0.95)
    assert not at(m, 0.15, 0.05)               # closer than the near edge
    assert not at(m, 2.25, 0.05)
    assert not at(m, -1.05, 0.05)


def test_rotated():
    m = view(free(), yaw=np.pi / 2)
    assert m.sum() == 400
    assert at(m, 0.05, 1.05) and not at(m, 1.05, 0.05)


def test_wall_blocks_what_is_behind_it():
    occ = free()
    ix, _ = GRID.cell(1.05, 0.0)
    occ[:, ix] = True
    m = view(occ)
    assert at(m, 0.95, 0.05)
    assert not at(m, 1.05, 0.05)               # the wall itself
    assert not at(m, 1.55, 0.05) and not at(m, 1.95, 0.85)


def test_diagonal_wall_does_not_leak():
    occ = free()
    for k in range(-30, 31):                   # cells touching only at their corners
        ix, iy = 101 + k, 90 - k
        if 0 <= ix < GRID.width and 0 <= iy < GRID.height:
            occ[iy, ix] = True
    m = view(occ, 0.05, 0.05)
    iy, ix = np.nonzero(m)
    assert (ix + iy < 191).all()               # nothing on the far side of the line


def test_drone_own_cell_never_blocks():
    occ = free()
    ix, iy = GRID.cell(0.0, 0.0)
    occ[iy, ix] = True
    assert view(occ).sum() == 400


def test_off_grid():
    assert view(free(), x=8.0).sum() < 400
    assert view(free(), x=20.0).sum() == 0


def test_marking_gate():
    c = load_config()['camera']
    h = c['flight_height']
    assert marking_allowed(h, 10.0, 9.8, c)
    assert not marking_allowed(h - 0.4, 10.0, 9.8, c)  # not at flight height
    assert not marking_allowed(h, 10.0, 9.0, c)        # camera silent
    assert not marking_allowed(h, 10.0, None, c)


def test_wedge_widens_with_distance_and_is_uneven():
    wedge = Footprint(1.0, 2.0, 1.0, 0.5, 2.0, 1.5)
    m = np.zeros(GRID.shape, bool)
    m.ravel()[visible_cells(GRID, free(), 0.0, 0.0, 0.0, wedge)] = True
    assert at(m, 1.05, 0.95) and not at(m, 1.05, 1.25)      # left, near end
    assert at(m, 1.95, 1.85) and not at(m, 1.45, 1.85)      # the same offset only fits far out
    assert at(m, 1.95, -1.35) and not at(m, 1.05, -0.75)    # the right side is narrower
    assert not at(m, 0.95, 0.05) and not at(m, 2.05, 0.05)
    assert abs(wedge.reach - np.hypot(2.0, 2.0)) < 1e-12


def test_view_shrinks_when_not_at_the_measured_height():
    wedge = Footprint(0.9, 1.7, 0.9, 0.7, 1.7, 1.3)
    assert wedge.at_height(1.0) == wedge
    high = wedge.at_height(1.4)                       # higher up: the floor starts further out
    assert abs(high.near - 1.26) < 1e-12 and high.far == 1.7
    assert abs(high.near_left - (0.9 + 0.8 * 0.36 / 0.8)) < 1e-12      # same side edges
    low = wedge.at_height(0.64)                       # lower: markers are read less far
    assert low.near == 0.9 and abs(low.far - 1.36) < 1e-12 and low.far_left < wedge.far_left
    assert wedge.at_height(4.0) is None


def test_shrink_takes_off_that_share_of_the_area():
    def area(f):
        return (f.far - f.near) * (f.near_left + f.near_right + f.far_left + f.far_right) / 2
    wedge = Footprint(1.1, 1.7, 1.12, 0.83, 1.70, 1.31)
    small = wedge.shrunk(20.0)
    assert abs(area(small) - 0.8 * area(wedge)) < 1e-9
    assert small.near > wedge.near and small.far < wedge.far and small.near_left < wedge.near_left
    assert abs((small.near + small.far) - (wedge.near + wedge.far)) < 1e-12     # same middle
    assert wedge.shrunk(0.0) == wedge
