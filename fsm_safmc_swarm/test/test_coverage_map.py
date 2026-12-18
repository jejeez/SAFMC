import numpy as np

from core.coverage_map import CoverageMap, EXPLORED, OCCUPIED, UNEXPLORED
from core.grid import Grid

GRID = Grid(180, 180, 0.1, -9.0, -9.0)
LIDAR = (0.05, 0.05, 1.0)
WALL = (2.05, 0.05, 1.0)        # a point 2 m ahead
BEHIND = (4.05, 0.05, 1.0)      # a beam that passes through the wall cell


def make():
    return CoverageMap(GRID, 0.8, 1.6, 8.5, 3)


def at(array, x, y):
    ix, iy = GRID.cell(x, y)
    return array[iy, ix]


def window(m, *points, origin=LIDAR):
    m.add_cloud(np.array(points), origin)
    m.apply_window()


def test_stop_pass_never_reach():
    m = make()
    window(m, WALL)
    assert at(m.state(), 2.05, 0.05) == OCCUPIED
    assert at(m.seen, 1.05, 0.05) and not at(m.occupied, 1.05, 0.05)
    assert not at(m.seen, 3.05, 0.05)
    assert at(m.state(), 3.05, 0.05) == UNEXPLORED


def test_freed_only_after_three_windows():
    m = make()
    window(m, WALL)
    window(m, BEHIND)
    window(m, BEHIND)
    assert at(m.occupied, 2.05, 0.05)
    window(m, BEHIND)
    assert not at(m.occupied, 2.05, 0.05)


def test_hit_restarts_the_count():
    m = make()
    window(m, WALL)
    for _ in range(2):
        window(m, BEHIND)
    window(m, WALL)
    for _ in range(2):
        window(m, BEHIND)
    assert at(m.occupied, 2.05, 0.05)


def test_unobserved_windows_keep_the_count():
    m = make()
    window(m, WALL)
    window(m, BEHIND)
    window(m, (0.05, 3.05, 1.0))        # looks elsewhere
    window(m, BEHIND)
    window(m, BEHIND)
    assert not at(m.occupied, 2.05, 0.05)


def test_hit_beats_pass_in_the_same_window():
    m = make()
    for _ in range(5):
        m.add_cloud(np.array([WALL]), LIDAR)
        m.add_cloud(np.array([BEHIND]), LIDAR)
        m.apply_window()
    assert at(m.occupied, 2.05, 0.05)


def test_nothing_changes_until_window_applied():
    m = make()
    m.add_cloud(np.array([WALL]), LIDAR)
    assert not m.occupied.any() and not m.seen.any()


def test_beyond_update_range():
    m = make()
    origin = (-8.95, 0.05, 1.0)
    window(m, (8.95, 0.05, 1.0), origin=origin)
    assert not m.occupied.any()
    assert at(m.seen, -0.65, 0.05)          # within 8.5 m: passed through
    assert not at(m.seen, -0.25, 0.05)      # beyond 8.5 m: untouched


def test_height_band():
    m = make()
    window(m, (2.05, 0.05, 0.5), (0.05, 2.05, 1.9))
    assert not m.seen.any()


def test_lidar_below_band_marks_only_the_part_inside():
    m = make()
    window(m, (4.05, 0.05, 1.2), origin=(0.05, 0.05, 0.0))   # enters the band at 2/3 of the way
    assert not at(m.seen, 1.05, 0.05)
    assert at(m.seen, 3.05, 0.05)
    assert at(m.occupied, 4.05, 0.05)


def test_points_outside_the_grid():
    m = make()
    window(m, (12.0, 0.05, 1.0), origin=(8.05, 0.05, 1.0))
    assert not m.occupied.any()
    assert at(m.seen, 8.95, 0.05)


def test_explored_survives_being_occupied():
    m = make()
    ix, iy = GRID.cell(2.05, 0.05)
    cell = np.array([iy * GRID.width + ix])
    m.mark_explored(cell)
    window(m, WALL)
    assert at(m.state(), 2.05, 0.05) == OCCUPIED
    for _ in range(3):
        window(m, BEHIND)
    assert at(m.state(), 2.05, 0.05) == EXPLORED


def test_occupied_cell_is_not_marked_explored():
    m = make()
    window(m, WALL)
    ix, iy = GRID.cell(2.05, 0.05)
    m.mark_explored(np.array([iy * GRID.width + ix]))
    assert not at(m.explored, 2.05, 0.05)


def rule_e():
    return CoverageMap(GRID, 0.8, 1.6, 8.5, 3, clear_margin=0.3, clear_height_tolerance=0.1)


def test_beam_over_the_top_does_not_erase():
    m = rule_e()
    window(m, (2.05, 0.05, 0.9))
    for _ in range(5):
        window(m, (4.05, 0.05, 1.6))        # crosses the cell at about 1.3 m
    assert at(m.occupied, 2.05, 0.05)


def test_beam_at_the_hit_height_erases():
    m = rule_e()
    window(m, WALL)
    for _ in range(3):
        window(m, BEHIND)
    assert not at(m.occupied, 2.05, 0.05)


def test_pass_just_before_the_end_does_not_erase():
    m = rule_e()
    window(m, WALL)
    for _ in range(5):
        window(m, (2.25, 0.05, 1.0))        # ends 0.2 m behind the cell
    assert at(m.occupied, 2.05, 0.05)
    assert at(m.seen, 2.15, 0.05)           # still counts as checked by the LiDAR


def test_hit_heights_are_forgotten_when_freed():
    m = rule_e()
    window(m, WALL)
    for _ in range(3):
        window(m, BEHIND)
    ix, iy = GRID.cell(2.05, 0.05)
    assert m.hit_lo[iy, ix] > m.hit_hi[iy, ix]
