import numpy as np

from core.camera_footprint import Footprint, ViewTemplates
from core.config import load_config
from core.grid import Grid
from core.yaw_planner import plan_headings, route_nodes, wrap

CFG = load_config()
GRID = Grid.from_config(CFG['grid'])
C = CFG['exploration']
T = ViewTemplates(GRID, Footprint.from_config(CFG['camera']), C['yaw_bins'])
EAST = [(0.05, 0.05), (6.05, 0.05)]


def plan(wanted, route=EAST, yaw=0.0, occupied=None, target=None):
    occupied = np.zeros(GRID.shape, bool) if occupied is None else occupied
    return [h for _, h in plan_headings(T, T.padded(occupied), T.padded(wanted), route, yaw, C, target)]


def area(x0, y0, x1, y1):
    cx, cy = GRID.center(*np.meshgrid(np.arange(GRID.width), np.arange(GRID.height)))
    return (cx > x0) & (cx < x1) & (cy > y0) & (cy < y1)


def test_nodes_are_every_half_metre_up_to_three():
    nodes = route_nodes(EAST, 0.5, 6, 1.0)
    assert [round(n[0], 2) for n in nodes] == [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]
    assert all(abs(n[3]) < 1e-9 for n in nodes)
    assert [round(n[0], 2) for n in route_nodes([(0, 0), (0.7, 0)], 0.5, 6, 1.0)] == [0.5, 0.7]
    assert route_nodes([(1, 1), (1, 1)], 0.5, 6, 1.0) == []


def test_nothing_new_faces_forward():
    assert np.allclose(plan(np.zeros(GRID.shape, bool)), 0.0)


def test_swings_toward_something_new_at_the_allowed_rate():
    headings = plan(area(1.0, 1.2, 3.0, 2.8))               # off to the left of the route
    assert max(headings) > np.radians(55)
    steps = np.abs(wrap(np.diff([0.0] + headings)))
    assert steps.max() <= np.radians(C['max_turn_per_step']) + 1e-6
    assert max(abs(h) for h in headings) <= np.radians(C['max_yaw_from_travel']) + 1e-6


def test_drifts_back_to_forward():
    headings = plan(np.zeros(GRID.shape, bool) | area(5.0, -1.0, 6.0, 1.0), yaw=np.radians(80))
    assert abs(headings[-1]) < abs(headings[0]) <= np.radians(80)


def test_wall_hides_what_is_behind_it():
    occupied = area(-1.0, 0.9, 7.0, 1.0)
    assert np.allclose(plan(area(1.0, 1.2, 3.0, 2.8), occupied=occupied), 0.0)


def test_ends_on_the_target_heading():
    route = [(0.05, 0.05), (2.05, 0.05)]
    headings = plan(np.zeros(GRID.shape, bool), route=route, target=np.radians(60))
    assert abs(wrap(headings[-1] - np.radians(60))) <= np.radians(C['heading_step']) / 2 + 1e-6


def test_same_inputs_same_answer():
    wanted = np.random.default_rng(5).random(GRID.shape) < 0.5
    assert plan(wanted) == plan(wanted)
