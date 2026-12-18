import numpy as np

from core.camera_footprint import Footprint, ViewTemplates, visible_cells
from core.config import load_config
from core.explorer import Explorer, Observation
from core.frontier import candidate_cells, frontier_cells
from core.grid import Grid
from core.path_search import backtrace, dijkstra, is_near, line_clear, near
from core.target_selector import TargetSelector, better_enough, count_around, score

CFG = load_config()
GRID = Grid.from_config(CFG['grid'])
FP = Footprint.from_config(CFG['camera'])
EX = CFG['exploration']


def empty():
    return np.zeros(GRID.shape, bool)


def cell(x, y):
    ix, iy = GRID.cell(x, y)
    return int(iy) * GRID.width + int(ix)


def room():
    """A 6 x 6 m room, fully checked by the LiDAR, with a camera-covered patch in the middle."""
    occ, seen, explored = empty(), empty(), empty()
    lo, hi = 60, 120
    occ[lo, lo:hi + 1] = occ[hi, lo:hi + 1] = occ[lo:hi + 1, lo] = occ[lo:hi + 1, hi] = True
    seen[lo:hi + 1, lo:hi + 1] = True
    explored[85:95, 85:95] = True
    return occ, seen, explored


def test_near_is_a_disk():
    m = empty()
    m[90, 90] = True
    d = near(m, 0.35, 0.1)
    assert d[90, 93] and not d[90, 94] and d[92, 92] and not d[93, 93]


def test_near_does_not_wrap_around():
    m = empty()
    m[0, 0] = True
    assert not near(m, 0.35, 0.1)[-1].any() and not near(m, 0.35, 0.1)[:, -1].any()


def test_dijkstra_goes_round_a_wall():
    free = ~empty()
    free[0:150, 100] = False
    dist, parent = dijkstra(free, (90, 20), 0.1)
    path = backtrace(parent, 20 * GRID.width + 110)
    assert path[0] == 20 * GRID.width + 90 and path[-1] == 20 * GRID.width + 110
    assert all(free.flat[p] for p in path)
    assert dist[20, 110] > 25                               # down to the gap and back
    free[:, 100] = False
    assert not np.isfinite(dijkstra(free, (90, 20), 0.1)[0][20, 110])


def test_dijkstra_does_not_cut_corners():
    free = ~empty()
    free[90, 91] = free[91, 90] = False
    dist, _ = dijkstra(free, (90, 90), 0.1)
    assert dist[91, 91] > 0.2


def test_line_clear():
    ok = ~empty()
    ok[90, 100] = False
    assert not line_clear(GRID, ok, 0.05, 0.05, 2.05, 0.05)
    assert line_clear(GRID, ok, 0.05, 0.35, 2.05, 0.35)


def test_frontier_touches_explored_only():
    occ, seen, explored = room()
    f = frontier_cells(occ, seen, explored)
    assert f[84, 90] and f[95, 90] and not f[80, 90] and not (f & explored).any()


def test_candidates_capped_and_fallback():
    allowed = ~empty()
    assert len(candidate_cells(allowed, allowed, 4, 200)) <= 200
    pocket = empty()
    pocket[1, 1] = True
    assert candidate_cells(pocket, ~empty(), 4, 200).tolist() == [GRID.width + 1]


def test_templates_agree_with_visible_cells():
    rng = np.random.default_rng(3)
    templates = ViewTemplates(GRID, FP, 16)
    occupied = rng.random(GRID.shape) < 0.02
    wanted = templates.padded(~occupied)
    occupied_p = templates.padded(occupied)
    same = total = 0
    for _ in range(40):
        ix, iy = rng.integers(30, 150, 2)
        cells, by_yaw = templates.view(occupied_p, wanted, ix, iy)
        k = rng.integers(16)
        a = set(cells[by_yaw[k]].tolist())
        x, y = GRID.center(ix, iy)
        b = set(visible_cells(GRID, occupied, x, y, templates.yaws[k], FP).tolist())
        same += len(a & b)
        total += len(a | b)
    assert same / total > 0.995         # they may differ where a ray passes exactly through a corner


def test_score_rules_and_hysteresis():
    assert score('discount', 100, 0.0, EX, 0.1) == 100
    assert score('discount', 100, 5.0, EX, 0.1) < 37
    assert score('ratio', 100, 2.0, EX, 0.1) == 50
    assert score('nearest', 100, 2.0, EX, 0.1) == -2.0
    assert better_enough(126, 100, 0.25) and not better_enough(124, 100, 0.25)
    assert better_enough(-2.9, -4.0, 0.25) and not better_enough(-3.1, -4.0, 0.25)


def test_choice_is_safe_repeatable_and_useful():
    occ, seen, explored = room()
    s = TargetSelector(GRID, CFG['camera'], EX)
    a = s.choose(occ, seen, explored, (0.0, 0.0), empty())
    b = s.choose(occ, seen, explored, (0.0, 0.0), empty())
    assert (a.best.cell, a.best.yaw, a.best.score) == (b.best.cell, b.best.yaw, b.best.score)
    assert a.best.gain > 100
    assert not near(occ, EX['goal_clearance'], 0.1).flat[a.best.cell]
    assert not explored.flat[a.best.cells].any() and not occ.flat[a.best.cells].any()


def test_nothing_left():
    occ, seen, explored = room()
    s = TargetSelector(GRID, CFG['camera'], EX)
    assert s.choose(occ, seen, seen & ~occ, (0.0, 0.0), empty()).best is None


def test_blacklisted_spot_is_not_chosen():
    occ, seen, explored = room()
    s = TargetSelector(GRID, CFG['camera'], EX)
    first = s.choose(occ, seen, explored, (0.0, 0.0), empty()).best
    spot = empty()
    spot.flat[first.cell] = True
    assert s.choose(occ, seen, explored, (0.0, 0.0), near(spot, 0.5, 0.1)).best.cell != first.cell


def test_explorer_sends_a_clear_waypoint_and_finishes():
    occ, seen, explored = room()
    ex = Explorer(GRID, CFG['camera'], EX)
    obs = Observation(0.0, 0.0, 0.0, 0.0, 0.0, occ, seen, explored)
    cmd = ex.update(obs)
    assert ex.state.name == 'NAVIGATE'
    for k in range(1, 40):
        if cmd.goal is not None:
            break
        cmd = ex.update(Observation(0.1 * k, 0.0, 0.0, cmd.yaw if cmd.yaw is not None else 0.0, 0.0,
                                    occ, seen, explored))
    assert cmd.goal is not None
    assert np.hypot(*cmd.goal) <= EX['waypoint_distance'] + 0.2
    assert line_clear(GRID, ex.traversable, 0.0, 0.0, *cmd.goal)
    done = ex.update(Observation(10.0, 0.0, 0.0, 0.0, 0.0, occ, seen, seen & ~occ))
    assert ex.state.name == 'DONE' and done.goal is None


def test_is_near_matches_near():
    rng = np.random.default_rng(4)
    mask = rng.random(GRID.shape) < 0.002
    full = near(mask, 0.75, 0.1)
    for flat in rng.integers(0, mask.size, 3000).tolist() + [0, mask.size - 1]:
        assert is_near(mask, flat, 0.75, 0.1) == full.flat[flat]


def test_min_gain():
    occ, seen, explored = room()
    explored = seen & ~occ
    explored[70:73, 70:73] = False                          # nine cells left
    one = TargetSelector(GRID, CFG['camera'], dict(EX, min_gain=1))
    assert one.choose(occ, seen, explored, (0.0, 0.0), empty()).best
    s = TargetSelector(GRID, CFG['camera'], dict(EX, min_gain=10))
    assert s.choose(occ, seen, explored, (0.0, 0.0), empty()).best is None


def test_route_keeps_clear_where_there_is_room():
    free = ~empty()
    costly = empty()
    costly[88:93, 80:101] = True                    # a block beside the straight line
    dist, parent = dijkstra(free, (70, 90), 0.1, costly, 3.0)
    path = backtrace(parent, 90 * GRID.width + 110)
    assert not any(costly.flat[p] for p in path)
    assert 4.0 < dist[90, 110] < 4.5                # real length, not the weighted one


def test_does_not_finish_before_the_camera_has_covered_anything():
    occ, seen, explored = room()
    ex = Explorer(GRID, CFG['camera'], EX)
    ex.update(Observation(0.0, 0.0, 0.0, 0.0, 0.0, occ, seen, empty()))
    assert ex.state.name == 'SELECT'
    ex.update(Observation(0.1, 0.0, 0.0, 0.0, 0.0, occ, seen, explored))
    assert ex.state.name == 'NAVIGATE'


def test_count_around():
    mask = np.random.default_rng(6).random((20, 30)) < 0.3
    n = count_around(mask, 3)
    for iy, ix in ((0, 0), (5, 7), (19, 29), (10, 0)):
        assert n[iy, ix] == mask[max(iy - 3, 0):iy + 4, max(ix - 3, 0):ix + 4].sum()


def test_does_not_give_up_because_the_sample_missed():
    occ, seen, explored = room()
    explored = seen & ~occ
    explored[70:77, 70:77] = False                  # 49 cells in one corner
    few = dict(EX, min_gain=30, max_candidates=1)   # the sample alone cannot find the spot
    best = TargetSelector(GRID, CFG['camera'], few).choose(occ, seen, explored, (0.0, 0.0), empty()).best
    assert best is not None and best.gain >= 30
