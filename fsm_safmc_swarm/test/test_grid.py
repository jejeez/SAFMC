import numpy as np

from core.grid import Grid, traverse

GRID = Grid(180, 180, 0.1, -9.0, -9.0)


def cells(x0, y0, x1, y1):
    ix, iy, valid = traverse(GRID, x0, y0, x1, y1)
    return list(zip(ix[0][valid[0]].tolist(), iy[0][valid[0]].tolist()))


def test_config_size():
    assert Grid.from_config({'size_x': 18.0, 'size_y': 18.0, 'resolution': 0.1,
                             'origin_x': -9.0, 'origin_y': -9.0}) == GRID


def test_straight_line():
    assert cells(0.05, 0.05, 0.35, 0.05) == [(90, 90), (91, 90), (92, 90), (93, 90)]
    assert cells(0.05, 0.05, 0.05, -0.15) == [(90, 90), (90, 89), (90, 88)]
    assert cells(0.05, 0.05, 0.05, 0.05) == [(90, 90)]


def test_random_segments_are_connected_and_complete():
    rng = np.random.default_rng(1)
    for _ in range(300):
        x0, y0, x1, y1 = rng.uniform(-9, 9, 4)
        path = cells(x0, y0, x1, y1)
        assert path[0] == tuple(int(v) for v in GRID.cell(x0, y0))
        assert path[-1] == tuple(int(v) for v in GRID.cell(x1, y1))
        for (ax, ay), (bx, by) in zip(path, path[1:]):
            assert abs(ax - bx) + abs(ay - by) == 1
        # Every point sampled along the segment falls in a traversed cell.
        t = np.linspace(0, 1, 4000)
        sx, sy = GRID.cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        assert set(zip(sx.tolist(), sy.tolist())) <= set(path)


def test_batch_matches_single():
    rng = np.random.default_rng(2)
    seg = rng.uniform(-9, 9, (4, 50))
    ix, iy, valid = traverse(GRID, *seg)
    for i in range(50):
        assert list(zip(ix[i][valid[i]].tolist(), iy[i][valid[i]].tolist())) == cells(*seg[:, i])
