"""Clearance from obstacles, shortest paths, straight-line checks."""
import heapq

import numpy as np

from .grid import traverse


def near(mask, radius, resolution):
    """Cells whose centre is closer than `radius` to the centre of a True cell."""
    r = int(np.ceil(radius / resolution))
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx or dy) and np.hypot(dx, dy) * resolution < radius:
                out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] |= \
                    mask[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def is_near(mask, cell, radius, resolution):
    """near(mask, ...) for one flat cell index, without computing the whole grid."""
    h, w = mask.shape
    iy, ix = divmod(int(cell), w)
    r = int(np.ceil(radius / resolution))
    ys, xs = np.nonzero(mask[max(iy - r, 0):iy + r + 1, max(ix - r, 0):ix + r + 1])
    return bool((np.hypot(xs + max(ix - r, 0) - ix, ys + max(iy - r, 0) - iy) * resolution < radius).any())


def dijkstra(traversable, start, resolution, costly=None, factor=1.0):
    """8-connected shortest paths from cell start = (ix, iy) over traversable cells.

    Steps into `costly` cells count `factor` times when choosing the route, so routes keep out of
    them where there is room. The distance returned is still the real length of that route.

    Returns (distance in metres as a 2D array, inf if unreachable; parent as a flat array).
    A diagonal step needs both neighbouring cells free. Ties are broken by cell index.
    """
    h, w = traversable.shape
    stride = w + 2
    free = np.pad(traversable, 1).ravel().tolist()
    size = len(free)
    weight = [1.0] * size if costly is None else np.pad(np.where(costly, factor, 1.0), 1).ravel().tolist()
    length = [float('inf')] * size
    dist = [float('inf')] * size          # weighted: decides the route
    parent = [-1] * size
    s = (start[1] + 1) * stride + start[0] + 1
    dist[s] = length[s] = 0.0
    free[s] = True
    steps = [(-stride, 1.0, None, None), (-1, 1.0, None, None), (1, 1.0, None, None), (stride, 1.0, None, None)]
    diag = 2 ** 0.5
    steps += [(-stride - 1, diag, -stride, -1), (-stride + 1, diag, -stride, 1),
              (stride - 1, diag, stride, -1), (stride + 1, diag, stride, 1)]
    heap = [(0.0, s)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        for off, cost, a, b in steps:
            v = u + off
            if not free[v] or (a is not None and not (free[u + a] and free[u + b])):
                continue
            nd = d + cost * weight[v]
            if nd < dist[v]:
                dist[v] = nd
                length[v] = length[u] + cost
                parent[v] = u
                heapq.heappush(heap, (nd, v))
    field = np.array(length).reshape(h + 2, w + 2)[1:-1, 1:-1] * resolution
    p = np.array(parent).reshape(h + 2, w + 2)[1:-1, 1:-1].ravel()
    flat = np.where(p >= 0, (p // stride - 1) * w + p % stride - 1, -1)
    return field, flat


def backtrace(parent, cell):
    """Flat cell indices from the start to `cell`."""
    path = [int(cell)]
    while parent[path[-1]] >= 0:
        path.append(int(parent[path[-1]]))
    return path[::-1]


def line_clear(grid, ok, x0, y0, x1, y1):
    """True if every cell the straight line crosses, after the first, is ok."""
    ix, iy, valid = traverse(grid, x0, y0, x1, y1)
    ix, iy = ix[0][valid[0]][1:], iy[0][valid[0]][1:]
    if not grid.inside(ix, iy).all():
        return False
    return bool(ok[iy, ix].all())
