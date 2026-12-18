"""A made-up 2D world and a rough model of the MID-360L as the map sees it."""
import numpy as np

LIDAR_HALF_ANGLE = np.radians(112.0)    # level obstacles are only visible this far either side of the nose
POINTS_PER_MESSAGE = 65                 # measured points in the height band per 10 ms message
RANGE_NOISE = 0.02                      # m


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def ray_segments(ox, oy, dx, dy, segments):
    """Distance from (ox, oy) along unit rays (dx, dy) to the nearest wall segment, inf if none."""
    s = np.asarray(segments, float)
    ex, ey = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
    wx, wy = s[:, 0] - ox, s[:, 1] - oy
    den = dx[:, None] * ey - dy[:, None] * ex
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (wx * ey - wy * ex) / den
        u = (wx * dy[:, None] - wy * dx[:, None]) / den
    ok = (den != 0) & (t > 0) & (u >= 0) & (u <= 1)
    return np.where(ok, t, np.inf).min(axis=1)


def ray_circles(ox, oy, dx, dy, circles):
    """Same for circles (x, y, radius)."""
    best = np.full(len(dx), np.inf)
    for cx, cy, r in circles:
        wx, wy = cx - ox, cy - oy
        b = dx * wx + dy * wy
        disc = b * b - (wx * wx + wy * wy - r * r)
        t = b - np.sqrt(np.maximum(disc, 0))
        best = np.where((disc >= 0) & (t > 0), np.minimum(best, t), best)
    return best


def lidar_message(x, y, yaw, walls, circles, rng, band, n=POINTS_PER_MESSAGE):
    """One cloud (10 ms of data by default): (N, 3) points in the map frame, z within band."""
    a = yaw + rng.uniform(-LIDAR_HALF_ANGLE, LIDAR_HALF_ANGLE, n)
    dx, dy = np.cos(a), np.sin(a)
    r = np.minimum(ray_segments(x, y, dx, dy, walls), ray_circles(x, y, dx, dy, circles))
    hit = np.isfinite(r)
    r = r[hit] + rng.normal(0, RANGE_NOISE, hit.sum())
    z = rng.uniform(*band, hit.sum())
    return np.column_stack((x + r * dx[hit], y + r * dy[hit], z))
