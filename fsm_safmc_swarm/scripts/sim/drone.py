"""A rough stand-in for EGO-Planner flying the drone.

What it copies: a goal takes effect after a delay; the drone ends every goal at rest; a goal too
near a real obstacle is moved 0.5 m away. What it does not copy: EGO's curves and its bending
around obstacles. It flies straight at the goal, so close passes are counted instead.
"""
import numpy as np

from core.path_search import near

SPEED, ACCELERATION = 1.0, 1.5
YAW_RATE = np.radians(45)
MAX_FROM_TRAVEL = np.radians(100)
DELAY = 0.2
SHIFT_RADIUS, SHIFT = 0.71, 0.5


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Drone:

    def __init__(self, grid, true_occupied, x, y, yaw):
        self.grid = grid
        self.x, self.y, self.yaw, self.speed = x, y, yaw, 0.0
        self.goal = None
        self.pending = None
        self.yaw_ref = None
        self.shifts = 0
        self.travelled = 0.0
        self._shift_zone = near(true_occupied, SHIFT_RADIUS, grid.resolution)
        oy, ox = np.nonzero(true_occupied)
        self._obstacles = np.column_stack(grid.center(ox, oy))

    def command(self, t, goal, yaw):
        if goal is not None:
            self.pending = (t + DELAY, goal)
        if yaw is not None:
            self.yaw_ref = yaw

    def _accept(self, goal):
        x, y = goal
        ix, iy = self.grid.cell(x, y)
        if self.grid.inside(ix, iy) and self._shift_zone[iy, ix]:
            d = self._obstacles - (x, y)
            dx, dy = -d[np.argmin((d ** 2).sum(axis=1))]
            n = np.hypot(dx, dy)
            if n > 0:
                x, y = x + SHIFT * dx / n, y + SHIFT * dy / n
                self.shifts += 1
        self.goal = (x, y)

    def step(self, t, dt):
        if self.pending is not None and t >= self.pending[0]:
            self._accept(self.pending[1])
            self.pending = None
        travel = None
        if self.goal is not None:
            dx, dy = self.goal[0] - self.x, self.goal[1] - self.y
            d = np.hypot(dx, dy)
            if d > 1e-3:
                travel = np.arctan2(dy, dx)
                self.speed = min(SPEED, self.speed + ACCELERATION * dt, np.sqrt(2 * ACCELERATION * d))
                step = min(self.speed * dt, d)
                self.x += step * dx / d
                self.y += step * dy / d
                self.travelled += step
            else:
                self.speed = 0.0
        moving = travel is not None and self.speed > 0.05
        want = self.yaw_ref if self.yaw_ref is not None else (travel if moving else self.yaw)
        if moving:          # traj_server keeps the nose within the limit of the real velocity
            want = travel + np.clip(wrap(want - travel), -MAX_FROM_TRAVEL, MAX_FROM_TRAVEL)
        self.yaw = wrap(self.yaw + np.clip(wrap(want - self.yaw), -YAW_RATE * dt, YAW_RATE * dt))
