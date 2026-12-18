"""The single-drone explorer. Each state holds its own transition rules.

Call update() about 10 times a second. It returns the waypoint to send (or None) and the yaw
wanted now. It has no clock, randomness or ROS of its own.
"""
from dataclasses import dataclass

import numpy as np

from .path_search import is_near, line_clear, near
from .target_selector import TargetSelector, better_enough
from .yaw_planner import plan_headings


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@dataclass
class Observation:
    t: float
    x: float
    y: float
    yaw: float
    speed: float
    occupied: np.ndarray
    seen: np.ndarray
    explored: np.ndarray


@dataclass
class Command:
    goal: tuple = None      # (x, y) to send now, or None
    yaw: float = None       # wanted heading, or None to leave it


class State:
    name = ''

    def step(self, ex, obs, cmd):
        """Act, then return the next state (self to stay)."""
        return self


class Select(State):
    name = 'SELECT'

    def step(self, ex, obs, cmd):
        if not obs.explored.any():
            return Select()             # the camera has covered nothing yet: too early to finish
        choice = ex.selector.choose(obs.occupied, obs.seen, obs.explored, (obs.x, obs.y), ex.blacklist)
        if choice.best is None:
            return Done()
        ex.set_target(choice.best, choice, obs)
        return Navigate()


class Navigate(State):
    name = 'NAVIGATE'

    def step(self, ex, obs, cmd):
        c, target = ex.c, ex.target
        if obs.t >= ex.next_check:
            ex.next_check = obs.t + c['check_period']
            if (obs.explored | obs.occupied).flat[target.cells].all():
                ex.counts['covered'] += 1
                return Select().step(ex, obs, cmd)
            if is_near(obs.occupied, target.cell, c['goal_clearance'], ex.grid.resolution):
                ex.counts['became_invalid'] += 1
                return Select().step(ex, obs, cmd)

        if (np.hypot(target.x - obs.x, target.y - obs.y) <= c['reached_distance']
                and abs(wrap(target.yaw - obs.yaw)) <= np.radians(c['reached_yaw'])):
            return Reached().step(ex, obs, cmd)
        if obs.t - max(ex.last_progress, ex.target_since) > c['stagnation']:
            return Blacklist().step(ex, obs, cmd)

        if obs.t >= ex.next_reselect:
            ex.next_reselect = obs.t + c['reselect_period']
            choice = ex.selector.choose(obs.occupied, obs.seen, obs.explored, (obs.x, obs.y),
                                        ex.blacklist, current=target.cell)
            if choice.current is None:
                return Select().step(ex, obs, cmd)
            if (choice.best is not None and choice.best.cell != target.cell
                    and obs.t - ex.target_since >= c['dwell']
                    and better_enough(choice.best.score, choice.current.score, c['hysteresis'])):
                ex.counts['switches'] += 1
                ex.set_target(choice.best, choice, obs)
            else:
                ex.refresh_target(choice.current, choice)

        return self if ex.drive(obs, cmd) else Blacklist().step(ex, obs, cmd)


class Reached(State):
    name = 'REACHED'

    def step(self, ex, obs, cmd):
        ex.counts['reached'] += 1
        if ex.last_progress <= ex.target_since:          # arrived and nothing new came of it
            ex.failures[ex.target.cell] = ex.failures.get(ex.target.cell, 0) + 1
            if ex.failures[ex.target.cell] >= ex.c['max_failures']:
                return Blacklist().step(ex, obs, cmd)
        return Select().step(ex, obs, cmd)


class Blacklist(State):
    name = 'BLACKLIST'

    def step(self, ex, obs, cmd):
        ex.counts['blacklisted'] += 1
        spot = np.zeros(ex.grid.shape, bool)
        spot.flat[ex.target.cell] = True
        ex.blacklist |= near(spot, ex.c['blacklist_radius'], ex.grid.resolution)
        return Select().step(ex, obs, cmd)


class Done(State):
    name = 'DONE'


class Explorer:

    def __init__(self, grid, camera, c):
        self.grid = grid
        self.c = c
        self.selector = TargetSelector(grid, camera, c)
        self.state = Select()
        self.blacklist = np.zeros(grid.shape, bool)
        self.failures = {}
        self.counts = dict.fromkeys(('switches', 'covered', 'reached', 'blacklisted', 'became_invalid',
                                     'resends', 'turn_stops', 'waypoints'), 0)
        self.target = None
        self.last_progress = -1.0
        self._explored_count = 0
        self.yaw_plan = []
        self.next_yaw_plan = 0.0

    def update(self, obs):
        count = int(obs.explored.sum())
        if count > self._explored_count:
            self._explored_count, self.last_progress = count, obs.t
        cmd = Command()
        self.state = self.state.step(self, obs, cmd)
        return cmd

    # --- used by the states ---

    def set_target(self, target, choice, obs):
        self.target_since = obs.t
        self.next_check = obs.t + self.c['check_period']
        self.next_reselect = obs.t + self.c['reselect_period']
        self.waypoint = None            # send the first waypoint of the new path at once
        self.waiting_for_turn = False
        self.next_yaw_plan = obs.t
        self.refresh_target(target, choice)

    def refresh_target(self, target, choice):
        """New path and clearances for the target being driven to."""
        self.target = target
        self.traversable, self.goal_ok = choice.traversable, choice.goal_ok
        g = self.grid
        cells = np.array(choice.path(target.cell))
        x, y = g.center(cells % g.width, cells // g.width)
        self.path = np.column_stack((x, y))
        self.path_cells = cells

    def next_waypoint(self, obs):
        """(point, its distance along the path, distance along the path of the current waypoint)."""
        c, path = self.c, self.path
        here = int(np.argmin(np.hypot(*(path - (obs.x, obs.y)).T)))
        along = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))))
        limit = along[here] + c['waypoint_distance']
        last = len(path) - 1

        def clear(i):
            return line_clear(self.grid, self.traversable, obs.x, obs.y, *path[i])

        def good(i):
            return (i == last or self.goal_ok.flat[self.path_cells[i]]) and clear(i)

        inside = [i for i in range(here + 1, last + 1) if along[i] <= limit]
        pick = next((i for i in reversed(inside) if good(i)), None)
        if pick is None:        # narrow stretch: the first good point beyond it
            pick = next((i for i in range(here + 1, last + 1) if along[i] > limit and good(i)), None)
        if pick is None:        # nothing with full clearance is in sight: go as far as we can see
            pick = next((i for i in reversed(inside) if clear(i)), min(here + 1, last))
        current = -np.inf
        if self.waypoint is not None:
            current = along[int(np.argmin(np.hypot(*(path - self.waypoint).T)))]
        return (float(path[pick][0]), float(path[pick][1])), along[pick], current

    def drive(self, obs, cmd):
        """Waypoint and yaw while navigating. False if the drone is stuck."""
        c = self.c
        target = self.target
        pos = np.array((obs.x, obs.y))
        remaining = np.inf if self.waypoint is None else float(np.hypot(*(self.waypoint - pos)))
        limit = np.radians(c['max_yaw_from_travel'])
        turn_to = None

        if remaining <= c['waypoint_switch']:
            point, ahead, current = self.next_waypoint(obs)
            moved_on = np.hypot(*(np.array(point) - self.waypoint)) >= 0.1
            send = moved_on and (ahead >= current + c['waypoint_advance'] or remaining < 0.1
                                 or point == (target.x, target.y))
        else:
            send = self.waypoint is None
            if send:
                point = self.next_waypoint(obs)[0]

        if send:
            dx, dy = point[0] - obs.x, point[1] - obs.y
            bearing = np.arctan2(dy, dx)
            if np.hypot(dx, dy) > 0.2 and abs(wrap(bearing - obs.yaw)) > limit:
                if not self.waiting_for_turn:
                    self.counts['turn_stops'] += 1
                self.waiting_for_turn = True
                turn_to = bearing
            else:
                self.waiting_for_turn = False
                self.waypoint = np.array(point)
                cmd.goal = point
                self.next_yaw_plan = obs.t
                self.counts['waypoints'] += 1
                self.sent_at, self.sent_from, self.resends = obs.t, pos, 0

        if (cmd.goal is None and self.waypoint is not None and not self.waiting_for_turn
                and obs.t - self.sent_at > c['resend_after']):
            if np.hypot(*(pos - self.sent_from)) < 0.05 and np.hypot(*(self.waypoint - pos)) > c['reached_distance']:
                self.resends += 1
                self.counts['resends'] += 1
                if self.resends >= c['max_failures']:
                    return False
                cmd.goal = tuple(self.waypoint)
            self.sent_at, self.sent_from = obs.t, pos

        goal = self.waypoint
        at_target = np.hypot(target.x - obs.x, target.y - obs.y) <= c['reached_distance']
        if at_target:
            cmd.yaw = target.yaw
        elif turn_to is not None and obs.speed < 0.05:
            cmd.yaw = turn_to               # stopped: a full turn is allowed
        elif goal is not None and np.hypot(*(goal - pos)) > 0.05:
            cmd.yaw = self.heading_while_moving(obs) if c['lookahead'] else None
            if cmd.yaw is None:             # face forward
                cmd.yaw = float(np.arctan2(goal[1] - obs.y, goal[0] - obs.x))
        return True

    def route_ahead(self, obs):
        """The way the drone is expected to fly: straight to the waypoint, then along the path."""
        route = [(obs.x, obs.y), tuple(self.waypoint)]
        if not self.waiting_for_turn:           # otherwise the next leg goes back the other way
            i = int(np.argmin(np.hypot(*(self.path - self.waypoint).T)))
            route += [tuple(p) for p in self.path[i + 1:]]
        return route

    def heading_while_moving(self, obs):
        """The look-ahead's heading for where the drone is now, or None."""
        if obs.t >= self.next_yaw_plan or not self.yaw_plan:
            self.next_yaw_plan = obs.t + self.c['lookahead_period']
            route = self.route_ahead(obs)
            length = float(np.hypot(*np.diff(np.array(route), axis=0).T).sum())
            horizon = self.c['lookahead_step'] * self.c['lookahead_steps']
            at_end = length <= horizon and not self.waiting_for_turn
            t = self.selector.templates
            wanted = obs.seen & ~obs.explored & ~obs.occupied
            self.yaw_plan = plan_headings(t, t.padded(obs.occupied), t.padded(wanted), route, obs.yaw,
                                          self.c, self.target.yaw if at_end else None)
            self.plan_start = (obs.x, obs.y)
        flown = np.hypot(obs.x - self.plan_start[0], obs.y - self.plan_start[1])
        return next((h for s, h in self.yaw_plan if s > flown + 1e-6),
                    self.yaw_plan[-1][1] if self.yaw_plan else None)
