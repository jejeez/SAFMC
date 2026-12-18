#!/usr/bin/env python3
"""Save what the Python code does, for the C++ code to be checked against.

  python3 scripts/sim/golden.py               writes test/golden/ (the cases run by colcon test)
  python3 scripts/sim/golden.py OUT SEED...   writes one full-length flight per seed into OUT

Each file is a sequence of records, "name type count\\n" followed by the raw values.
"""
import sys
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
from core.camera_footprint import Footprint, ViewTemplates, visible_cells     # noqa: E402
from core.config import load_config                                           # noqa: E402
from core.coverage_map import CoverageMap                                     # noqa: E402
from core.explorer import Explorer                                            # noqa: E402
from core.frontier import candidate_cells, frontier_cells                     # noqa: E402
from core.grid import Grid, traverse                                          # noqa: E402
from core.path_search import dijkstra, is_near, near                          # noqa: E402
from core.target_selector import TargetSelector                               # noqa: E402
from core.yaw_planner import plan_headings, route_nodes                       # noqa: E402
from sim import arena as arenas                                               # noqa: E402
from sim import run as sim                                                    # noqa: E402

CFG = load_config()
GRID = Grid.from_config(CFG['grid'])
FP = Footprint.from_config(CFG['camera'])
STATES = ['SELECT', 'NAVIGATE', 'REACHED', 'BLACKLIST', 'DONE']
# The order the C++ side reads the exploration settings in.
PARAMS = ('lambda hysteresis dwell reselect_period check_period yaw_bins min_gain candidate_spacing '
          'candidate_reach max_candidates path_clearance goal_clearance near_obstacle_cost reached_distance '
          'reached_yaw stagnation max_failures blacklist_radius waypoint_distance waypoint_switch '
          'waypoint_advance resend_after max_yaw_from_travel lookahead lookahead_step lookahead_steps '
          'lookahead_period beam_width heading_step max_turn_per_step heading_smoothing turn_cost '
          'away_cost').split()


class Writer:

    def __init__(self, path):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.f = open(path, 'wb')

    def put(self, name, values, kind='f8'):
        a = np.ascontiguousarray(values, dtype=kind).ravel()
        self.f.write(f'{name} {kind} {a.size}\n'.encode())
        self.f.write(a.tobytes())

    def close(self):
        self.f.close()

    def mask(self, name, values):
        self.put(name, values, 'u1')

    def ints(self, name, values):
        self.put(name, values, 'i4')

    def settings(self, c):
        self.put('params', [float(c[k]) for k in PARAMS])

    def config(self):
        g, m, f = CFG['grid'], CFG['lidar_map'], CFG['camera']
        self.put('grid', [g[k] for k in ('size_x', 'size_y', 'resolution', 'origin_x', 'origin_y')])
        self.put('lidar', [m[k] for k in ('z_min', 'z_max', 'update_range', 'free_after_windows',
                                          'clear_margin', 'clear_height_tolerance')])
        self.put('footprint', [getattr(FP, k) for k in ('near', 'far', 'near_left', 'near_right',
                                                        'far_left', 'far_right')])
        self.settings(CFG['exploration'])


def crc(*layers):
    value = 0
    for a in layers:
        value = zlib.crc32(np.ascontiguousarray(a, dtype=np.uint8).tobytes(), value)
    return np.array([value], np.uint32).astype(np.int32)


# --- recorded flights -------------------------------------------------------------------------

def flight(path, seed, changes=None, time_limit=sim.TIME_LIMIT, goals_lost=None, arena=None, record=None):
    """Fly the simulator and save every input and every command. goals_lost=(t0, t1): the drone
    ignores goals in that time, which drives the resend and blacklist code."""
    out = Writer(path)
    out.config()
    cfg = load_config()
    cfg['exploration'].update(changes or {})
    out.settings(cfg['exploration'])
    saved = sim.CoverageMap, sim.visible_cells, sim.Explorer, sim.Drone.command
    counts = {}

    class Map(CoverageMap):
        def add_cloud(self, points, origin):
            p = np.asarray(points, np.float32).reshape(-1, 3)   # ROS clouds are float32
            out.ints('event', [1])
            out.put('origin', origin)
            out.put('cloud', p, 'f4')
            super().add_cloud(p, origin)

    def look(grid, occupied, x, y, yaw, fp):
        out.ints('event', [2])
        out.put('pose', [x, y, yaw])
        return visible_cells(grid, occupied, x, y, yaw, fp)

    class Recorded(Explorer):
        def update(self, obs):
            cmd = super().update(obs)
            out.ints('event', [3])
            out.put('obs', [obs.t, obs.x, obs.y, obs.yaw, obs.speed])
            out.ints('state', [STATES.index(self.state.name),
                               -1 if self.target is None else self.target.cell])
            out.put('goal', [] if cmd.goal is None else cmd.goal)
            out.put('yaw', [] if cmd.yaw is None else [cmd.yaw])
            out.ints('crc', crc(obs.occupied, obs.seen, obs.explored))
            counts.update(self.counts)
            return cmd

    def command(drone, t, goal, yaw):
        if goals_lost and goals_lost[0] <= t < goals_lost[1]:
            goal = None
        saved[3](drone, t, goal, yaw)

    sim.CoverageMap, sim.visible_cells, sim.Explorer, sim.Drone.command = Map, look, Recorded, command
    try:
        r = sim.run(seed, changes, time_limit, record=record, arena=arena)
    finally:
        sim.CoverageMap, sim.visible_cells, sim.Explorer, sim.Drone.command = saved
    out.ints('event', [0])
    out.close()
    print(f'{Path(path).name}: {r["time"]} s flown, done {r["done"]}, coverage {100 * r["coverage"]:.2f} %, '
          f'{ {k: v for k, v in counts.items() if v} }', flush=True)
    return r, counts


# --- single functions -------------------------------------------------------------------------

def put_target(out, t):
    out.ints('has', [t is not None])
    if t is not None:
        out.ints('cell', [t.cell, t.gain])
        out.put('pose', [t.x, t.y, t.yaw, t.distance, t.score])
        out.ints('cells', t.cells)


def units(path):
    out = Writer(path)
    out.config()
    rng = np.random.default_rng(7)

    # Ray traversal, including segments through exact grid corners.
    segments = rng.uniform(-10, 10, (400, 4))
    corners = np.round(rng.uniform(-9, 9, (200, 4)), 1)
    corners[100:] += 0.05
    segments = np.vstack((segments, corners, [[1, 1, 1, 1], [0, 0, 3, 0], [0, 0, 0, -3], [0, 0, 2, 2]]))
    out.put('segments', segments)
    for s in segments:
        ix, iy, valid = traverse(GRID, *s)
        out.ints('ray', np.column_stack((ix[0][valid[0]], iy[0][valid[0]])))

    # The map: walls seen from on the ground, at flight height and from above, some taken away.
    cmap = CoverageMap.from_config(GRID, CFG['lidar_map'])
    out.ints('clouds', [60])
    for k in range(60):
        origin = (*rng.uniform(-6, 6, 2), (0.05, 1.0, 1.0, 1.9)[k % 4])
        n = 300
        wall = np.column_stack((np.full(n, 2.0), rng.uniform(-3, 3, n), rng.uniform(0.3, 2.0, n)))
        if k >= 30:                 # the wall is gone: beams now end far behind it
            wall[:, 0] = 7.0
        other = np.column_stack((rng.uniform(-12, 12, (n, 2)), rng.uniform(0.0, 2.5, n)))
        cloud = np.vstack((wall, other)).astype(np.float32)
        cmap.add_cloud(cloud, origin)
        out.put('origin', origin)
        out.put('cloud', cloud, 'f4')
        if k % 3 != 0:              # sometimes several clouds share a window
            cmap.apply_window()
        out.ints('apply', [k % 3 != 0])
        pose = (*rng.uniform(-5, 5, 2), rng.uniform(-np.pi, np.pi))
        cmap.mark_explored(visible_cells(GRID, cmap.occupied, *pose, FP))
        out.put('look', pose)
        out.ints('crc', crc(cmap.occupied, cmap.seen, cmap.explored))

    # What the camera sees, on a cluttered map.
    clutter = rng.random(GRID.shape) < 0.03
    out.mask('clutter', clutter)
    out.ints('views', [200])
    for _ in range(200):
        pose = (*rng.uniform(-9.5, 9.5, 2), rng.uniform(-7, 7))
        out.put('pose', pose)
        out.ints('cells', visible_cells(GRID, clutter, *pose, FP))

    templates = ViewTemplates(GRID, FP, CFG['exploration']['yaw_bins'])
    wanted = rng.random(GRID.shape) < 0.5
    out.mask('wanted', wanted)
    occupied_p, wanted_p = templates.padded(clutter), templates.padded(wanted & ~clutter)
    out.ints('template_views', [60])
    for _ in range(60):
        ix, iy = rng.integers(0, 180, 2)
        yaws = rng.uniform(-7, 7, 5)
        cells, by_bin = templates.view(occupied_p, wanted_p, int(ix), int(iy))
        out.ints('at', [ix, iy])
        out.put('yaws', yaws)
        out.ints('cells', cells)
        out.mask('by_bin', by_bin)
        out.mask('by_yaw', templates.view_at(occupied_p, wanted_p, int(ix), int(iy), yaws)[1])

    # Clearance, shortest paths, frontiers, candidate spots.
    sparse = rng.random(GRID.shape) < 0.004
    out.mask('sparse', sparse)
    for radius in (0.2, 0.35, 0.5, 0.75, 2.0):
        out.put('radius', [radius])
        out.mask('near', near(sparse, radius, GRID.resolution))
        cells = rng.integers(0, sparse.size, 100)
        out.ints('cells', cells)
        out.mask('is_near', [is_near(sparse, c, radius, GRID.resolution) for c in cells])
    free = ~near(sparse, 0.25, GRID.resolution)
    costly = near(sparse, 0.75, GRID.resolution)
    out.mask('free', free)
    out.mask('costly', costly)
    out.ints('searches', [6])
    for _ in range(6):
        iy, ix = divmod(int(rng.choice(np.flatnonzero(free))), GRID.width)
        dist, parent = dijkstra(free, (ix, iy), GRID.resolution, costly, 3.0)
        out.ints('start', [ix, iy])
        out.put('distance', dist)
        out.ints('parent', parent)
    seen = ~(rng.random(GRID.shape) < 0.1)
    explored = near(rng.random(GRID.shape) < 0.002, 1.0, GRID.resolution) & seen
    out.mask('seen', seen)
    out.mask('explored', explored)
    out.mask('frontier', frontier_cells(sparse, seen, explored))
    for spacing, most, share in ((4, 200, 0.5), (4, 100000, 0.5), (7, 50, 0.9), (60, 200, 0.001)):
        allowed, zone = rng.random(GRID.shape) < share, rng.random(GRID.shape) < 0.8
        out.ints('lattice', [spacing, most])
        out.mask('allowed', allowed)
        out.mask('zone', zone)
        out.ints('candidates', candidate_cells(allowed, zone, spacing, most))

    # Target choice and look-ahead, on maps taken from simulated flights.
    snapshots = []
    for seed in (0, 3):
        arena = arenas.make(seed, GRID, FP)
        frames = []
        sim.run(seed, record=frames, arena=arena)
        snapshots += [frames[i] for i in (5, 30, 80, 150)] + frames[-3:]
    base = CFG['exploration']
    cases = []
    for f in snapshots:
        cases.append((f, {}, False))
    cases += [(snapshots[1], {'min_gain': 1}, True), (snapshots[2], {'max_candidates': 1}, False),
              (snapshots[5], {'min_gain': 1, 'max_candidates': 1}, False),
              (snapshots[3], {'candidate_spacing': 6.0, 'yaw_bins': 8}, True)]
    out.ints('choices', [len(cases)])
    for f, changes, use_blacklist in cases:
        c = {**base, **changes}
        selector = TargetSelector(GRID, CFG['camera'], c)
        drone = (f['pose'][0], f['pose'][1])
        blacklist = np.zeros(GRID.shape, bool)
        first = selector.choose(f['occupied'], f['seen'], f['explored'], drone, blacklist)
        current = None
        if first.best is not None:
            current = first.best.cell
            if use_blacklist:
                spot = np.zeros(GRID.shape, bool)
                spot.flat[first.best.cell] = True
                blacklist = near(spot, 2.0, GRID.resolution)
                current = int(np.flatnonzero(first.goal_ok & ~blacklist)[500])
        choice = selector.choose(f['occupied'], f['seen'], f['explored'], drone, blacklist, current)
        out.settings(c)
        out.mask('occupied', f['occupied'])
        out.mask('seen', f['seen'])
        out.mask('explored', f['explored'])
        out.put('drone', drone)
        out.mask('blacklist', blacklist)
        out.ints('current', [-1 if current is None else current])
        put_target(out, choice.best)
        put_target(out, choice.current)
        out.ints('crc', crc(choice.traversable, choice.goal_ok))

    templates = ViewTemplates(GRID, FP, base['yaw_bins'])
    out.ints('maps', [len(snapshots)])
    for f in snapshots:
        out.mask('occupied', f['occupied'])
        out.mask('wanted', f['seen'] & ~f['explored'] & ~f['occupied'])
    out.ints('plans', [150])
    for k in range(150):
        which = int(rng.integers(len(snapshots)))
        f = snapshots[which]
        start = rng.uniform(-6, 6, 2)
        route = [tuple(start)]
        for _ in range(int(rng.integers(1, 5))):
            step = rng.uniform(-2, 2, 2) if k % 10 else np.zeros(2)     # every tenth: no route at all
            route.append(tuple(np.array(route[-1]) + step))
        if k % 7 == 0:
            route.insert(1, route[0])
        yaw = float(rng.uniform(-np.pi, np.pi))
        target_yaw = float(rng.uniform(-np.pi, np.pi)) if k % 3 == 0 else None
        wanted = f['seen'] & ~f['explored'] & ~f['occupied']
        if k % 11 == 0:
            wanted = np.zeros_like(wanted)
        nodes = route_nodes(route, base['lookahead_step'], base['lookahead_steps'], base['heading_smoothing'])
        plan = plan_headings(templates, templates.padded(f['occupied']), templates.padded(wanted), route,
                             yaw, base, target_yaw)
        out.ints('map', [which, k % 11 == 0])
        out.put('route', route)
        out.put('yaw', [yaw])
        out.put('target_yaw', [] if target_yaw is None else [target_yaw])
        out.put('nodes', nodes)
        out.put('plan', plan)
    out.close()
    print(f'{Path(path).name}: written', flush=True)


if __name__ == '__main__':
    if len(sys.argv) > 2:
        for seed in sys.argv[2:]:
            flight(Path(sys.argv[1]) / f'flight_seed{seed}.bin', int(seed))
    else:
        golden = ROOT / 'test' / 'golden'
        units(golden / 'units.bin')
        flight(golden / 'flight_start.bin', 3, time_limit=60.0)
        flight(golden / 'flight_goals_lost.bin', 5, time_limit=45.0, goals_lost=(10.0, 30.0))
