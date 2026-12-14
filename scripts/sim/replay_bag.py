#!/usr/bin/env python3
"""Build the map offline from a recording that has /Odometry and /livox/lidar.

    source /opt/ros/jazzy/setup.bash && source ~/swarm_ws/install/setup.bash
    python3 scripts/sim/replay_bag.py BAG_DIR OUTPUT_DIR

/cloud_registered is not recorded, so it is rebuilt from the raw points with FAST-LIO's point
filtering and mount settings (no motion correction within a 10 ms message). Camera coverage is
drawn as if the camera had been running whenever the drone was at flight height.
"""
import sys
import time
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint, marking_allowed, visible_cells  # noqa: E402
from core.config import load_config                                         # noqa: E402
from core.coverage_map import CoverageMap                                   # noqa: E402
from core.grid import Grid                                                  # noqa: E402
from sim.draw import Panel, grid_image                                      # noqa: E402

LIO_CONFIG = Path(__file__).resolve().parents[3] / 'FAST_LIO' / 'config' / 'mid360l_pi.yaml'
OLD = {'clear_margin': 0.0, 'clear_height_tolerance': np.inf}
VARIANTS = (('occupied is never removed', {'free_after_windows': 10**9}), ('old rule (P7 only)', OLD),
            ('current rule (E)', {}))


def messages(bag, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        yield reader.read_next()[1]


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main(bag, out_dir):
    from livox_ros_driver2.msg import CustomMsg

    cfg = load_config()
    with open(LIO_CONFIG) as f:
        lio = yaml.safe_load(f)['/**']['ros__parameters']
    ext_t = np.array(lio['mapping']['extrinsic_T'])
    fcu_t = np.array(lio['mapping']['extrinsic_T_fcu'])
    fcu_r = np.array(lio['mapping']['extrinsic_R_fcu']).reshape(3, 3)
    keep_every, blind = lio['point_filter_num'], lio['preprocess']['blind']

    odom = [deserialize_message(d, Odometry) for d in messages(bag, '/Odometry')]
    times = np.array([seconds(m.header.stamp) for m in odom])

    grid = Grid.from_config(cfg['grid'])
    maps = [CoverageMap.from_config(grid, dict(cfg['lidar_map'], **change)) for _, change in VARIANTS]
    was = [np.zeros(grid.shape, bool) for _ in maps]
    removed = [np.zeros(grid.shape, bool) for _ in maps]
    came_back = [np.zeros(grid.shape, bool) for _ in maps]
    cam = cfg['camera']
    fp = Footprint.from_config(cam)
    window = cfg['lidar_map']['window_s']
    next_window = next_camera = None
    path, spent, windows, skipped = [], 0.0, 0, 0

    for data in messages(bag, '/livox/lidar'):
        msg = deserialize_message(data, CustomMsg)
        t = seconds(msg.header.stamp)
        i = min(np.searchsorted(times, t + 0.01), len(times) - 1)
        if abs(times[i] - t - 0.01) > 0.05:
            skipped += 1
            continue
        pose = odom[i].pose.pose
        r = rotation(pose.orientation)
        pos = np.array((pose.position.x, pose.position.y, pose.position.z))

        pts = np.array([(p.x, p.y, p.z) for p in msg.points if (p.tag & 0x30) in (0x00, 0x10)], float)
        pts = pts.reshape(-1, 3)[keep_every - 1::keep_every]
        pts = pts[(pts ** 2).sum(axis=1) > blind ** 2]
        world = (((pts + ext_t) @ fcu_r.T + fcu_t) @ r.T) + pos
        lidar = r @ (fcu_r @ ext_t + fcu_t) + pos

        if next_window is None:
            next_window, next_camera = t + window, t
        start = time.perf_counter()
        maps[-1].add_cloud(world, lidar)
        spent += time.perf_counter() - start
        for m in maps[:-1]:
            m.add_cloud(world, lidar)

        if t >= next_window:
            next_window += window
            windows += 1
            for k, m in enumerate(maps):
                start = time.perf_counter()
                m.apply_window()
                if m is maps[-1]:
                    spent += time.perf_counter() - start
                removed[k] |= was[k] & ~m.occupied
                came_back[k] |= removed[k] & m.occupied
                was[k] = m.occupied.copy()

        if t >= next_camera:
            next_camera += 1.0 / cam['rate_hz']
            yaw = np.arctan2(r[1, 0], r[0, 0])
            path.append((pos[0], pos[1]))
            if marking_allowed(pos[2], t, t, cam):
                for m in maps:
                    m.mark_explored(visible_cells(grid, m.occupied, pos[0], pos[1], yaw, fp))

    iy, ix = np.nonzero(maps[-1].seen)
    x0, y0 = grid.center(ix.min(), iy.min())
    x1, y1 = grid.center(ix.max(), iy.max())
    view = (float(x0) - 0.3, float(y0) - 0.3, float(x1) + 0.3, float(y1) + 0.3)
    scale = max(3, int(560 / max((view[2] - view[0]) / grid.resolution, (view[3] - view[1]) / grid.resolution)))
    panels = []
    for (name, _), m in zip(VARIANTS, maps):
        panel = Panel(m, view, scale, name)
        panel.line(path)
        panels.append(panel)
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    out = Path(out_dir) / f'step1_replay_{Path(bag).name}.png'
    grid_image(panels, 3, f'Step 1 on recorded data: {Path(bag).name}').save(out)

    print(out)
    print(f'messages without odometry skipped: {skipped}; windows: {windows}; '
          f'map update time on this computer: {1000 * spent / max(windows, 1):.1f} ms per window')
    for (name, _), m, gone, back in zip(VARIANTS, maps, removed, came_back):
        print(f'{name:32s} occupied at end {int(m.occupied.sum()):5d}   cells ever removed {int(gone.sum()):5d}'
              f'   removed then occupied again {int(back.sum()):5d}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
