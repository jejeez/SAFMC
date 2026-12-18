#!/usr/bin/env python3
"""Record the DECXIN camera into a ROS 2 bag for calibration, and show it on the laptop.

  source /opt/ros/jazzy/setup.bash
  ~/aruco_venv/bin/python cam_bag.py                 # until Ctrl-C
  laptop: run the usual viewer (same protocol as stream_feed_to_laptop.py, port 5000)

Floor tags stay put, one tag is moved around by hand (IDs in calib_cam.py). The status line says
which are seen and how much of the picture the moving tag has covered. Only one program can use the
camera.
"""
import argparse
import glob
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calib_cam import FLOOR_IDS, MOVING_ID, find, make_detector               # noqa: E402
from stream_feed_to_laptop import FMTS, HEADER, MAGIC, VERSION, trim_jpeg     # noqa: E402

TOPIC = '/camera/image_raw/compressed'
W, H = 1280, 800


class Bag:

    def __init__(self, path):
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                         rosbag2_py.ConverterOptions('', ''))
        self.writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=TOPIC, type='sensor_msgs/msg/CompressedImage', serialization_format='cdr'))

    def write(self, jpeg, ns):
        msg = CompressedImage(format='jpeg', data=jpeg.tobytes())
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        msg.header.frame_id = 'camera'
        self.writer.write(TOPIC, serialize_message(msg), ns)


class Coverage:
    """Which floor tags are in sight, and where in the picture the moved one has been."""

    def __init__(self):
        self.floor, self.views = set(), []
        self.areas = np.zeros((3, 3), bool)

    def add(self, found):
        self.floor |= set(found) - {MOVING_ID}
        corners = found.get(MOVING_ID)
        if corners is not None and all(np.abs(corners - v).max() > 40 for v in self.views):
            self.views.append(corners)
            for x, y in corners:
                self.areas[min(int(3 * y / H), 2), min(int(3 * x / W), 2)] = True

    def text(self, found):
        now = sorted(t for t in found if t != MOVING_ID)
        missing = sorted(set(FLOOR_IDS) - self.floor)
        grid = ' '.join(''.join('#' if a else '.' for a in row) for row in self.areas)
        return (f'floor tags now {len(now)}/{len(FLOOR_IDS)} (never seen: {missing or "none"})  '
                f'tag {MOVING_ID} {"SEEN" if MOVING_ID in found else "----"}  different views {len(self.views)}  '
                f'picture areas covered (top/middle/bottom) {grid}')


def serve(port, latest, lock):
    """Send the newest frame to one laptop at a time, as stream_feed_to_laptop.py does."""
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', port))
    server.listen(1)
    while True:
        connection, address = server.accept()
        print(f'laptop connected from {address[0]}', flush=True)
        sent = 0
        try:
            while True:
                with lock:
                    seq, ns, jpeg = latest['seq'], latest['ns'], latest['jpeg']
                if seq == sent:
                    time.sleep(0.01)
                    continue
                sent = seq
                connection.sendall(HEADER.pack(MAGIC, VERSION, FMTS['mjpg'][0], W, H,
                                               seq & 0xFFFFFFFF, ns, jpeg.nbytes))
                connection.sendall(memoryview(jpeg).cast('B'))
                time.sleep(1 / 20)          # the viewer does not need more
        except OSError:
            print('laptop disconnected', flush=True)
        finally:
            connection.close()


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    found = glob.glob('/dev/v4l/by-id/*DECXIN*video-index0')
    a.add_argument('--dev', default=found[0] if found else '/dev/video0')
    a.add_argument('--rate', type=float, default=5.0, help='frames saved per second')
    a.add_argument('--seconds', type=float, default=0.0, help='0 = until Ctrl-C')
    a.add_argument('--port', type=int, default=5000, help='0 = no laptop stream')
    a.add_argument('--out', default=str(Path.home() / 'calib' / 'camera' / time.strftime('bag_%Y%m%d_%H%M%S')))
    o = a.parse_args()
    for name in (signal.SIGINT, signal.SIGTERM):      # close the bag properly, also in the background
        signal.signal(name, signal.default_int_handler)

    cap = cv2.VideoCapture(o.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    ok, first = cap.read()
    if not ok:
        sys.exit(f'no picture from {o.dev}: is another program (the laptop stream) using the camera?')

    Path(o.out).parent.mkdir(parents=True, exist_ok=True)
    bag = Bag(o.out)
    detector = make_detector()
    cv2.setNumThreads(1)
    coverage = Coverage()
    latest, lock = {'seq': 0, 'ns': 0, 'jpeg': None}, threading.Lock()
    if o.port:
        threading.Thread(target=serve, args=(o.port, latest, lock), daemon=True).start()
    print(f'recording to {o.out}  (Ctrl-C to stop)', flush=True)

    start = next_save = next_report = time.monotonic()
    saved = 0
    try:
        while not o.seconds or time.monotonic() - start < o.seconds:
            ok, frame = cap.read()
            jpeg = trim_jpeg(frame.reshape(-1)) if ok else None
            if jpeg is None:
                time.sleep(0.01)
                continue
            ns = time.time_ns()
            with lock:
                latest.update(seq=latest['seq'] + 1, ns=ns, jpeg=jpeg)
            now = time.monotonic()
            if now < next_save:
                continue
            next_save = max(next_save + 1 / o.rate, now)
            bag.write(jpeg, ns)
            saved += 1
            grey = cv2.imdecode(jpeg, cv2.IMREAD_GRAYSCALE)
            if grey is None:
                continue
            seen = find(detector, grey, {*FLOOR_IDS, MOVING_ID})
            coverage.add(seen)
            if now >= next_report:
                next_report = now + 2.0
                print(f'{now - start:5.0f} s  {coverage.text(seen)}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        del bag
        print(f'\nsaved {saved} frames to {o.out}')


if __name__ == '__main__':
    main()
