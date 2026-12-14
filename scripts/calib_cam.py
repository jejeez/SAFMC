#!/usr/bin/env python3
"""Lens values and floor projection from a cam_bag.py recording.

  source /opt/ros/jazzy/setup.bash
  ~/aruco_venv/bin/python calib_cam.py BAG --cam-height 0.50

The tags are 4x4, 180 mm: FLOOR_IDS lie flat on the floor, MOVING_ID is moved about by hand. The
lens values come from all of them; the camera's height and tilt come from the floor tags.
--cam-height is your ruler measurement, as a check.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

TOPIC = '/camera/image_raw/compressed'
W, H = 1280, 800             # main() takes the size from the recording
DICTIONARY = cv2.aruco.DICT_4X4_250
FLOOR_IDS = (2, 22, 23, 14, 24, 115)
MOVING_ID = 21
SIZE_MM = 180.0             # side of the black square


def square(side):
    h = side / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)


# --- reading the recording ----------------------------------------------------------------------

def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    while reader.has_next():
        data = deserialize_message(reader.read_next()[1], CompressedImage).data
        image = cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is not None:
            yield image


def make_detector(refine=False):
    params = cv2.aruco.DetectorParameters()
    if refine:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTIONARY), params)


def find(detector, image, wanted):
    """{tag id: 4 corners} for the tags we put out; anything else is a false detection."""
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for c, i in zip(corners, ids.ravel()) if int(i) in wanted}


def detect(images, wanted):
    """Per frame, {tag id: 4 corners}; also one frame to draw on."""
    detector = make_detector(refine=True)
    frames, picture, most = [], None, -1
    for image in images:
        found = find(detector, image, wanted)
        if len(found) > most:
            picture, most = image, len(found)
        frames.append(found)
    return frames, picture


def split(frames, floor_ids=None, moving_id=None):
    """(floor: {id: corners}, moving: [(id, corners)]) with the moving views thinned out."""
    floor_ids, moving_id = floor_ids or FLOOR_IDS, MOVING_ID if moving_id is None else moving_id
    floor = {}
    for tag in floor_ids:
        views = np.array([f[tag] for f in frames if tag in f])
        if len(views) < 5:
            print(f'floor tag {tag}: seen in {len(views)} frames, left out')
            continue
        floor[tag] = np.median(views, axis=0)
        if np.percentile(np.abs(views - floor[tag]).max(axis=(1, 2)), 75) > 4:
            print(f'WARNING: floor tag {tag} moved in the picture: was the drone or the tag knocked?')
    kept = []
    for f in frames:
        if moving_id in f and all(np.abs(f[moving_id] - k).max() > 25 for k in kept):
            kept.append(f[moving_id])
    return floor, [(moving_id, k) for k in kept]


# --- solving ------------------------------------------------------------------------------------
#
# One fit of everything at once: the lens, the floor's direction and distance, where each floor tag
# lies on that floor, and the pose of each view of the hand-held tag.

PIXEL_SIGMA = 0.3               # px, how well a tag corner is found
CENTRE_SIGMA = 20.0             # px, how far a lens centre is normally off the picture's middle


def rays(points, k, d):
    """Unit-depth rays (x right, y down, z forward) through pixels."""
    u = cv2.undistortPointsIter(np.asarray(points, np.float64).reshape(-1, 1, 2), k, d, None, None,
                                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-10)).reshape(-1, 2)
    return np.column_stack((u, np.ones(len(u))))


def lens(shared):
    fx, fy, cx, cy, k1, k2 = shared[:6]
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]]), np.array([k1, k2, 0, 0, 0.0])


def floor_frame(roll, pitch):
    """(normal pointing at the floor, forward, left) in camera coordinates."""
    n = np.array([np.sin(roll) * np.cos(pitch), np.cos(roll) * np.cos(pitch), np.sin(pitch)])
    forward = np.array([0.0, 0.0, 1.0]) - n[2] * n
    forward /= np.linalg.norm(forward)
    left = np.cross(forward, n)
    left /= np.linalg.norm(left)
    if left[0] > 0:                 # camera x points right
        left = -left
    return n, forward, left


def floor_tag(shared, pose, size):
    """The corners of a tag lying on the floor, in camera coordinates."""
    n, forward, left = floor_frame(shared[6], shared[7])
    x, y, turn = pose
    u, v = square(size)[:, 0].astype(float), square(size)[:, 1].astype(float)
    ahead = x + u * np.sin(turn) + v * np.cos(turn)
    across = y - u * np.cos(turn) + v * np.sin(turn)
    return shared[8] * n + np.outer(ahead, forward) + np.outer(across, left)


def project(points, k, d, rvec=np.zeros(3), tvec=np.zeros(3)):
    return cv2.projectPoints(points, rvec, tvec, k, d)[0].reshape(-1, 2)


def fit(floor, moving, floor_size, moving_size, centre_sigma=CENTRE_SIGMA, verbose=False):
    k0 = np.array([[600.0, 0, W / 2], [0, 600.0, H / 2], [0, 0, 1]])
    d0 = np.zeros(5)
    observed = list(floor.values()) + [c for _, c in moving]
    n_floor = len(floor)

    # Starting point: the floor from single-tag poses, then each tag's place on it.
    normals, heights = [], []
    for c in floor.values():
        _, rv, tv = cv2.solvePnP(square(floor_size), c, k0, d0, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        normal = cv2.Rodrigues(rv)[0][:, 2]
        normal = normal if normal[1] > 0 else -normal
        normals.append(normal)
        heights.append(float(tv.ravel() @ normal))
    n = np.median(normals, axis=0)
    n /= np.linalg.norm(n)
    shared = np.array([600.0, 600.0, W / 2, H / 2, 0.0, 0.0,
                       np.arctan2(n[0], n[1]), np.arcsin(np.clip(n[2], -1, 1)), max(np.median(heights), 0.1)])
    poses = []
    for c in floor.values():
        n, forward, left = floor_frame(shared[6], shared[7])
        r = rays(c, k0, d0)
        pts = r * (shared[8] / np.maximum(r @ n, 0.05))[:, None]
        flat = np.column_stack((pts @ forward, pts @ left))
        x, y = flat.mean(axis=0)
        ex, ey = flat[1] - flat[0]              # corner 0 to 1 is the tag's "right"
        poses.append(np.array([x, y, np.arctan2(ex, -ey)]))
    for _, c in moving:
        _, rv, tv = cv2.solvePnP(square(moving_size), c, k0, d0, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        poses.append(np.concatenate((rv.ravel(), tv.ravel())))

    def view_error(shared, pose, i):
        k, d = lens(shared)
        if i < n_floor:
            px = project(floor_tag(shared, pose, floor_size), k, d)
        else:
            px = project(square(moving_size).astype(float), k, d, pose[:3], pose[3:])
        return (px - observed[i]).ravel() / PIXEL_SIGMA

    def prior(shared):
        return np.array([(shared[2] - W / 2) / centre_sigma, (shared[3] - H / 2) / centre_sigma,
                         (shared[1] - shared[0]) / 3.0, shared[5] / 0.1])

    def weights(r):         # Huber: a bad corner counts less
        e = np.abs(r)
        return np.sqrt(np.where(e <= 2, 1.0, 2 / np.maximum(e, 1e-9)))

    def cost(shared, poses):
        total = np.sum(prior(shared) ** 2)
        for i, pose in enumerate(poses):
            e = np.abs(view_error(shared, pose, i))
            total += np.sum(np.where(e <= 2, e ** 2, 4 * e - 4))
        return total

    steps = np.array([1e-3, 1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6])

    def linearise(shared, poses):
        r0 = prior(shared)
        jp = np.column_stack([(prior(shared + e) - r0) / h for e, h in zip(np.diag(steps), steps)])
        a, g, blocks = jp.T @ jp, jp.T @ r0, []
        for i, pose in enumerate(poses):
            r = view_error(shared, pose, i)
            w = weights(r)
            js = np.column_stack([(view_error(shared + e, pose, i) - r) / h for e, h in zip(np.diag(steps), steps)])
            jv = np.column_stack([(view_error(shared, pose + e, i) - r) / 1e-6 for e in np.eye(len(pose)) * 1e-6])
            r, js, jv = r * w, js * w[:, None], jv * w[:, None]
            a += js.T @ js
            g += js.T @ r
            blocks.append((js.T @ jv, jv.T @ jv, jv.T @ r))
        return a, g, blocks

    lam, value = 1e-3, cost(shared, poses)
    for iteration in range(80):
        a, g, blocks = linearise(shared, poses)
        while True:
            s = a + lam * np.diag(np.diag(a))
            rhs, inverses = g.copy(), []
            for b, c, gv in blocks:
                ci = np.linalg.pinv(c + lam * np.diag(np.diag(c)) + 1e-9 * np.eye(len(gv)))
                s -= b @ ci @ b.T
                rhs -= b @ ci @ gv
                inverses.append(ci)
            step = -np.linalg.solve(s, rhs)
            new_shared = shared + step
            new_poses = [p - ci @ (gv + b.T @ step) for p, ci, (b, _, gv) in zip(poses, inverses, blocks)]
            new_value = cost(new_shared, new_poses)
            if new_value < value:
                break
            lam *= 10
            if lam > 1e8:
                break
        if not new_value < value:
            break
        gain = (value - new_value) / value
        shared, poses, value, lam = new_shared, new_poses, new_value, max(lam / 10, 1e-7)
        if verbose:
            print(f'  step {iteration}: cost {value:.0f}', flush=True)
        if gain < 1e-6:
            break

    # How well the data pin down the shared values.
    a, _, blocks = linearise(shared, poses)
    s = a.copy()
    for b, c, _ in blocks:
        s -= b @ np.linalg.pinv(c) @ b.T
    errors = [view_error(shared, p, i) * PIXEL_SIGMA for i, p in enumerate(poses)]
    n_residuals = 8 * len(poses)
    variance = max(cost(shared, poses) / max(n_residuals - 9 - sum(len(p) for p in poses), 1), 1.0)
    sigma = np.sqrt(np.diag(np.linalg.pinv(s)) * variance)
    return shared, poses, errors, sigma


def solve(floor, moving, floor_size, moving_size, centre_sigma=CENTRE_SIGMA):
    shared, poses, errors, sigma = fit(floor, moving, floor_size, moving_size, centre_sigma)
    # Drop views of the moving tag that do not fit, and fit again.
    per_view = np.array([np.sqrt(np.mean(e ** 2)) for e in errors])
    limit = max(3 * np.median(per_view), 1.0)
    kept = [m for m, e in zip(moving, per_view[len(floor):]) if e <= limit]
    if len(kept) < len(moving):
        shared, poses, errors, sigma = fit(floor, kept, floor_size, moving_size, centre_sigma)
    k, d = lens(shared)
    normal = floor_frame(shared[6], shared[7])[0]
    off = [np.sqrt(np.mean(e ** 2)) for e in errors[:len(floor)]]
    return dict(k=k, d=d, sigma=sigma[:4], normal=normal, height=float(shared[8]),
                rms=float(np.sqrt(np.mean(np.concatenate(errors) ** 2) * 2)),
                floor_error=dict(zip(floor, off)),
                used=len(poses), views=len(floor) + len(moving),
                pitch=float(np.degrees(np.arcsin(normal[2]))),          # positive = nose down
                roll=float(np.degrees(np.arctan2(normal[0], normal[1]))))


# --- what the camera sees of the floor ----------------------------------------------------------

def to_floor(pixels, result, height):
    """(forward, left) on the floor, from the point under the camera; NaN at or above the horizon."""
    n = result['normal']
    forward = np.array([0.0, 0.0, 1.0]) - n[2] * n
    forward /= np.linalg.norm(forward)
    left = np.cross(forward, n)
    left /= np.linalg.norm(left)
    if left[0] > 0:                 # camera x points right
        left = -left
    r = rays(pixels, result['k'], result['d'])
    # Some pixels at the very edge may have no answer in the lens model: leave those out.
    back = project(r, result['k'], result['d'])
    r[np.linalg.norm(back - np.asarray(pixels, float).reshape(-1, 2), axis=1) > 1.0] = np.nan
    down = r @ n
    with np.errstate(divide='ignore', invalid='ignore'):
        pts = r * np.where(down > 1e-3, height / down, np.nan)[:, None]
    return np.column_stack((pts @ forward, pts @ left))


def side_reach(result, height, distance):
    """How far to the left and right the picture's edges are, `distance` ahead on the floor."""
    v = np.linspace(0, H - 1, 800)
    reach = []
    for x in (0, W - 1):
        p = to_floor(np.column_stack((np.full(800, x), v)), result, height)
        p = p[np.isfinite(p[:, 0]) & (p[:, 0] > 0)]
        p = p[np.argsort(p[:, 0])]
        reach.append(abs(float(np.interp(distance, p[:, 0], p[:, 1]))))
    return reach


def footprint(result, height, far_limit):
    """Edges of the floor seen by the camera: nearest distance, and left/right reach at distances."""
    u, v = np.linspace(0, W - 1, 400), np.linspace(0, H - 1, 400)
    bottom = to_floor(np.column_stack((u, np.full(400, H - 1))), result, height)
    near = float(np.nanmax(bottom[:, 0]))      # the whole strip from here on is in the picture
    table = []
    for distance in (0.75, 1.0, 1.5, 2.0, 2.5, 3.0):
        if distance < near or distance > far_limit:
            continue
        table.append([distance, *side_reach(result, height, distance)])
    return near, float(np.nanmin(bottom[:, 0])), table


def draw_grid(picture, result, path):
    """A 0.5 m floor grid drawn on a frame, to check by eye (and with a tape measure)."""
    out = cv2.cvtColor(picture, cv2.COLOR_GRAY2BGR)
    n = result['normal']
    forward = np.array([0.0, 0.0, 1.0]) - n[2] * n
    forward /= np.linalg.norm(forward)
    right = np.cross(n, forward)
    if right[0] < 0:
        right = -right

    # The lens model only holds inside the picture: further out it folds back into it.
    edge = np.concatenate((np.column_stack((np.arange(W), np.zeros(W))), np.column_stack((np.arange(W), np.full(W, H - 1))),
                           np.column_stack((np.zeros(H), np.arange(H))), np.column_stack((np.full(H, W - 1), np.arange(H)))))
    widest = np.linalg.norm(rays(edge, result['k'], result['d'])[:, :2], axis=1).max()
    radius = np.linspace(0, 3, 3001)
    k1, k2 = result['d'][:2]
    turns = np.nonzero(np.diff(radius * (1 + k1 * radius ** 2 + k2 * radius ** 4)) <= 0)[0]
    if len(turns):
        widest = min(widest, radius[turns[0]])

    def line(a, b, label):
        t = np.linspace(0, 1, 200)[:, None]
        pts = a + t * (b - a)
        pts = pts[pts[:, 2] > 0.1]
        if len(pts) < 2:
            return
        px = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), result['k'], result['d'])[0].reshape(-1, 2)
        angle_ok = np.linalg.norm(pts[:, :2], axis=1) <= widest * pts[:, 2]
        px = px[angle_ok & (px[:, 0] >= 0) & (px[:, 0] < W) & (px[:, 1] >= 0) & (px[:, 1] < H)]
        if len(px) > 1:
            cv2.polylines(out, [px.astype(np.int32)], False, (0, 255, 255), 1)
            cv2.putText(out, label, tuple(int(c) for c in px[0]), 0, 0.5, (0, 255, 255), 1)

    foot = n * result['height']
    for d in np.arange(0.5, 3.01, 0.5):
        line(foot + forward * d - right * 2, foot + forward * d + right * 2, f'{d:.1f} m')
    for s in np.arange(-1.5, 1.51, 0.5):
        line(foot + right * s + forward * 0.3, foot + right * s + forward * 3.0,
             f'{abs(s):.1f} {"R" if s > 0.1 else "L" if s < -0.1 else "mid"}')
    cv2.imwrite(str(path), out)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('bag')
    a.add_argument('--floor-size', type=float, default=SIZE_MM, help='mm')
    a.add_argument('--moving-size', type=float, default=SIZE_MM, help='mm')
    a.add_argument('--floor-ids', type=int, nargs='+', default=list(FLOOR_IDS))
    a.add_argument('--moving-id', type=int, default=MOVING_ID)
    a.add_argument('--cam-height', type=float, help='m above the floor during the recording, by ruler')
    a.add_argument('--check-id', type=int, default=24, help='floor tag straight ahead of the camera')
    a.add_argument('--check-distance', type=float, help='m from the lens to its centre, by tape, as a check')
    a.add_argument('--centre-sigma', type=float, default=CENTRE_SIGMA,
                   help='px the lens centre may be off the middle; small = fixed, large = free')
    a.add_argument('--flight-cam-height', type=float, default=0.5, help='m above the floor in flight')
    a.add_argument('--max-range', type=float, default=2.0, help='m, farthest a marker is detected')
    a.add_argument('--out', default=str(Path.home() / 'calib' / 'camera'))
    o = a.parse_args()

    frames, picture = detect(read_bag(o.bag), {*o.floor_ids, o.moving_id})
    global W, H
    H, W = picture.shape
    floor, moving = split(frames, o.floor_ids, o.moving_id)
    print(f'{len(frames)} frames; floor tags {sorted(floor)}; tag {o.moving_id} in {len(moving)} different views')
    if not floor or len(moving) < 10:
        raise SystemExit('not enough: need at least one floor tag and 10 different views of the moving one')
    r = solve(floor, moving, o.floor_size / 1000, o.moving_size / 1000, o.centre_sigma)
    k, d, s = r['k'], r['d'], r['sigma']
    fov = lambda f, n: 2 * np.degrees(np.arctan(n / 2 / f))      # noqa: E731
    print(f'\nlens: fx {k[0, 0]:.1f} +/- {s[0]:.1f}   fy {k[1, 1]:.1f} +/- {s[1]:.1f}   '
          f'cx {k[0, 2]:.1f} +/- {s[2]:.1f}   cy {k[1, 2]:.1f} +/- {s[3]:.1f}')
    print(f'      distortion {np.round(d, 4).tolist()}')
    print(f'      fit error {r["rms"]:.2f} px from {r["used"]} of {r["views"]} views; '
          f'about {fov(k[0, 0], W):.0f} x {fov(k[1, 1], H):.0f} deg before distortion')
    print(f'mounting: camera {r["height"]:.3f} m above the floor, pitch {r["pitch"]:+.1f} deg (+ = down), '
          f'roll {r["roll"]:+.1f} deg')
    print('          floor tag fit, px: ' + '  '.join(f'{t}: {e:.2f}' for t, e in r['floor_error'].items()))
    if o.cam_height:
        print(f'          your ruler: {o.cam_height:.3f} m, difference '
              f'{100 * (r["height"] - o.cam_height) / o.cam_height:+.1f} %')

    if o.check_id in floor:
        forward, left = to_floor(floor[o.check_id], r, r['height']).mean(axis=0)
        straight = float(np.sqrt(forward ** 2 + left ** 2 + r['height'] ** 2))
        print(f'tag {o.check_id}: {forward:.3f} m ahead along the floor, {abs(left):.3f} m '
              f'{"left" if left > 0 else "right"} ({np.degrees(np.arctan2(left, forward)):+.1f} deg, + = left), '
              f'{straight:.3f} m in a straight line from the lens')
        if o.check_distance:
            print(f'          your tape: {o.check_distance:.3f} m; straight-line differs by '
                  f'{100 * (straight - o.check_distance) / o.check_distance:+.1f} %, along-floor by '
                  f'{100 * (forward - o.check_distance) / o.check_distance:+.1f} %')

    near, corner, table = footprint(r, o.flight_cam_height, o.max_range)
    print(f'\nat {o.flight_cam_height} m: floor seen from {near:.2f} m ahead (corners from {corner:.2f} m)')
    for distance, left, right in table:
        print(f'  {distance:.2f} m ahead: {left:.2f} m to the left, {right:.2f} m to the right')

    print('\nfor the camera: block in fsm_safmc.yaml (as calculated, no allowance for error):')
    for name, distance in (('near', near), ('far', o.max_range)):
        left, right = side_reach(r, o.flight_cam_height, distance)
        print(f'      {name}: {distance:.2f}\n      {name}_left: {left:.2f}\n      {name}_right: {right:.2f}')

    out = Path(o.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / f'decxin_new_{W}x{H}.yaml').write_text(
        f'# calib_cam.py, from {Path(o.bag).name}\nfx: {k[0, 0]:.3f}\nfy: {k[1, 1]:.3f}\n'
        f'cx: {k[0, 2]:.3f}\ncy: {k[1, 2]:.3f}\ndist: {[round(float(v), 6) for v in d]}\n')
    draw_grid(picture, r, out / 'floor_grid.png')
    print(f'\nwrote {out / f"decxin_new_{W}x{H}.yaml"} and {out / "floor_grid.png"}')


if __name__ == '__main__':
    main()
