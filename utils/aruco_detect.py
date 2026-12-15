#!/usr/bin/env python3
"""Lightweight 4x4 ArUco detector for the DCXIN USB camera. --bits 5 for 5x5 tags.

ROS 1 (Noetic) port of main's scripts/aruco_detect.py (Pi 5, ROS 2). Changed: rospy instead of
rclpy; the camera device and size (--width/--height, default 1280x720 MJPG at 30 fps, a mode this
camera has); it stops when the node is shut down (rosnode kill). The detection is main's, unchanged.
With --ros it publishes on EVERY processed frame, "ids": [] when no tag is in view: fsm_safmc_swarm
uses that arrival as the camera heartbeat.

CPU savings:
  * Camera sends MJPEG; frames are taken as raw JPEG bytes (no colour decode).
  * Frames are only decoded when they will be processed (--rate cap); the rest are grabbed and dropped.
  * Decoding uses libjpeg DCT scaling straight to grayscale at 1/2, 1/4 or 1/8 size (--scale),
    which is several times cheaper than a full colour decode + resize. The default is full size
    (--scale 1): at half size, flat floor tags 1-2 m away were missed.
  * One adaptive-threshold pass by default (--passes); OpenCV single-threaded; corner refinement
    only when pose is needed. Measured: ~36 % of one Pi 5 core at 15 Hz (default settings).
  * Optional --record writes the raw JPEG frames to a .mjpg file (no re-encode, ~0 CPU),
    because only one process can open the camera (cam.sh and this script cannot run together).

Output: one line per change of visible markers on stdout, a stats line every --stats s,
optional CSV log (--log), optional ROS topics (--ros):
  /aruco/detections  std_msgs/String  JSON {"t", "ids", "markers": [{"id", "c": [u,v], "corners",
                                            "pose": [x,y,z,rx,ry,rz] (only with --size)}]}
  /aruco/pose        geometry_msgs/PoseStamped  first/closest marker, camera frame (only with --size)
  /aruco/image/compressed  sensor_msgs/CompressedImage  the camera's own JPEG frames, untouched (no
                     decode, no re-encode), at most --img-rate per second and ONLY while something
                     subscribes (record.sh does): no cost otherwise
Pixel coordinates are always in the full --width x --height image, whatever --scale is.
"""
import argparse, json, os, sys, time

import cv2
import numpy as np

DEV = "/dev/v4l/by-id/usb-DCXIN_DCXIN_Camera_01.00.000-video-index0"
DICTS = {(bits, n): getattr(cv2.aruco, f"DICT_{bits}X{bits}_{n}") for bits in (4, 5) for n in (50, 100, 250, 1000)}
DECODE = {1: cv2.IMREAD_GRAYSCALE, 2: cv2.IMREAD_REDUCED_GRAYSCALE_2,
          4: cv2.IMREAD_REDUCED_GRAYSCALE_4, 8: cv2.IMREAD_REDUCED_GRAYSCALE_8}


def parse():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--dev", default=DEV)
    a.add_argument("--width", type=int, default=1280, help="camera MJPG mode (this camera: 640x360, 1280x720, "
                   "1920x1080, 1920x1200)")
    a.add_argument("--height", type=int, default=720)
    a.add_argument("--bits", type=int, default=4, choices=(4, 5), help="tag pattern: 4x4 (default) or 5x5")
    a.add_argument("--dict", type=int, default=250, choices=(50, 100, 250, 1000),
                   help="dictionary size; smallest that covers your IDs is safest (default 250 = ids 0-249)")
    a.add_argument("--rate", type=float, default=15.0, help="max detections per second (camera runs 30)")
    a.add_argument("--scale", type=int, default=1, choices=sorted(DECODE),
                   help="decode downscale: 1 = full size (default), 2 = half, 4 = quarter (cheaper, shorter range)")
    a.add_argument("--passes", type=int, default=1, choices=(1, 2, 3),
                   help="adaptive-threshold passes: 1 cheapest (default), 2-3 more robust in mixed light")
    a.add_argument("--size", type=float, default=0.0,
                   help="marker black-square side in metres; turns pose on (uses --calib)")
    a.add_argument("--calib", default="",
                   help="camera intrinsics yaml at --width x --height (fx fy cx cy dist); needed by --size")
    a.add_argument("--ros", action="store_true", help="publish ROS topics (ROS 1)")
    a.add_argument("--log", default="", help="CSV log path (t,id,u,v[,x,y,z])")
    a.add_argument("--record", default="", help="also save raw MJPEG frames to this .mjpg file")
    a.add_argument("--img-rate", type=float, default=10.0, help="max /aruco/image/compressed frames per second, "
                   "published only while it has a subscriber (--ros; 0 = never)")
    a.add_argument("--stats", type=float, default=5.0, help="stats line period, s (0 = off)")
    a.add_argument("--quiet", action="store_true", help="no per-change detection lines")
    return a.parse_args()


def load_calib(path):
    import yaml  # python3-yaml comes with ROS
    c = yaml.safe_load(open(path))
    K = np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1]], dtype=np.float64)
    D = np.array(c.get("dist", [0, 0, 0, 0, 0]), dtype=np.float64)
    return K, D


def open_cam(dev, width, height):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # hand us the raw JPEG bytes
    # buffer count left at default: every frame is grabbed (cheap), so the queue never goes stale;
    # BUFFERSIZE 1 made the driver drop every other frame (15 fps).
    return cap


def main():
    o = parse()
    cv2.setNumThreads(1)

    params = cv2.aruco.DetectorParameters()
    # ArUco3 mode off: at 640x360 it saved no time (2.6 vs 2.7 ms) and its 32 px minimum side
    # dropped far markers; without it markers down to ~44 px (full-res) side are found.
    params.useAruco3Detection = False
    # Adaptive-threshold passes dominate the cost (Pi 5, 640x360 real frame: 1 pass 2.8 ms,
    # 2 passes 5.6 ms, OpenCV default 3 passes 9.3 ms). Window sizes are for the decoded image.
    wmin, wmax, wstep = {1: (13, 13, 10), 2: (7, 21, 14), 3: (3, 23, 10)}[o.passes]
    params.adaptiveThreshWinSizeMin = wmin
    params.adaptiveThreshWinSizeMax = wmax
    params.adaptiveThreshWinSizeStep = wstep
    K = D = None
    if o.size > 0:
        if not o.calib or not os.path.exists(o.calib):
            sys.exit(f"pose needs a calibration file: {o.calib} not found")
        K, D = load_calib(o.calib)
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    else:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICTS[o.bits, o.dict]), params)
    half = o.size / 2.0
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float32)

    pub = pose_pub = node = img_pub = None
    if o.ros:
        import rospy
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped
        # disable_signals: Ctrl-C stays a KeyboardInterrupt (the finally below closes the camera and
        # files); rosnode kill ends the loop through rospy.is_shutdown().
        rospy.init_node("aruco_detect", disable_signals=True)
        node = rospy
        pub = rospy.Publisher("/aruco/detections", String, queue_size=10)
        if K is not None:
            pose_pub = rospy.Publisher("/aruco/pose", PoseStamped, queue_size=10)
        if o.img_rate > 0:
            from sensor_msgs.msg import CompressedImage
            img_pub = rospy.Publisher("/aruco/image/compressed", CompressedImage, queue_size=2)

    logf = open(o.log, "a", buffering=1) if o.log else None
    if logf and logf.tell() == 0:
        logf.write("t,id,u,v,x,y,z\n")
    recf = open(o.record, "ab") if o.record else None

    cap = None
    period = 1.0 / o.rate if o.rate > 0 else 0.0
    next_t = next_img = 0.0
    img_period = 1.0 / o.img_rate if o.img_rate > 0 else 0.0
    last_ids = None
    n_grab = n_det = 0
    t_det = 0.0
    st_t0, st_cpu0 = time.monotonic(), sum(os.times()[:2])
    fails = 0
    print(f"aruco: DICT_{o.bits}X{o.bits}_{o.dict}, {o.width}x{o.height}, rate {o.rate} Hz, decode 1/{o.scale}, "
          f"passes {o.passes}, pose {'on' if K is not None else 'off'}, ros {'on' if o.ros else 'off'}", flush=True)
    try:
        while not (node is not None and node.is_shutdown()):
            if cap is None:
                cap = open_cam(o.dev, o.width, o.height)
                if cap is None:
                    print("aruco: camera not available, retrying in 1 s", flush=True)
                    time.sleep(1.0)
                    continue
            if not cap.grab():
                fails += 1
                if fails > 10:     # USB drop: reopen
                    print("aruco: camera lost, reopening", flush=True)
                    cap.release(); cap = None; fails = 0
                    time.sleep(0.5)
                continue
            fails = 0
            n_grab += 1
            now = time.monotonic()
            want = now >= next_t
            want_img = img_pub is not None and now >= next_img and img_pub.get_num_connections() > 0
            if not (want or recf or want_img):
                continue
            ok, buf = cap.retrieve()
            if not ok:
                continue
            if recf:
                recf.write(buf.tobytes())
            if want_img and (buf.ndim == 1 or buf.shape[0] == 1):     # raw JPEG bytes only
                from sensor_msgs.msg import CompressedImage
                msg = CompressedImage(format="jpeg", data=buf.tobytes())
                msg.header.stamp = node.Time.now()
                msg.header.frame_id = "camera"
                img_pub.publish(msg)
                next_img = max(next_img + img_period, now)
            if not want:
                continue
            next_t = max(next_t + period, now) if period else now

            t0 = time.perf_counter()
            if buf.ndim == 1 or buf.shape[0] == 1:
                img = cv2.imdecode(buf, DECODE[o.scale])
            else:                                       # backend ignored CONVERT_RGB: already decoded
                img = cv2.cvtColor(buf, cv2.COLOR_BGR2GRAY)
                if o.scale > 1:
                    img = cv2.resize(img, None, fx=1 / o.scale, fy=1 / o.scale, interpolation=cv2.INTER_AREA)
            if img is None:
                continue
            corners, ids, _ = det.detectMarkers(img)
            t_det += time.perf_counter() - t0
            n_det += 1

            stamp = time.time()
            markers = []
            if ids is not None:
                for c, i in zip(corners, ids.ravel()):
                    c = c.reshape(4, 2) * o.scale            # back to full-res pixels
                    m = {"id": int(i), "c": [round(float(c[:, 0].mean()), 1), round(float(c[:, 1].mean()), 1)],
                         "corners": np.round(c, 1).tolist()}
                    if K is not None:
                        ok_p, rvec, tvec = cv2.solvePnP(obj, c.astype(np.float32), K, D,
                                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
                        if ok_p:
                            m["pose"] = [round(float(v), 4) for v in (*tvec.ravel(), *rvec.ravel())]
                    markers.append(m)
                markers.sort(key=lambda m: m["pose"][2] if "pose" in m else 0.0)   # closest first

            id_set = tuple(sorted(m["id"] for m in markers))
            if id_set != last_ids and not o.quiet:
                if markers:
                    txt = "  ".join(f"id {m['id']} @({m['c'][0]:.0f},{m['c'][1]:.0f})" +
                                    (" xyz %.2f %.2f %.2f m" % tuple(m["pose"][:3]) if "pose" in m else "")
                                    for m in markers)
                else:
                    txt = "none"
                print(f"{time.strftime('%H:%M:%S')} markers: {txt}", flush=True)
            last_ids = id_set

            if logf:
                for m in markers:
                    p = m.get("pose", ["", "", ""])
                    logf.write(f"{stamp:.3f},{m['id']},{m['c'][0]},{m['c'][1]},{p[0]},{p[1]},{p[2]}\n")
            if pub is not None:
                from std_msgs.msg import String
                pub.publish(String(data=json.dumps({"t": round(stamp, 3), "ids": list(id_set), "markers": markers})))
                if pose_pub is not None and markers and "pose" in markers[0]:
                    from geometry_msgs.msg import PoseStamped
                    x, y, z, rx, ry, rz = markers[0]["pose"]
                    R, _ = cv2.Rodrigues(np.array([rx, ry, rz]))
                    qw = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
                    qx = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
                    qy = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
                    qz = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
                    ps = PoseStamped()
                    ps.header.stamp = node.Time.now()
                    ps.header.frame_id = f"camera/aruco_{markers[0]['id']}"
                    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
                    ps.pose.orientation.x, ps.pose.orientation.y = float(qx), float(qy)
                    ps.pose.orientation.z, ps.pose.orientation.w = float(qz), float(qw)
                    pose_pub.publish(ps)

            if o.stats and now - st_t0 >= o.stats:
                cpu = sum(os.times()[:2])
                dt = now - st_t0
                print(f"stats: grab {n_grab / dt:.1f} fps, detect {n_det / dt:.1f} Hz, "
                      f"{1000 * t_det / max(n_det, 1):.1f} ms/frame, CPU {100 * (cpu - st_cpu0) / dt:.0f}% of one core",
                      flush=True)
                st_t0, st_cpu0, n_grab, n_det, t_det = now, cpu, 0, 0, 0.0
    except KeyboardInterrupt:
        pass
    finally:
        if cap is not None:
            cap.release()
        for f in (logf, recf):
            if f:
                f.close()
        if node is not None and not node.is_shutdown():
            node.signal_shutdown("aruco_detect stopped")


if __name__ == "__main__":
    main()
