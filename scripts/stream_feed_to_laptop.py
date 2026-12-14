#!/usr/bin/env python3
"""
stream_feed_to_laptop.py: runs on the Raspberry Pi.

Grabs frames from a USB webcam and streams them to the laptop over TCP.
The laptop connects to the Pi (run laptop_cam_viewer.py <pi-ip>).

Raw modes (camera in YUYV, no codec anywhere, plain pixel bytes on the wire):
    --fmt gray    Y (luma) only            1   byte/px
    --fmt yuv420  I420 planar              1.5 byte/px   (default)
    --fmt yuyv    exactly what the camera  2   byte/px   (no conversion at all on the Pi)
    --fmt bgr     OpenCV BGR               3   byte/px

Compressed modes (roughly 5-15x smaller, lossy):
    --fmt mjpg    camera in MJPG mode; the Pi forwards the camera's own JPEG
                  bytes untouched. Zero encoding cost on the Pi, and the camera
                  can run far faster (your --list shows MJPG 1280x720 up to 120 fps).
    --fmt jpeg    camera in YUYV; the Pi JPEG-encodes each frame at --quality
                  (default 85). Costs Pi CPU, but you control the quality.

Raw bandwidth = width x height x bytes/px x fps x 8. The Pi 4B's Wi-Fi realistically
moves 35-80 Mbps, so check the estimate printed at startup. If the link can't keep
up, the Pi does NOT queue frames (that would make latency grow forever); it always
sends the newest frame and skips the ones in between. The viewer shows how many
were skipped.

Install on the Pi (Raspberry Pi OS Bookworm):
    sudo apt install python3-opencv v4l-utils

Examples:
    python3 stream_feed_to_laptop.py --list                       # what modes does my webcam support?
    python3 stream_feed_to_laptop.py --width 640 --height 480 --fps 15
    python3 stream_feed_to_laptop.py --fmt gray --fps 30
    python3 stream_feed_to_laptop.py --fmt mjpg --width 1280 --height 720 --fps 30
    python3 stream_feed_to_laptop.py --fmt jpeg --quality 80 --width 1280 --height 720 --fps 30
    python3 stream_feed_to_laptop.py --test-pattern               # test the Wi-Fi link with no camera
"""
import argparse
import os
import socket
import struct
import subprocess
import threading
import time

import cv2
import numpy as np

# ---- wire protocol (shared with laptop_cam_viewer.py) ----
# magic, version, fmt, width, height, seq, capture_time_ns (Pi clock), payload_len
HEADER = struct.Struct("!4sBBHHIQI")
MAGIC, VERSION = b"RAWF", 1
# name -> (wire code, bytes per pixel; None = compressed, size varies with the scene)
FMTS = {"gray": (1, 1.0), "yuv420": (2, 1.5), "yuyv": (3, 2.0), "bgr": (4, 3.0),
        "mjpg": (5, None), "jpeg": (6, None)}


def trim_jpeg(buf):
    """Cut a camera MJPG buffer down to exactly one JPEG (SOI .. first EOI after SOS).

    Depending on the OpenCV build, the V4L2 buffer can come back at its full
    allocated size with stale bytes after the real image. Returns None if the
    buffer isn't a JPEG at all.
    """
    b = buf.tobytes() if isinstance(buf, np.ndarray) else bytes(buf)
    if not b.startswith(b"\xff\xd8"):
        return None
    sos = b.find(b"\xff\xda")
    eoi = b.find(b"\xff\xd9", sos if sos > 0 else 2)
    if eoi < 0:
        return None  # truncated frame
    return np.frombuffer(b, np.uint8, count=eoi + 2)


def fourcc_str(value):
    v = int(value)
    return "".join(chr((v >> (8 * i)) & 0xFF) for i in range(4))


# ---------------- frame sources ----------------
class UsbCamera:
    """Continuously grabs the newest frame from a V4L2 webcam (YUYV, or MJPG for --fmt mjpg)."""

    def __init__(self, args):
        self.raw_yuyv = args.fmt == "yuyv"
        self.passthrough = args.fmt == "mjpg"
        self.want = "MJPG" if self.passthrough else "YUYV"
        self.bad_jpegs = 0
        self.cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f"could not open camera {args.device} (try --list, or check `ls /dev/video*`)")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.want))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        self.cap.set(cv2.CAP_PROP_FPS, args.fps)
        # NOT setting CAP_PROP_BUFFERSIZE=1: with a single V4L2 buffer the driver has
        # nowhere to put frame N+1 while we're still converting frame N, so it drops it
        # and the camera runs at exactly half its rate. Latency stays low anyway because
        # the grabber thread reads continuously and keeps only the newest frame.
        if self.raw_yuyv or self.passthrough:
            self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)  # hand back the camera's bytes untouched

        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.fps = self.cap.get(cv2.CAP_PROP_FPS)
        fourcc = fourcc_str(self.cap.get(cv2.CAP_PROP_FOURCC))
        print(f"camera negotiated {self.width}x{self.height} @ {self.fps:.1f} fps, format {fourcc}")
        if (self.width, self.height) != (args.width, args.height):
            print(f"  NOTE: asked for {args.width}x{args.height}; the camera doesn't offer that in "
                  f"{self.want}. Run --list to see what it does offer.")
        if fourcc != self.want:
            raise SystemExit(f"camera is delivering {fourcc}, not {self.want}, for this mode. "
                             f"Pick a size/fps that --list shows under '{self.want}'.")

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            return None
        if self.passthrough:
            jpg = trim_jpeg(frame.reshape(-1))
            if jpg is None:
                self.bad_jpegs += 1
                if self.bad_jpegs in (1, 10, 100, 1000):
                    print(f"camera sent {self.bad_jpegs} corrupt/truncated MJPG frame(s); skipped", flush=True)
            return jpg
        if self.raw_yuyv:
            expected = self.width * self.height * 2
            if frame.size != expected:
                raise SystemExit(f"--fmt yuyv: got {frame.size} bytes per frame, expected {expected}. "
                                 f"This OpenCV build won't pass YUYV through; use --fmt yuv420 or bgr.")
            frame = frame.reshape(self.height, self.width, 2)
        return frame

    def close(self):
        self.cap.release()


class TestPattern:
    """Synthetic frames, so the Wi-Fi link can be tested without a camera."""

    def __init__(self, args):
        self.width, self.height, self.fps = args.width, args.height, float(args.fps)
        self.n = 0
        self.next_t = time.monotonic()
        x = np.linspace(0, 255, self.width, dtype=np.uint8)
        self.base = np.dstack([np.tile(x, (self.height, 1))] * 3)
        print(f"test pattern {self.width}x{self.height} @ {self.fps:.1f} fps")

    def read(self):
        self.next_t += 1.0 / self.fps
        time.sleep(max(0.0, self.next_t - time.monotonic()))
        frame = self.base.copy()
        bar = (self.n * 8) % self.width
        frame[:, bar:bar + 20] = (0, 0, 255)
        cv2.putText(frame, f"frame {self.n}", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
        self.n += 1
        return frame

    def close(self):
        pass


# ---------------- grabber thread ----------------
class Grabber(threading.Thread):
    """Keeps only the newest frame, so a slow network never makes latency pile up."""

    def __init__(self, source):
        super().__init__(daemon=True)
        self.source = source
        self.cond = threading.Condition()
        self.frame, self.seq, self.t_ns = None, 0, 0
        self.captured = 0

    def run(self):
        # An exception (even SystemExit) inside a thread would otherwise kill only this
        # thread, silently: the server keeps accepting the laptop but never sends a frame,
        # and the laptop just sees a timeout. Make any camera error loud and fatal instead.
        try:
            self._loop()
        except BaseException as e:
            print(f"\nCAMERA THREAD CRASHED: {e!r}\nstopping.", flush=True)
            os._exit(1)

    def _loop(self):
        fails = 0
        while True:
            frame = self.source.read()
            if frame is None:
                fails += 1
                if fails in (10, 100):
                    print("camera returned no frame repeatedly; is it unplugged?")
                time.sleep(0.01)
                continue
            fails = 0
            with self.cond:
                self.frame, self.seq, self.t_ns = frame, self.seq + 1, time.time_ns()
                self.captured += 1
                self.cond.notify_all()

    def wait_newer(self, seq, timeout=1.0):
        with self.cond:
            self.cond.wait_for(lambda: self.seq != seq, timeout=timeout)
            return self.frame, self.seq, self.t_ns


def to_wire(frame, fmt, quality=85):
    """Turn a captured frame into the bytes that go on the wire."""
    if fmt == "mjpg" and frame.ndim == 1:
        return frame  # the camera's own JPEG, forwarded untouched
    if fmt in ("jpeg", "mjpg"):  # mjpg here only for --test-pattern, which has no camera JPEG
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        return buf.reshape(-1)
    if fmt == "yuyv":
        return frame  # already the camera's raw bytes
    if fmt == "bgr":
        return frame
    if fmt == "gray":
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.cvtColor(frame, cv2.COLOR_BGR2YUV_I420)  # yuv420


# ---------------- streaming to one laptop ----------------
def stream_to(conn, grabber, args, width, height):
    fmt_code, _ = FMTS[args.fmt]
    last_seq, sent, skipped, nbytes = grabber.seq, 0, 0, 0
    captured0, t0 = grabber.captured, time.monotonic()
    stalled_since = None
    while True:
        frame, seq, t_ns = grabber.wait_newer(last_seq)
        if seq == last_seq or frame is None:
            # camera stalled: nothing to send, so the laptop will eventually time out
            now = time.monotonic()
            stalled_since = stalled_since or now
            if now - stalled_since >= 3.0:
                print("camera has delivered no new frame for 3 s: nothing to send to the laptop "
                      "(unplugged? wrong --device? see the hints printed at startup)", flush=True)
                stalled_since = now
            continue
        stalled_since = None
        if last_seq:
            skipped += max(0, seq - last_seq - 1)
        last_seq = seq
        payload = np.ascontiguousarray(to_wire(frame, args.fmt, args.quality))
        header = HEADER.pack(MAGIC, VERSION, fmt_code, width, height, seq & 0xFFFFFFFF, t_ns, payload.nbytes)
        t_send = time.monotonic()
        conn.sendall(header)
        conn.sendall(memoryview(payload).cast("B"))
        sent += 1
        nbytes += len(header) + payload.nbytes

        # Bandwidth cap: blasting the Pi's Wi-Fi at 100% can stall its radio firmware and
        # knock the Pi off the network entirely. Pace frames so the average stays under
        # --max-mbps; the grabber keeps only the newest frame, so this just lowers fps.
        if args.max_mbps > 0:
            budget = (len(header) + payload.nbytes) * 8 / (args.max_mbps * 1e6)
            time.sleep(max(0.0, budget - (time.monotonic() - t_send)))

        dt = time.monotonic() - t0
        if dt >= 2.0:
            cam_fps = (grabber.captured - captured0) / dt
            line = (f"camera {cam_fps:5.1f} fps | sent {sent / dt:5.1f} fps | "
                    f"{nbytes * 8 / dt / 1e6:6.1f} Mbps | {nbytes / max(sent, 1) / 1024:5.0f} KiB/frame")
            if skipped:
                line += f" | skipped {skipped} (link too slow)"
            print(line, flush=True)
            sent, skipped, nbytes, captured0, t0 = 0, 0, 0, grabber.captured, time.monotonic()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--device", default="/dev/video0")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--fmt", choices=FMTS, default="yuv420")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--quality", type=int, default=85,
                   help="JPEG quality 1-100 for --fmt jpeg (and --fmt mjpg with --test-pattern)")
    p.add_argument("--max-mbps", type=float, default=40.0,
                   help="cap on average send rate (default 40, safe for Pi Wi-Fi); 0 = no cap")
    p.add_argument("--test-pattern", action="store_true", help="send synthetic frames instead of the camera")
    p.add_argument("--list", action="store_true", help="list the webcam's supported modes and exit")
    args = p.parse_args()

    if args.list:
        try:
            subprocess.run(["v4l2-ctl", "-d", args.device, "--list-formats-ext"], check=False)
        except FileNotFoundError:
            print("v4l2-ctl not found: sudo apt install v4l-utils")
        return

    if not 1 <= args.quality <= 100:
        raise SystemExit("--quality must be 1-100")
    if args.test_pattern and args.fmt == "yuyv":
        raise SystemExit("--fmt yuyv needs the real camera; use gray/yuv420/bgr with --test-pattern")
    source = TestPattern(args) if args.test_pattern else UsbCamera(args)
    width, height = source.width, source.height
    if args.fmt == "yuv420" and (width % 2 or height % 2):
        raise SystemExit("yuv420 needs even width and height")

    bpp = FMTS[args.fmt][1]
    compressed = bpp is None
    # compressed size depends on the scene; ~0.15 byte/px is a typical high-quality JPEG
    frame_bytes = int(width * height * (0.15 if compressed else bpp))
    est = frame_bytes * 8 * float(source.fps or args.fps) / 1e6
    if compressed:
        print(f"{args.fmt}: compressed, size depends on the scene (rough guess ~{frame_bytes / 1024:.0f} "
              f"KiB/frame, ~{est:.0f} Mbps). Watch the live KiB/frame and Mbps below.")
    else:
        print(f"{args.fmt}: {frame_bytes / 1024:.0f} KiB/frame -> ~{est:.0f} Mbps at full frame rate")
    if args.max_mbps > 0 and est > args.max_mbps and not compressed:
        capped_fps = args.max_mbps * 1e6 / (frame_bytes * 8)
        print(f"  over the {args.max_mbps:.0f} Mbps cap, so expect about {capped_fps:.1f} fps on the laptop.\n"
              f"  For more fps: lower --width/--height, use --fmt gray, or raise --max-mbps (risky on Wi-Fi).")

    grabber = Grabber(source)
    grabber.start()

    # Prove the camera actually produces frames BEFORE inviting the laptop in.
    print("waiting for the first camera frame ...", flush=True)
    grabber.wait_newer(0, timeout=8.0)
    if grabber.captured == 0:
        print("WARNING: camera opened but gave no frame in 8 s, so the laptop would only see timeouts.\n"
              "  - a USB webcam usually creates two nodes (video0 = picture, video1 = metadata);\n"
              "    see which one is yours with:  v4l2-ctl --list-devices  then pass --device /dev/videoN\n"
              f"  - try a mode from --list that is listed under {'MJPG' if args.fmt == 'mjpg' else 'YUYV'}\n"
              "  - check the link itself without the camera:  --test-pattern\n"
              "  still listening, in case the camera is just slow to start.", flush=True)
    else:
        print(f"camera OK: first frame received", flush=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.port))
    srv.listen(1)
    print(f"waiting for laptop on TCP {args.port} ...")
    try:
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # small send buffer (Linux doubles it) = about 1 frame in flight, so latency stays low
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, max(frame_bytes // 2, 65536))
            print(f"laptop connected from {addr[0]}")
            try:
                stream_to(conn, grabber, args, width, height)
            except (BrokenPipeError, ConnectionResetError, OSError) as e:
                print(f"laptop disconnected ({e.__class__.__name__}); waiting again ...")
            finally:
                conn.close()
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
        srv.close()


if __name__ == "__main__":
    main()
