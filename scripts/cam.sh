#!/bin/bash
# USB camera recorder (DECXIN UVC cam), GStreamer only, no ROS, no decode/re-encode.
#   cam.sh [mode] [seconds]   start in background; mode 800 (default, 1280x800@30, the whole sensor)
#                             or 720 (1280x720@30); seconds 0 = until stop
#   cam.sh stop               stop cleanly (EOS, file finalised)
#   cam.sh status             running? + current file size
#   cam.sh test               5 s clip, prints frame count / fps
# Saves the camera's own MJPEG frames into ~/videos/cam_<stamp>_<mode>.mkv (Pi 5 has no HW H.264;
# passthrough cost ~15 % of one core on the Pi 4, ~2 MB/s at 720p). Runs on core 3 like the recorders.
DEV=/dev/v4l/by-id/usb-DECXIN_CAMERA_DECXIN_CAMERA_01.00.00-video-index0
D=$HOME/videos; PIDF=/tmp/cam_rec.pid; LOG=/tmp/cam_rec.log
mkdir -p "$D"

running() { [ -f $PIDF ] && kill -0 "$(cat $PIDF)" 2>/dev/null; }

case "$1" in
  stop)
    if running; then
      P=$(cat $PIDF); kill -INT "$P"
      for i in $(seq 50); do kill -0 "$P" 2>/dev/null || break; sleep 0.1; done
      kill -0 "$P" 2>/dev/null && { kill -9 "$P"; echo "cam: forced stop (file may be unfinalised)"; }
      rm -f $PIDF; echo "cam stopped: $(cat /tmp/cam_rec.file 2>/dev/null)"
    else rm -f $PIDF; echo "cam: not running"; fi
    exit 0 ;;
  status)
    if running; then F=$(cat /tmp/cam_rec.file); echo "cam RUNNING pid $(cat $PIDF): $F $(du -h "$F" | cut -f1)"
    else echo "cam: not running"; fi
    exit 0 ;;
esac

[ -e "$DEV" ] || { echo "cam: camera not found ($DEV). Check cable (needs a data USB-C cable), lsusb"; exit 1; }
[ -r "$DEV" ] || { echo "cam: no permission on $DEV (user not in group video? re-login after usermod)"; exit 1; }
running && { echo "cam: already running ($(cat /tmp/cam_rec.file)); cam.sh stop first"; exit 1; }

MODE=${1:-800}; N=${2:-0}
if [ "$MODE" = "test" ]; then MODE=800; N=5; TEST=1; fi
case "$MODE" in
  720)  W=1280; H=720 ;;
  800)  W=1280; H=800 ;;
  *) echo "cam: mode must be 800 or 720"; exit 1 ;;
esac
F=$D/cam_$(date +%Y%m%d_%H%M%S)_${MODE}.mkv; echo "$F" > /tmp/cam_rec.file

PIPE="v4l2src device=$DEV do-timestamp=true ! image/jpeg,width=$W,height=$H,framerate=30/1 ! jpegparse ! queue max-size-buffers=60 leaky=downstream ! matroskamux ! filesink location=$F sync=false"

if [ -n "$TEST" ]; then
  taskset -c 3 timeout -s INT 6 gst-launch-1.0 -e $PIPE > $LOG 2>&1
  FR=$(gst-discoverer-1.0 -v "$F" 2>/dev/null | grep -m1 -i "duration" )
  echo "cam test: $F $(du -h "$F" | cut -f1)  $FR"
  command -v ffprobe >/dev/null && ffprobe -v error -count_frames -select_streams v:0 \
    -show_entries stream=nb_read_frames -of csv=p=0 "$F" | sed 's/^/frames: /'
  rm -f /tmp/cam_rec.file; exit 0
fi

if [ "$N" -gt 0 ] 2>/dev/null; then
  nohup taskset -c 3 timeout -s INT $N gst-launch-1.0 -e $PIPE > $LOG 2>&1 &
else
  nohup taskset -c 3 gst-launch-1.0 -e $PIPE > $LOG 2>&1 &
fi
echo $! > $PIDF
sleep 1.5
if running; then echo "cam recording ${W}x${H}@30 -> $F  ($([ "$N" -gt 0 ] && echo "$N s" || echo "until stop"); stop: cam.sh stop)"
else echo "cam: failed to start, see $LOG"; tail -5 $LOG; rm -f $PIDF; exit 1; fi
