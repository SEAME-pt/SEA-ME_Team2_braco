#!/usr/bin/env bash
# calibrate - the camera's intrinsic calibration with a chessboard (camera_calibration, PC image only).
#
# SIZE: the board's inner corners (default 7x7, a chess board); SQUARE: its square in metres (default 0.025).
# The calibrator reads raw images, so /camera/image_raw/compressed is decoded to /camera/image_raw first.
# Esc or q in its window ends it (closing the window does not). Its SAVE writes /tmp/calibrationdata.tar.gz in
# this container; on exit, that and its ost.yaml go to OUT_DIR.
set -euo pipefail

size=${SIZE:-7x7}
square=${SQUARE:-0.025}
out=${OUT_DIR:-/ws/log/camera_calibration}
saved=/tmp/calibrationdata.tar.gz

ros2 pkg prefix camera_calibration >/dev/null 2>&1 || {
  echo "calibrate: camera_calibration is not installed (PC image)" >&2; exit 1; }

rm -f "$saved"
ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw \
  -r in:=/camera/image_raw -r out:=/camera/image_raw &
republish=$!
trap 'kill "$republish" 2>/dev/null || true' EXIT

# cameracalibrator 7.1.7 on Lyrical, two fixes:
# - it copies the image publisher's QoS before discovering it: system default, which gets a 921 KB frame
#   every few seconds. It gets republish's QoS (this also skips its logger.warn(), gone from rclpy).
# - SAVE calls ndarray.tostring(), gone from NumPy 2: its cv2.imencode() returns arrays that have it.
python3 -c '
import sys
import cv2
import numpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from camera_calibration import camera_calibrator, mono_calibrator
camera_calibrator.CalibrationNode.get_topic_qos = lambda self, topic: QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
class Png(numpy.ndarray):
    tostring = numpy.ndarray.tobytes
class Cv2:
    def __getattr__(self, name):
        return getattr(cv2, name)
    def imencode(self, *args):
        ok, buf = cv2.imencode(*args)
        return ok, buf.view(Png)
mono_calibrator.cv2 = Cv2()
from camera_calibration.nodes.cameracalibrator import main
sys.argv[0] = "cameracalibrator"   # it parses argv[0] too: "-c" would be its --camera_name
sys.exit(main())
' --size "$size" --square "$square" --no-service-check --ros-args -r image:=/camera/image_raw \
  || true   # Ctrl-C exits non-zero: what was saved still counts

if [ -f "$saved" ]; then
  mkdir -p "$out"
  cp "$saved" "$out/"
  tar -xzf "$saved" -C "$out" ost.yaml
  echo "calibrate: $out/ost.yaml (images in $out/$(basename "$saved"))"
else
  echo "calibrate: nothing saved (CALIBRATE, then SAVE, before Esc)"
fi
