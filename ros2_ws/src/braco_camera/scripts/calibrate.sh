#!/usr/bin/env bash
# calibrate - the camera's intrinsic calibration with a chessboard (camera_calibration, PC image only).
#
# SIZE: the board's inner corners (default 7x7, a chess board); SQUARE: its square in metres (default 0.025).
# The calibrator reads raw images, so /camera/image_raw/compressed is decoded to /camera/image_raw first.
# Its SAVE writes /tmp/calibrationdata.tar.gz in this container; on exit, that and its ost.yaml go to OUT_DIR.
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

# The calibrator copies the QoS of the image's publisher: start it after republish
for _ in $(seq 20); do
  ros2 topic info /camera/image_raw 2>/dev/null | grep -q 'Publisher count: [1-9]' && break
  sleep 0.5
done

ros2 run camera_calibration cameracalibrator --size "$size" --square "$square" --no-service-check \
  --ros-args -r image:=/camera/image_raw

if [ -f "$saved" ]; then
  mkdir -p "$out"
  cp "$saved" "$out/"
  tar -xzf "$saved" -C "$out" ost.yaml
  echo "calibrate: $out/ost.yaml (images in $out/$(basename "$saved"))"
else
  echo "calibrate: nothing saved (CALIBRATE, then SAVE, before closing the window)"
fi
