# braco_camera

`camera`: the eye-in-hand USB camera of the arm on ROS 2. It is the only process that opens the camera; the web
page (and later the vision nodes) subscribe to its topic.

| | Name |
|---|---|
| pub | `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`, `format: jpeg`, sensor-data QoS) |
| pub | `/camera/camera_info` (`sensor_msgs/CameraInfo`, reliable), same header as each image |

The camera is asked for MJPG, so its JPEG frames are published as they come, without decoding them (cheap on the
Nano); a camera that only gives raw frames is encoded here. Without the camera (unplugged, wrong device) the node
keeps running and tries again every `reopen_s`: the arm never depends on it.

| Parameter | Default | |
|---|---|---|
| `device` | `/dev/video0` | the launch sets it from `camera:=` (`CAMERA_DEVICE` in `docker/.env`) |
| `width` / `height` | `640` / `480` | asked of the camera, which may pick the closest it has |
| `fps` | `15.0` | the most it publishes |
| `jpeg_quality` | `80` | only for cameras without MJPG |
| `frame_id` | `camera_optical_frame` | the image's frame (z forward, x right, y down; REP-103), as in the model |
| `reopen_s` | `2.0` | retry period without a camera |
| `hfov_deg` | `65.5` | horizontal field of view for the default intrinsics (other image sizes); measured, as the Gazebo camera |
| `camera_info_url` | `package://braco_camera/config/camera.yaml` | `camera_calibration` YAML (`package://`, `file://` or a path); empty, unreadable or of another image size: default intrinsics |

`camera_info`'s size is the one the camera gave, not the one asked for. The default intrinsics are a pinhole camera
without distortion: `f = (width / 2) / tan(hfov_deg / 2)`, centre in the middle of the image.

Starts with the whole system (`make up`); by hand: `ros2 run braco_camera camera --ros-args -p device:=/dev/video0`.
In the `real` container the host's `/dev` is mounted at `/run/hostdev`, so the camera can be plugged in after
the container started ([docker/compose.yml](../../../docker/compose.yml)).

**View it** (PC): `make camera-gui` opens RViz with the image, the arm model and the camera frames on the real arm's
domain; `make camera-gui SIM=1` on the running simulation. The Camera display draws the model over the image, a
check of `camera_link`. View only: no RViz tool that publishes.

**Calibrate it** (PC, real camera): `make camera-calibrate` opens `camera_calibration`'s calibrator on the real arm's
domain, for a chess board (7×7 inner corners, 0.025 m squares; `SIZE=`, `SQUARE=` for another board). Move the board
until the bars are green, then CALIBRATE and SAVE; Esc in the window ends it and copies `ost.yaml` to
`ros2_ws/log/camera_calibration/`. Calibrate at the published size (`width` × `height`). The measured calibration, its
conditions and accuracy: [config/camera.yaml](config/camera.yaml).

| File | |
|---|---|
| `scripts/camera.py` | the node |
| `scripts/calibrate.sh` | `make camera-calibrate` (PC only) |
| `config/camera.yaml` | the measured calibration (`camera_info_url`) |
| `rviz/camera.rviz` | the RViz view of `make camera-gui` |
| `test/test_camera.py` | frames and `camera_info`, without a camera or ROS graph |
| `test/test_rviz.py` | the view's QoS, description source and tools |

**Test:** `make test`, or `colcon test --packages-select braco_camera` in `make shell`.
