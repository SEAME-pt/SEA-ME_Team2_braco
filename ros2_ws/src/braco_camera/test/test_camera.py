# Copyright 2026 SEA:ME Team 2
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The camera node's frame handling and camera_info, without a camera or a ROS graph.

scripts/camera.py is installed as a program, not a Python package, so it is
loaded from its path. Importing it does not start ROS: only main() does.
"""

import importlib.util
import math
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_SCRIPT = _PACKAGE / 'scripts' / 'camera.py'
# The measured calibration and the real arm's camera parameters
SHIPPED = _PACKAGE / 'config' / 'camera.yaml'
BRINGUP = _PACKAGE.parent / 'braco_bringup' / 'config' / 'braco.yaml'
_spec = importlib.util.spec_from_file_location('camera', _SCRIPT)
camera = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(camera)

MJPG = b'\xff\xd8' + bytes(range(64)) + b'\xff\xd9'


def test_mjpg_buffer_passes_through():
    """A 1-D MJPG buffer from the camera is published as it is."""
    frame = np.frombuffer(MJPG, dtype=np.uint8)
    assert camera.to_jpeg(frame) == MJPG


def test_mjpg_single_row_passes_through():
    """Some V4L2 backends give the MJPG buffer as a 1xN array."""
    frame = np.frombuffer(MJPG, dtype=np.uint8).reshape(1, -1)
    assert camera.to_jpeg(frame) == MJPG


def test_buffer_that_is_not_jpeg_is_rejected():
    """A corrupt buffer is dropped, so the node reopens the camera."""
    frame = np.zeros(64, dtype=np.uint8)
    assert camera.to_jpeg(frame) is None


def test_raw_frame_is_encoded():
    """A camera without MJPG gives BGR frames: they are encoded here."""
    frame = np.full((48, 64, 3), (0, 128, 255), dtype=np.uint8)
    data = camera.to_jpeg(frame, quality=90)
    assert data.startswith(camera.JPEG_START)
    decoded = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (48, 64, 3)


@pytest.mark.parametrize('fps', [0, -5, 0.5, 1])
def test_frame_period_is_at_most_one_second(fps):
    """A missing or nonsense fps never stalls the loop for more than 1 s."""
    assert camera.frame_period(fps) == 1.0


def test_frame_period():
    """At 10 fps a frame every 0.1 s."""
    assert camera.frame_period(10) == pytest.approx(0.1)


# camera_calibration's YAML, 320x240
CALIBRATION = """\
image_width: 320
image_height: 240
camera_name: braco
camera_matrix: {rows: 3, cols: 3, data: [300.0, 0.0, 161.0, 0.0, 301.0, 119.0, 0.0, 0.0, 1.0]}
distortion_model: plumb_bob
distortion_coefficients: {rows: 1, cols: 5, data: [0.1, -0.2, 0.0, 0.0, 0.0]}
rectification_matrix: {rows: 3, cols: 3, data: [1, 0, 0, 0, 1, 0, 0, 0, 1]}
projection_matrix: {rows: 3, cols: 4, data: [299.0, 0, 160.0, 0, 0, 300.0, 120.0, 0, 0, 0, 1, 0]}
"""


@pytest.fixture
def calibration_file(tmp_path):
    path = tmp_path / 'camera.yaml'
    path.write_text(CALIBRATION)
    return path


def test_default_intrinsics_640x480_at_60_deg():
    """Pinhole like Gazebo's: f = (w/2) / tan(hfov/2), centre in the middle, no distortion."""
    info = camera.camera_info(640, 480, 60.0)
    f = 320.0 / math.tan(math.radians(30.0))
    assert (info.width, info.height) == (640, 480)
    assert list(info.k) == pytest.approx([f, 0, 320, 0, f, 240, 0, 0, 1])
    assert list(info.p) == pytest.approx([f, 0, 320, 0, 0, f, 240, 0, 0, 0, 1, 0])
    assert list(info.r) == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert info.distortion_model == 'plumb_bob' and list(info.d) == [0.0] * 5


def test_default_intrinsics_follow_the_image_size():
    """A camera that gives another size gets intrinsics of that size."""
    info = camera.camera_info(320, 240, 90.0)
    assert list(info.k) == pytest.approx([160, 0, 160, 0, 160, 120, 0, 0, 1])


@pytest.mark.parametrize('url', ['{}', 'file://{}'])
def test_calibration_is_loaded(calibration_file, url):
    """A path or a file:// URL; used for images of its size."""
    calib = camera.load_calibration(url.format(calibration_file))
    info = camera.camera_info(320, 240, 60.0, calib)
    assert list(info.k) == [300.0, 0.0, 161.0, 0.0, 301.0, 119.0, 0.0, 0.0, 1.0]
    assert list(info.d) == [0.1, -0.2, 0.0, 0.0, 0.0]
    assert list(info.p)[:3] == [299.0, 0.0, 160.0]


def test_calibration_from_package_url(calibration_file, monkeypatch):
    """package://<package>/<path> is a file in the package's share directory."""
    monkeypatch.setattr(camera, 'get_package_share_directory',
                        lambda package: str(calibration_file.parent / package))
    (calibration_file.parent / 'pkg' / 'config').mkdir(parents=True)
    calibration_file.rename(calibration_file.parent / 'pkg' / 'config' / 'camera.yaml')
    calib = camera.load_calibration('package://pkg/config/camera.yaml')
    assert (calib['width'], calib['height']) == (320, 240)


def test_calibration_of_unknown_package():
    """Refused like a bad file, so the node keeps the default intrinsics."""
    with pytest.raises(KeyError):
        camera.load_calibration('package://no_such_package_braco/camera.yaml')


def test_calibration_of_another_size_is_not_used(calibration_file):
    """Intrinsics only fit the size they were measured at: defaults instead."""
    calib = camera.load_calibration(str(calibration_file))
    info = camera.camera_info(640, 480, 60.0, calib)
    assert list(info.k) == list(camera.camera_info(640, 480, 60.0).k)


def test_no_calibration_url():
    assert camera.load_calibration('') is None


def test_missing_calibration_file(tmp_path):
    with pytest.raises(OSError):
        camera.load_calibration(str(tmp_path / 'none.yaml'))


@pytest.mark.parametrize('text, error', [
    ('image_width: 320\n', KeyError),
    (CALIBRATION.replace('data: [1, 0, 0, 0, 1, 0, 0, 0, 1]', 'data: [1, 0]'), ValueError),
])
def test_bad_calibration_file(tmp_path, text, error):
    """A file with a missing key or a wrong matrix size is refused."""
    path = tmp_path / 'bad.yaml'
    path.write_text(text)
    with pytest.raises(error):
        camera.load_calibration(str(path))


@pytest.fixture
def real_camera():
    with open(BRINGUP, encoding='utf-8') as f:
        return yaml.safe_load(f)['camera']['ros__parameters']


def test_shipped_calibration_is_used(real_camera):
    """The real arm loads config/camera.yaml, of the size it asks for: never the defaults."""
    assert real_camera['camera_info_url'] == 'package://braco_camera/config/camera.yaml'
    calib = camera.load_calibration(str(SHIPPED))
    assert (calib['width'], calib['height']) == (real_camera['width'], real_camera['height'])


def test_shipped_calibration_is_plausible():
    """A pinhole camera: positive, near-square focal lengths, centre inside the image."""
    calib = camera.load_calibration(str(SHIPPED))
    fx, _, cx, _, fy, cy = calib['k'][:6]
    assert fx > 0 and fy > 0 and fx / fy == pytest.approx(1.0, abs=0.05)
    assert 0 < cx < calib['width'] and 0 < cy < calib['height']


def test_default_fov_is_the_measured_one(real_camera):
    """hfov_deg (images of another size) is the calibration's: 2 atan(w / 2 fx)."""
    calib = camera.load_calibration(str(SHIPPED))
    hfov = math.degrees(2.0 * math.atan(calib['width'] / (2.0 * calib['k'][0])))
    assert real_camera['hfov_deg'] == pytest.approx(hfov, abs=0.1)


def test_logs_with_warning_not_warn():
    """No warn(): rclpy's logger lacks it on Lyrical, and the capture thread died on it."""
    assert '.warn(' not in _SCRIPT.read_text()
