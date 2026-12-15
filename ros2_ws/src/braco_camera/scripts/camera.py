#!/usr/bin/env python3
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
camera - the eye-in-hand USB camera of the arm as JPEG frames on ROS 2.

The only process that opens the camera device: everybody else (the web page,
later the vision nodes) subscribes to the topic.

    pub  /camera/image_raw/compressed   sensor_msgs/CompressedImage (format "jpeg")
    pub  /camera/camera_info            sensor_msgs/CameraInfo, same header as each image

The camera is asked for MJPG, so its frames are published as they come, without
decoding them; a camera that only gives raw frames is encoded here. Without the
camera (unplugged, wrong device) the node keeps running and tries again every
reopen_s seconds, so the rest of the system never depends on it.

camera_info comes from camera_info_url (a camera_calibration YAML) when it matches
the image size, else from hfov_deg as a pinhole camera without distortion, like
Gazebo's wrist camera.
"""

import math
import os
import threading
import time
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
import yaml

TOPIC = '/camera/image_raw/compressed'
INFO_TOPIC = '/camera/camera_info'
JPEG_START = b'\xff\xd8'
CALIBRATION_URL = 'package://braco_camera/config/camera.yaml'   # the measured one


def to_jpeg(frame, quality=80):
    """Return the JPEG bytes of a frame: the camera's own, or encoded here."""
    if frame.ndim == 1 or frame.shape[0] == 1:   # a raw MJPG buffer
        data = frame.tobytes()
        return data if data.startswith(JPEG_START) else None
    ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return buf.tobytes() if ok else None


def frame_period(fps):
    """Return the seconds between frames, at least 1 fps."""
    return 1.0 / max(1.0, float(fps))


def default_intrinsics(width, height, hfov_deg):
    """Return a pinhole camera without distortion, centred, with square pixels."""
    f = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    cx, cy = width / 2.0, height / 2.0
    return {'width': width, 'height': height, 'distortion_model': 'plumb_bob',
            'd': [0.0] * 5,
            'k': [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0],
            'r': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            'p': [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]}


def url_path(url):
    """Return the file of a package://, file:// URL or path; KeyError for an unknown package."""
    if url.startswith('package://'):
        package, _, relative = url[len('package://'):].partition('/')
        return os.path.join(get_package_share_directory(package), relative)
    return urlparse(url).path if url.startswith('file://') else url


def load_calibration(url):
    """
    Return the calibration in a camera_calibration YAML (package://, file:// URL or path), or None.

    None if url is empty. Raises OSError, yaml.YAMLError, KeyError, TypeError or ValueError
    on a bad file.
    """
    if not url:
        return None
    with open(url_path(url), encoding='utf-8') as f:
        c = yaml.safe_load(f)
    calib = {'width': int(c['image_width']), 'height': int(c['image_height']),
             'distortion_model': str(c['distortion_model']),
             'd': [float(v) for v in c['distortion_coefficients']['data']],
             'k': [float(v) for v in c['camera_matrix']['data']],
             'r': [float(v) for v in c['rectification_matrix']['data']],
             'p': [float(v) for v in c['projection_matrix']['data']]}
    for key, size in (('k', 9), ('r', 9), ('p', 12)):
        if len(calib[key]) != size:
            raise ValueError('{} has {} values, not {}'.format(key, len(calib[key]), size))
    return calib


def camera_info(width, height, hfov_deg, calib=None):
    """Return the CameraInfo of a width x height image: calib if of that size, else defaults."""
    if calib is None or (calib['width'], calib['height']) != (width, height):
        calib = default_intrinsics(width, height, hfov_deg)
    msg = CameraInfo()
    msg.width = width
    msg.height = height
    msg.distortion_model = calib['distortion_model']
    msg.d = calib['d']
    msg.k = calib['k']
    msg.r = calib['r']
    msg.p = calib['p']
    return msg


class Camera(Node):
    """Read the camera in a thread and publish every frame."""

    def __init__(self):
        super().__init__('camera')
        self.device = self.declare_parameter('device', '/dev/video0').value
        self.width = self.declare_parameter('width', 640).value
        self.height = self.declare_parameter('height', 480).value
        self.fps = self.declare_parameter('fps', 15.0).value
        self.quality = self.declare_parameter('jpeg_quality', 80).value
        self.frame_id = self.declare_parameter('frame_id', 'camera_optical_frame').value
        self.reopen_s = self.declare_parameter('reopen_s', 2.0).value
        self.hfov_deg = self.declare_parameter('hfov_deg', 65.5).value
        url = self.declare_parameter('camera_info_url', CALIBRATION_URL).value
        try:
            self.calib = load_calibration(url)
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as e:
            self.get_logger().warning(
                'calibration {} not loaded ({}): default intrinsics'.format(url, e))
            self.calib = None
        self.info = None
        self.pub = self.create_publisher(CompressedImage, TOPIC, qos_profile_sensor_data)
        # Reliable, like Gazebo's bridge: matches reliable and best-effort subscribers
        self.info_pub = self.create_publisher(CameraInfo, INFO_TOPIC, 10)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # the newest frame, not a queue of old ones
        if int(cap.get(cv2.CAP_PROP_FOURCC)) == cv2.VideoWriter_fourcc(*'MJPG'):
            cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)  # hand over the camera's own JPEG
        return cap

    def _run(self):
        cap = None
        warned = False
        period = frame_period(self.fps)
        while not self._stop.is_set() and rclpy.ok():
            if cap is None:
                cap = self._open()
                if cap is None:
                    if not warned:
                        self.get_logger().warning(
                            'no camera at {}, trying again every {:g} s'.format(
                                self.device, self.reopen_s))
                        warned = True
                    self._stop.wait(self.reopen_s)
                    continue
                warned = False
                # The size the camera gave, which may not be the one asked for
                width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.width
                height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.height
                self.get_logger().info('camera {} open: {}x{} at {:g} fps'.format(
                    self.device, width, height, self.fps))
                if self.calib and (self.calib['width'], self.calib['height']) != (width, height):
                    self.get_logger().warning(
                        'calibration is {}x{}, image {}x{}: default intrinsics'.format(
                            self.calib['width'], self.calib['height'], width, height))
                self.info = camera_info(width, height, self.hfov_deg, self.calib)
            started = time.monotonic()
            ok, frame = cap.read()
            data = to_jpeg(frame, self.quality) if ok and frame is not None else None
            if data is None:
                self.get_logger().warning('camera {} stopped giving frames'.format(self.device))
                cap.release()
                cap = None
                self._stop.wait(self.reopen_s)
                continue
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.format = 'jpeg'
            msg.data = data
            self.pub.publish(msg)
            self.info.header = msg.header   # same stamp and frame: subscribers pair them
            self.info_pub.publish(self.info)
            # cap.read() already waits for the camera; this only caps a faster one
            self._stop.wait(max(0.0, period - (time.monotonic() - started)))
        if cap is not None:
            cap.release()

    def close(self):
        """Stop the reading thread and release the camera."""
        self._stop.set()
        self._thread.join(timeout=2.0)


def main():
    """Run the camera node until Ctrl-C."""
    rclpy.init()
    node = Camera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
