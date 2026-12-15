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
Find the chessboard with the wrist camera: the 4 corner squares of chessboard.yaml, in base_link.

  ros2 run braco_mission locate_board.py                  # from where the arm stands
  ros2 run braco_mission locate_board.py --move           # first over the board, to look at it
  ros2 run braco_mission locate_board.py --move --write   # and put the result in chessboard.yaml

The board must be empty: the 7x7 inner corners of its squares are found in the image
(cv2.findChessboardCornersSB), its pose in the camera from them and /camera/camera_info
(cv2.solvePnP, the measured intrinsics of braco_camera's camera.yaml), then in base_link from the
camera_optical_frame transform of the image's time (the arm model and its joint states). FRAMES
images are taken; the median of each corner square's centre is the result. The arm must stand
still while they are taken.

The squares are named from base_link, as chessboard.yaml has them: rank 8 is the row nearest the
arm, file a on its right (-y). The board's surface is the plane of the printed squares, so z is
where the real tcp touches it: the camera plate is in the model, unlike when the corners were read
by hand (2026-12-11), so --write also sets ghost_lift_m to CAMERA_LIFT_M and offset_m to 0.

How good it is depends on the intrinsics (about 2 px, camera.yaml) and on where the model puts the
camera on the wrist (from the drawings, no hand-eye calibration yet): it prints the difference to
the corners in the file, to check before --write.

--move takes the tcp, pointing down, VIEW_HEIGHT_M above the centre of the board in the file,
then waits SETTLE_S: the camera then sees the whole board (65 deg wide, 41.5 mm off the tool's
axis). The arm moves: on the real arm follow docs/guides/safety.md section 9. Needs the
move_to_pose node (move_to_pose.launch.py) and the camera node.
"""

import argparse
import os
import re
import statistics
import sys
import time

INNER = 7               # inner corners per side of an 8x8 board
FRAMES = 10             # images measured; the median of each corner is kept
VIEW_HEIGHT_M = 0.12    # --move: the tcp this far above the board's centre (the camera ~0.24 m)
VIEW_VELOCITY = 0.3     # --move: velocity_scaling of the move over the board
SETTLE_S = 1.5          # --move: wait for the arm to stand still before the images
# --write: the --ghost low point this far above the grasp height. The corners read by hand were
# 16.3 mm under the real tip (no camera plate) and GHOST_LIFT_M (18 mm) made up for it; found by
# the camera they are where the real tip touches, so 2 mm keeps the tip where it went (2026-12-15).
CAMERA_LIFT_M = 0.002
TIMEOUT_S = 15.0


def object_points(square_m, inner=INNER):
    """Return the inner corners in the board's plane, row by row: (i * s, j * s, 0), i fastest."""
    import numpy as np
    grid = np.zeros((inner * inner, 3), np.float64)
    grid[:, :2] = np.mgrid[0:inner, 0:inner].T.reshape(-1, 2) * square_m
    return grid


def corner_centres(square_m, inner=INNER):
    """Return the 4 corner squares' centres in the board's plane (the inner corners' frame)."""
    lo, hi = -0.5 * square_m, (inner - 0.5) * square_m
    return [(lo, lo, 0.0), (hi, lo, 0.0), (lo, hi, 0.0), (hi, hi, 0.0)]


def name_corners(points):
    """
    Name 4 corner square centres in base_link: {'a1': p, 'h1': p, 'a8': p, 'h8': p}.

    Rank 8 is the pair nearer the arm (smaller x), file a the one at smaller y in each pair: as
    chessboard.yaml (arm_plays: black). The board's grid has no front: this sets it.
    """
    pts = sorted((list(p) for p in points), key=lambda p: p[0])
    near, far = sorted(pts[:2], key=lambda p: p[1]), sorted(pts[2:], key=lambda p: p[1])
    return {'a8': near[0], 'h8': near[1], 'a1': far[0], 'h1': far[1]}


def board_in_base(corners_px, camera_matrix, distortion, base_from_camera, square_m):
    """
    Return the 4 corner squares' centres in base_link, from one image's inner corners.

    corners_px: the INNER x INNER corners as cv2 finds them; base_from_camera: the 4x4 transform
    of camera_optical_frame in base_link at the image's time.
    """
    import cv2
    import numpy as np
    ok, rvec, tvec = cv2.solvePnP(object_points(square_m), np.asarray(corners_px, np.float64),
                                  np.asarray(camera_matrix, np.float64),
                                  np.asarray(distortion, np.float64))
    if not ok:
        return None
    rot, _ = cv2.Rodrigues(rvec)
    base = np.asarray(base_from_camera, np.float64)
    out = []
    for c in corner_centres(square_m):
        in_camera = rot @ np.asarray(c) + tvec.reshape(3)
        out.append((base[:3, :3] @ in_camera + base[:3, 3]).tolist())
    return name_corners(out)


def median_corners(readings):
    """Return the per-coordinate median of several name_corners() results."""
    return {k: [statistics.median(r[k][i] for r in readings) for i in range(3)]
            for k in readings[0]}


def write_board(text, corners, lift_m=CAMERA_LIFT_M):
    """
    Return chessboard.yaml's text with the corners, ghost_lift_m and a zero offset_m.

    Only those lines change; the comments stay. ValueError if a corner line is missing.
    """
    block = re.search(r'(?m)^corners:\n(  .*\n)+', text)   # the corners' own lines only
    if block is None:
        raise ValueError('corners: not a block of its own in the file')
    lines = block.group(0)
    for name, p in corners.items():
        line = '  %s: [%.4f, %.4f, %.4f]' % (name, p[0], p[1], p[2])
        lines, n = re.subn(r'(?m)^  %s: \[[^\]]*\]' % name, line, lines)
        if n != 1:
            raise ValueError('corners.%s: not one line of its own in the file' % name)
    text = text[:block.start()] + lines + text[block.end():]
    text, n = re.subn(r'(?m)^offset_m: \[[^\]]*\]', 'offset_m: [0.0, 0.0, 0.0]', text)
    if n != 1:
        raise ValueError('offset_m: not one line of its own in the file')
    lift = 'ghost_lift_m: %.4f' % lift_m
    text, n = re.subn(r'(?m)^ghost_lift_m: .*$', lift, text)
    if n == 0:
        text = text.rstrip('\n') + '\n\n' + lift + '\n'
    return text


def transform_matrix(t):
    """Return the 4x4 matrix of a geometry_msgs Transform."""
    import numpy as np
    q, p = t.rotation, t.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), p.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), p.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), p.z],
        [0.0, 0.0, 0.0, 1.0]])


def move_over(node, board, chess_move):
    """Take the tcp, pointing down, VIEW_HEIGHT_M over the board's centre; '' when there."""
    import rclpy
    from braco_interfaces.action import MoveToPose
    from rclpy.action import ActionClient

    client = ActionClient(node, MoveToPose, 'move_to_pose')
    if not client.wait_for_server(timeout_sec=10.0):
        return 'no /move_to_pose: is braco_mission move_to_pose.launch.py running?'
    c = board['corners']
    centre = [sum(c[k][i] for k in c) / 4 for i in range(3)]
    goal = MoveToPose.Goal()
    goal.target.header.frame_id = board['frame']
    p = goal.target.pose
    p.position.x, p.position.y, p.position.z = centre[0], centre[1], centre[2] + VIEW_HEIGHT_M
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = board['orientation']
    goal.velocity_scaling = VIEW_VELOCITY
    result = chess_move.call(node, client, goal, 'over the board')
    if result is None:
        return 'goal refused'
    if not result.success and not result.message.startswith('outside the tolerance'):
        return result.message
    end = time.monotonic() + SETTLE_S
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return ''


def measure(node, frame, square_m, frames=FRAMES):
    """Return (readings, why): name_corners() of each image where the board was found."""
    import cv2
    import numpy as np
    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from tf2_ros import Buffer, TransformListener

    tf = Buffer()
    TransformListener(tf, node)
    info, images = [], []
    node.create_subscription(CameraInfo, 'camera/camera_info', info.append, 10)
    node.create_subscription(CompressedImage, 'camera/image_raw/compressed', images.append,
                             qos_profile_sensor_data)
    readings, seen, end = [], 0, time.monotonic() + TIMEOUT_S
    while len(readings) < frames and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if not info or not images:
            continue
        image = images.pop(0)
        images.clear()
        seen += 1
        gray = cv2.imdecode(np.frombuffer(bytes(image.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        found, corners = cv2.findChessboardCornersSB(gray, (INNER, INNER))
        if not found:
            continue
        try:
            t = tf.lookup_transform(frame, image.header.frame_id,
                                    Time.from_msg(image.header.stamp),
                                    timeout=Duration(seconds=1.0))
        except Exception as e:   # noqa: BLE001: tf2 raises several kinds
            return readings, 'no %s -> %s transform: %s' % (frame, image.header.frame_id, e)
        k, d = info[-1].k, info[-1].d
        reading = board_in_base(corners.reshape(-1, 2), np.reshape(k, (3, 3)), list(d),
                                transform_matrix(t.transform), square_m)
        if reading is not None:
            readings.append(reading)
    if not info:
        return readings, 'no /camera/camera_info: is the camera node running?'
    if not seen:
        return readings, 'no image on /camera/image_raw/compressed: is the camera plugged in?'
    if not readings:
        return readings, 'the board was not found in %d images: empty board, all in view?' % seen
    return readings, ''


def main():
    """Parse the command line, measure the board, print it; write it with --write."""
    import yaml
    from rclpy.utilities import remove_ros_args

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import chess_move

    parser = argparse.ArgumentParser(prog='locate_board', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--board', help='chessboard.yaml (default: the installed one)')
    parser.add_argument('--move', action='store_true', help='first take the arm over the board')
    parser.add_argument('--yes', action='store_true', help='--move without asking')
    parser.add_argument('--write', action='store_true',
                        help='put the corners (and ghost_lift_m, offset_m 0) in the file')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    path = args.board or chess_move.default_board()
    path = os.path.realpath(path)   # --symlink-install: the source file
    with open(path) as f:
        text = f.read()
    try:
        board = chess_move.parse_board(yaml.safe_load(text))
    except ValueError as e:
        print('%s: %s' % (path, e))
        return 2
    square_m = float(yaml.safe_load(text).get('square_size_m', 0.025))

    import rclpy
    rclpy.init()
    node = rclpy.create_node('locate_board')
    try:
        if args.move:
            if not args.yes and input('Move the arm over the board? [y/N] ').strip() != 'y':
                print('nothing moved')
                return 1
            why = move_over(node, board, chess_move)
            if why:
                print('over the board: %s' % why)
                return 1
        readings, why = measure(node, board['frame'], square_m)
        if why:
            print(why)
            return 1
        found = median_corners(readings)
        print('board found in %d images (%s, median):' % (len(readings), board['frame']))
        for name in chess_move.CORNERS:
            p, old = found[name], chess_move.square_centre(board, name)   # offset_m in
            spread = max(max(abs(r[name][i] - p[i]) for r in readings) for i in range(3))
            print('  %s: [%.4f, %.4f, %.4f]   file %+.1f %+.1f %+.1f mm   spread %.1f mm'
                  % (name, *p, *((p[i] - old[i]) * 1000 for i in range(3)), spread * 1000))
        if args.write:
            with open(path, 'w') as f:
                f.write(write_board(text, found))
            print('written to %s (ghost_lift_m %.3f, offset_m 0)' % (path, CAMERA_LIFT_M))
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
