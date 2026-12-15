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

"""locate_board.py on a synthetic camera: the board's pose, names and file; no ROS graph."""

import importlib.util
import os

import cv2
import numpy as np
import pytest
import yaml

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARD = os.path.join(PACKAGE, 'config', 'chessboard.yaml')


def _load(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(PACKAGE, 'scripts', name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


locate_board = _load('locate_board')
chess_move = _load('chess_move')

SQUARE = 0.025
# braco_camera's measured intrinsics (camera.yaml)
K = np.array([[497.62935, 0.0, 326.51424], [0.0, 500.00409, 234.62007], [0.0, 0.0, 1.0]])
D = np.array([0.200287, -0.219521, -0.000120, 0.000517, 0.0])
# The board as chessboard.yaml has it: rank 8 near the arm (small x), file a at -y, z -0.048
TRUTH = {'a1': [0.28, -0.09, -0.048], 'h1': [0.28, 0.085, -0.048],
         'a8': [0.105, -0.09, -0.048], 'h8': [0.105, 0.085, -0.048]}


def camera_over(x, y, z):
    """Return base_from_camera: the optical frame at (x, y, z) looking straight down (-z)."""
    m = np.eye(4)
    m[:3, :3] = [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]   # optical z = base -z
    m[:3, 3] = [x, y, z]
    return m


def inner_corners_in_base(order):
    """Return the 7x7 inner corners in base_link, in the order the detector would give them."""
    a1, h1, a8 = (np.array(TRUTH[k]) for k in ('a1', 'h1', 'a8'))
    along_file, along_rank = (h1 - a1) / 7, (a8 - a1) / 7   # one square
    origin = a1 + 0.5 * along_file + 0.5 * along_rank        # the inner corner next to a1
    grid = [[origin + i * along_file + j * along_rank for i in range(7)] for j in range(7)]
    if order == 'from_h8':   # the detector's first corner may be at any end of the grid
        grid = [row[::-1] for row in grid[::-1]]
    elif order == 'turned':
        grid = [list(col) for col in zip(*grid)]
    return np.array([p for row in grid for p in row])


def project(points_base, base_from_camera):
    camera_from_base = np.linalg.inv(base_from_camera)
    in_camera = (camera_from_base[:3, :3] @ points_base.T).T + camera_from_base[:3, 3]
    px, _ = cv2.projectPoints(in_camera, np.zeros(3), np.zeros(3), K, D)
    return px.reshape(-1, 2)


@pytest.mark.parametrize('order', ['from_a1', 'from_h8', 'turned'])
def test_the_corner_squares_come_back_from_the_image(order):
    camera = camera_over(0.2, 0.0, 0.2)
    px = project(inner_corners_in_base(order), camera)
    assert (px >= 0).all() and (px[:, 0] < 640).all() and (px[:, 1] < 480).all()   # all in view
    found = locate_board.board_in_base(px, K, D, camera, SQUARE)
    for name, p in TRUTH.items():
        assert np.allclose(found[name], p, atol=1e-4), name   # 0.1 mm


def test_a_pixel_of_noise_moves_a_corner_under_a_millimetre():
    camera = camera_over(0.19, 0.01, 0.2)
    rng = np.random.default_rng(0)
    px = project(inner_corners_in_base('from_a1'), camera) + rng.normal(0, 1.0, (49, 2))
    found = locate_board.board_in_base(px, K, D, camera, SQUARE)
    for name, p in TRUTH.items():
        assert np.allclose(found[name], p, atol=1e-3), name


def test_names_follow_chessboard_yaml():
    # rank 8 nearest the arm (smaller x), file a at smaller y
    named = locate_board.name_corners([TRUTH['h8'], TRUTH['a1'], TRUTH['h1'], TRUTH['a8']])
    assert named == TRUTH


def test_the_median_of_readings():
    readings = [{k: [v + d for v in p] for k, p in TRUTH.items()} for d in (0.0, 0.002, -0.001)]
    assert locate_board.median_corners(readings) == {k: pytest.approx(p) for k, p in TRUTH.items()}


def test_write_changes_the_corners_lift_and_offset_only():
    with open(BOARD) as f:
        text = f.read()
    corners = {k: [v + 0.001 for v in p] for k, p in TRUTH.items()}
    out = locate_board.write_board(text, corners)
    data, before = yaml.safe_load(out), yaml.safe_load(text)
    assert data['corners'] == {k: pytest.approx(p, abs=1e-4) for k, p in corners.items()}
    assert data['offset_m'] == [0.0, 0.0, 0.0]
    assert data['ghost_lift_m'] == pytest.approx(locate_board.CAMERA_LIFT_M)
    for key in set(before) - {'corners', 'offset_m', 'ghost_lift_m'}:
        assert data[key] == before[key], key
    assert out.count('\n#') == text.count('\n#')   # the comments stay
    board = chess_move.parse_board(data)
    assert chess_move.ghost_lift(board) == pytest.approx(locate_board.CAMERA_LIFT_M)
    # written twice: one ghost_lift_m line
    assert locate_board.write_board(out, corners).count('ghost_lift_m:') == 1


def test_without_ghost_lift_m_the_lift_is_the_default():
    with open(BOARD) as f:
        board = chess_move.parse_board(yaml.safe_load(f))
    assert chess_move.ghost_lift(board) == chess_move.GHOST_LIFT_M


# tcp -> camera_optical_frame of the model (tf2_echo, 2026-12-15): same axes, 42 mm along x,
# 118 mm back from the tip
TCP_FROM_CAMERA = np.array([[1.0, 0.0, 0.0, 0.042], [0.0, 1.0, 0.0, 0.0],
                            [0.0, 0.0, 1.0, -0.118], [0.0, 0.0, 0.0, 1.0]])


@pytest.mark.parametrize('height, column, sign', locate_board.VIEWS)
def test_the_view_puts_the_board_centre_where_asked(height, column, sign):
    centre = [0.19, 0.02, -0.048]
    tcp = locate_board.view_pose(centre, TCP_FROM_CAMERA, height, column, sign)
    camera = tcp @ TCP_FROM_CAMERA
    assert np.allclose(camera[:3, 2], [0.0, 0.0, -1.0])           # looking down
    assert np.allclose(camera[:3, 0], [0.0, sign, 0.0])           # image x along the files
    seen = np.linalg.inv(camera) @ np.array([*centre, 1.0])
    assert seen[2] == pytest.approx(height)
    assert 326.5 + 497.6 * seen[0] / seen[2] == pytest.approx(column)
    assert seen[1] == pytest.approx(0.0, abs=1e-9)                # the image's middle row


def test_quaternion_of_a_rotation():
    for axis, angle in (((0, 0, 1), 0.3), ((1, 1, 0), np.pi), ((1, -2, 0.5), 2.0)):
        rvec = np.array(axis, float) / np.linalg.norm(axis) * angle
        rot, _ = cv2.Rodrigues(rvec)
        x, y, z, w = locate_board.quaternion(rot)
        back = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(back, rot, atol=1e-9)
