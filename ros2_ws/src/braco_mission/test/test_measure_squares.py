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

"""measure_squares.py: the walk over the board and the file it writes; no ROS graph."""

import importlib.util
import os

import yaml

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARD = os.path.join(PACKAGE, 'config', 'chessboard.yaml')


def _load(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(PACKAGE, 'scripts', name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


measure_squares = _load('measure_squares')
chess_move = _load('chess_move')


def package_text():
    with open(BOARD) as f:
        return f.read()


def test_the_walk_is_every_square_once_nearest_rank_first_back_and_forth():
    order = measure_squares.walk('black')
    assert len(order) == 64 and len(set(order)) == 64
    assert order[:9] == ['a8', 'b8', 'c8', 'd8', 'e8', 'f8', 'g8', 'h8', 'h7']
    assert order[-1] == 'a1'
    assert measure_squares.walk('white')[0] == 'a1'


def test_the_median_point_and_its_spread():
    p, spread = measure_squares.median_point([[0.1, 0.2, 0.3], [0.1, 0.2, 0.3005],
                                              [0.1002, 0.2, 0.3]])
    assert p == [0.1, 0.2, 0.3]
    assert abs(spread - 0.0005) < 1e-9


def test_a_square_is_written_and_read_back_by_chess_move():
    order = measure_squares.walk()
    text = measure_squares.write_square(package_text(), 'e4', [0.2, -0.01, -0.05], order)
    text = measure_squares.write_square(text, 'a8', [0.1, -0.09, -0.04], order)
    board = chess_move.parse_board(yaml.safe_load(text))
    assert board['squares'] == {'a8': [0.1, -0.09, -0.04], 'e4': [0.2, -0.01, -0.05]}
    assert chess_move.square_centre(board, 'e4') == [0.2, -0.01, -0.05]
    assert text.index('  a8:') < text.index('  e4:')   # board order
    assert '# --ghost: the low point' in text          # the comments stay
    assert 'ghost_lift_m: null' in text                # not all 64 yet


def test_a_square_written_again_replaces_its_line():
    order = measure_squares.walk()
    text = measure_squares.write_square(package_text(), 'e4', [0.2, -0.01, -0.05], order)
    text = measure_squares.write_square(text, 'e4', [0.21, -0.01, -0.05], order)
    assert text.count('  e4:') == 1
    assert chess_move.parse_board(yaml.safe_load(text))['squares']['e4'] == [0.21, -0.01, -0.05]


def test_all_64_set_the_ghost_lift_of_the_real_tip():
    order = measure_squares.walk()
    text = package_text()
    for i, name in enumerate(order):
        text = measure_squares.write_square(text, name, [0.1 + i * 1e-3, 0.0, -0.05], order)
    board = chess_move.parse_board(yaml.safe_load(text))
    assert len(board['squares']) == 64
    assert board['ghost_lift_m'] == measure_squares.TIP_LIFT_M


def test_a_file_without_a_squares_block_gets_one():
    text = package_text().replace('squares:\n', '')
    text = measure_squares.write_square(text, 'h1', [0.28, 0.09, -0.05], measure_squares.walk())
    assert chess_move.parse_board(yaml.safe_load(text))['squares'] == {'h1': [0.28, 0.09, -0.05]}
