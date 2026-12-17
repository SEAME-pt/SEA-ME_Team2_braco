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

"""The board, the moves and the plan of scripts/chess_move.py: no ROS graph, no arm."""

import copy
import importlib.util
import math
import os

import pytest
import yaml

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(PACKAGE, 'scripts', 'chess_move.py')
BOARD = os.path.join(PACKAGE, 'config', 'chessboard.yaml')
_spec = importlib.util.spec_from_file_location('chess_move', SCRIPT)
chess_move = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(chess_move)

# A synthetic board: 25 mm squares, turned 30 deg about z, a1's centre at (0.2, -0.1, -0.05)
ANGLE = math.radians(30)
SQUARE = 0.025


def synthetic(file, rank):
    dx, dy = file * SQUARE, rank * SQUARE
    return [0.2 + dx * math.cos(ANGLE) - dy * math.sin(ANGLE),
            -0.1 + dx * math.sin(ANGLE) + dy * math.cos(ANGLE), -0.05]


VALID = {
    'frame': 'base_link',
    'orientation': [1.0, 0.0, 0.0, 0.0],
    'corners': {'a1': synthetic(0, 0), 'h1': synthetic(7, 0),
                'a8': synthetic(0, 7), 'h8': synthetic(7, 7)},
    'approach_height_m': 0.06,
    'pieces': {p: {'grasp_height_m': 0.01 * (i + 1)} for i, p in enumerate('pnbrqk')},
    'discard': [0.1, 0.2, -0.03],
}


def board(**changes):
    data = copy.deepcopy(VALID)
    data.update(changes)
    return chess_move.parse_board(data)


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


# ---- squares ------------------------------------------------------------------------------

@pytest.mark.parametrize('name,index', [('a1', (0, 0)), ('h8', (7, 7)), ('e4', (4, 3)),
                                        ('d7', (3, 6))])
def test_square_name_and_index_round_trip(name, index):
    assert chess_move.parse_square(name) == index
    assert chess_move.square_name(*index) == name


@pytest.mark.parametrize('bad', ['', 'a', 'a0', 'a9', 'i1', 'A1', 'e44', None, 42])
def test_unknown_square_names_are_rejected(bad):
    with pytest.raises(ValueError):
        chess_move.parse_square(bad)


@pytest.mark.parametrize('index', [(-1, 0), (8, 0), (0, 8)])
def test_index_out_of_the_board_is_rejected(index):
    with pytest.raises(ValueError):
        chess_move.square_name(*index)
    with pytest.raises(ValueError):
        chess_move.square_centre(board(), index)


def test_every_square_of_a_turned_board_is_found():
    b = board()
    for f in range(8):
        for r in range(8):
            assert close(chess_move.square_centre(b, (f, r)), synthetic(f, r))


def test_the_matrix_is_file_then_rank():
    m = chess_move.matrix(board())
    assert len(m) == 8 and all(len(col) == 8 for col in m)
    assert close(m[4][3], chess_move.square_centre(board(), 'e4'))


def test_a_measured_square_is_used_as_it_is():
    b = board(squares={'e4': [0.3, 0.01, -0.04]}, offset_m=[0.004, 0.0, 0.0])
    assert close(chess_move.square_centre(b, 'e4'), [0.3, 0.01, -0.04])
    assert close(chess_move.square_centre(b, (4, 3)), [0.3, 0.01, -0.04])
    expected = synthetic(3, 3)   # a square not measured: the corners, plus offset_m
    expected[0] += 0.004
    assert close(chess_move.square_centre(b, 'd4'), expected)
    assert close(chess_move.matrix(b)[4][3], [0.3, 0.01, -0.04])


@pytest.mark.parametrize('bad', [{'e9': [0.0, 0.0, 0.0]}, {'e4': [0.0, 0.0]}, ['e4']])
def test_bad_measured_squares_are_rejected(bad):
    with pytest.raises(ValueError):
        board(squares=bad)


def test_the_package_board_meets_its_check_squares():
    with open(BOARD) as f:
        data = yaml.safe_load(f)
    b = chess_move.parse_board(data)
    assert b['frame'] == 'base_link'
    b['offset'] = [0.0, 0.0, 0.0]   # the checks were measured with the corners
    b['squares'] = {}               # and are the corners' check, not the squares measured
    for name, measured in data['checks'].items():
        x, y, _ = chess_move.square_centre(b, name)
        assert math.hypot(measured[0] - x, measured[1] - y) < 0.005, name


# ---- the board file -----------------------------------------------------------------------

@pytest.mark.parametrize('key', ['frame', 'corners', 'orientation', 'approach_height_m', 'pieces'])
def test_a_missing_key_is_refused(key):
    data = copy.deepcopy(VALID)
    del data[key]
    with pytest.raises(ValueError, match=key):
        chess_move.parse_board(data)


@pytest.mark.parametrize('changes', [
    {'corners': {'a1': [0, 0, 0], 'h1': [0, 0, 0], 'a8': [0, 0, 0]}},
    {'corners': dict(VALID['corners'], a1=[0, 0])},
    {'orientation': [0, 0, 0]},
    {'orientation': [0, 0, 0, 0]},
    {'approach_height_m': 0},
    {'pieces': {'p': {'grasp_height_m': 0.01}}},
    {'pieces': dict(VALID['pieces'], k={'grasp_height_m': -0.01})},
    {'pieces': dict(VALID['pieces'], k=None)},
    {'discard': [0.1, 0.2]},
])
def test_a_bad_board_is_refused(changes):
    with pytest.raises(ValueError):
        board(**changes)


def test_not_a_mapping_is_refused():
    with pytest.raises(ValueError):
        chess_move.parse_board([1, 2])


# ---- moves --------------------------------------------------------------------------------

def test_a_plain_move_defaults_to_a_pawn():
    assert chess_move.parse_move('d7d5') == {
        'piece': 'p', 'from': 'd7', 'to': 'd5', 'capture': False, 'captured': None}


def test_a_piece_and_a_capture():
    m = chess_move.parse_move('Nf6xE4', captured='P')
    assert (m['piece'], m['from'], m['to'], m['capture'], m['captured']) == \
        ('n', 'f6', 'e4', True, 'p')


@pytest.mark.parametrize('text,captured', [
    ('d7', None), ('d7d9', None), ('xd7d5', None), ('d7-d5', None), ('Zd7d5', None),
    ('d7d7', None), ('d5xe4', None), ('d7d5', 'p'), ('d5xe4', 'z'), (None, None)])
def test_bad_moves_are_refused(text, captured):
    with pytest.raises(ValueError):
        chess_move.parse_move(text, captured)


# ---- plan ---------------------------------------------------------------------------------

def test_a_move_is_one_pick_and_place_at_the_piece_height():
    b = board()
    steps = chess_move.plan(b, chess_move.parse_move('Nb8c6'))
    assert len(steps) == 1
    height = b['pieces']['n']
    assert close(steps[0]['pick'], [*synthetic(1, 7)[:2], synthetic(1, 7)[2] + height])
    assert close(steps[0]['place'], [*synthetic(2, 5)[:2], synthetic(2, 5)[2] + height])
    assert steps[0]['board_z'] == pytest.approx({'pick': synthetic(1, 7)[2],
                                                 'place': synthetic(2, 5)[2]})
    assert steps[0]['discard'] is False   # put down on the square, GHOST_RELEASE_M up


def test_a_capture_clears_the_target_first():
    b = board()
    steps = chess_move.plan(b, chess_move.parse_move('d5xe4', captured='q'))
    assert len(steps) == 2
    assert close(steps[0]['pick'], [*synthetic(4, 3)[:2], synthetic(4, 3)[2] + b['pieces']['q']])
    # Over the discard spot at the taken piece's grasp height, as it was picked up
    x, y, z = VALID['discard']
    assert close(steps[0]['place'], [x, y, z + b['pieces']['q']])
    assert steps[0]['board_z'] == pytest.approx({'pick': synthetic(4, 3)[2],
                                                 'place': VALID['discard'][2]})
    assert close(steps[1]['place'], [*synthetic(4, 3)[:2], synthetic(4, 3)[2] + b['pieces']['p']])
    assert [step['discard'] for step in steps] == [True, False]
    assert 'e4' in chess_move.format_step(1, steps[0], b['frame'])


def test_a_capture_without_a_discard_spot_is_refused():
    with pytest.raises(ValueError, match='discard'):
        chess_move.plan(board(discard=None), chess_move.parse_move('d5xe4', captured='p'))


# ---- tilt ---------------------------------------------------------------------------------

DOWN = [1.0, 0.0, 0.0, 0.0]   # the tcp pointing down


def tool_axis(q):
    """Return the tool's z axis in the base frame for the quaternion q [x, y, z, w]."""
    x, y, z, w = q
    return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]


def test_no_tilt_keeps_the_orientation():
    assert close(chess_move.tilted(DOWN, 0.2, 0.05, 0), DOWN)


@pytest.mark.parametrize('x, y', [(0.2, 0.0), (0.1, -0.1), (0.0, 0.15)])
def test_a_positive_tilt_moves_the_tip_towards_the_base(x, y):
    axis = tool_axis(chess_move.tilted(DOWN, x, y, 20))
    radial = [x / math.hypot(x, y), y / math.hypot(x, y)]
    assert math.isclose(axis[2], -math.cos(math.radians(20)), abs_tol=1e-9)   # still mostly down
    assert math.isclose(axis[0] * radial[0] + axis[1] * radial[1],
                        -math.sin(math.radians(20)), abs_tol=1e-9)             # tip inwards
    assert math.isclose(axis[0] * -radial[1] + axis[1] * radial[0], 0.0, abs_tol=1e-9)


def test_the_first_tilt_with_a_plannable_line_wins():
    asked = []

    def line_ok(low, top, q):
        asked.append((low, top))
        return q != DOWN   # straight down has no line; +10 deg has one

    deg, q = chess_move.choose_tilt(line_ok, DOWN, [0.15, 0.0, 0.0], 0.06, tilts=(0, 10, -10))
    assert deg == 10
    assert close(q, chess_move.tilted(DOWN, 0.15, 0.0, 10))
    low, top = asked[0]
    assert close(low, [0.15, 0.0, 0.0]) and close(top, [0.15, 0.0, 0.06])


def test_no_plannable_tilt_gives_none():
    assert chess_move.choose_tilt(lambda low, top, q: False, DOWN, [0.3, 0.0, 0.0], 0.06) is None


def test_straight_down_first_and_small_tilts_only():
    # 20-30 deg knocked the pieces on the next squares over
    assert chess_move.TILTS_DEG[0] == 0
    assert max(abs(d) for d in chess_move.TILTS_DEG) <= 18
    assert [abs(d) for d in chess_move.TILTS_DEG] == sorted(abs(d) for d in chess_move.TILTS_DEG)


def test_no_offset_by_default():
    assert chess_move.parse_board(copy.deepcopy(VALID))['offset'] == [0.0, 0.0, 0.0]


def test_the_offset_moves_every_square():
    data = copy.deepcopy(VALID)
    plain = chess_move.parse_board(data)
    data['offset_m'] = [0.002, -0.001, 0.0]
    moved = chess_move.parse_board(data)
    for square in ('a1', 'e4', 'h8'):
        a, b = chess_move.square_centre(plain, square), chess_move.square_centre(moved, square)
        assert close([b[i] - a[i] for i in range(3)], [0.002, -0.001, 0.0])


def test_a_bad_offset_is_refused():
    data = copy.deepcopy(VALID)
    data['offset_m'] = [0.002, 0.0]
    with pytest.raises(ValueError):
        chess_move.parse_board(data)


def test_the_place_offset_moves_only_the_place():
    data = copy.deepcopy(VALID)
    move = chess_move.parse_move('Nf6d5')
    plain = chess_move.plan(chess_move.parse_board(data), move)[0]
    data['place_offset_m'] = [-0.003, 0.003, 0.0]
    moved = chess_move.plan(chess_move.parse_board(data), move)[0]
    assert close(moved['pick'], plain['pick'])
    assert close([moved['place'][i] - plain['place'][i] for i in range(3)], [-0.003, 0.003, 0.0])


def test_a_place_fix_replaces_the_place_offset_on_its_square():
    data = copy.deepcopy(VALID)
    move = chess_move.parse_move('Nf6d5')
    plain = chess_move.plan(chess_move.parse_board(data), move)[0]
    data['place_offset_m'] = [0.001, 0.001, 0.0]
    data['place_fix_m'] = {'d5': [0.003, -0.002, 0.0], 'h1': [0.009, 0.009, 0.0]}
    moved = chess_move.plan(chess_move.parse_board(data), move)[0]
    assert close([moved['place'][i] - plain['place'][i] for i in range(3)], [0.003, -0.002, 0.0])
    other = chess_move.plan(chess_move.parse_board(data), chess_move.parse_move('Nf6e4'))[0]
    base = chess_move.plan(chess_move.parse_board(VALID), chess_move.parse_move('Nf6e4'))[0]
    assert close([other['place'][i] - base['place'][i] for i in range(3)], [0.001, 0.001, 0.0])


def test_a_place_fix_on_no_square_is_refused():
    data = copy.deepcopy(VALID)
    data['place_fix_m'] = {'z9': [0.0, 0.0, 0.0]}
    with pytest.raises(ValueError):
        chess_move.parse_board(data)


def test_say_writes_where_output_points():
    lines = []
    chess_move.OUTPUT[0] = lines.append
    try:
        chess_move.say('1. knight f6 -> d5 ...')
    finally:
        chess_move.OUTPUT[0] = print
    assert lines == ['1. knight f6 -> d5 ...']
