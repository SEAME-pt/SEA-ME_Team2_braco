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
Play one chess move on the real board: pick the piece on one square, place it on another.

  ros2 run braco_mission chess_move.py d7d5
  ros2 run braco_mission chess_move.py Ng8f6
  ros2 run braco_mission chess_move.py d5xe4 --captured p
  ros2 run braco_mission chess_move.py d7d5 --dry-run
  ros2 run braco_mission chess_move.py --serve      # the /chess_move action instead
  ros2 action send_goal /chess_move braco_interfaces/action/ChessMove \
      "{move: Nf6d5, ghost: true}" --feedback

--serve takes one move per goal (braco_interfaces/ChessMove: move, captured, ghost, ghost_lift_m),
reads config/chessboard.yaml again for each, asks nothing before moving the arm, and sends the
lines printed here as feedback. One goal at a time; a goal cannot be cancelled.

A move is [piece]<from>[x]<to>: the piece is p n b r q k (any case, default p, a pawn); x means a
capture, and --captured says which piece is taken. A capture first moves the taken piece to the
board's discard spot, then plays the move. The script does not know where the pieces are: it moves
what is on the squares it is given.

The square centres come from config/chessboard.yaml of braco_mission (bilinear from the 4 measured
corner squares); each pick and place is one /pick_and_place goal in the board's frame, the tcp
the piece's grasp height above the board. Needs the move_to_pose node running
(move_to_pose.launch.py).

The gripper goes straight down where it can, and it cannot over the whole board: near the base
(ranks 7-8) the wrist folds onto link2, and rank 1 is out of reach. There it tilts a little
(TILTS_DEG, at most 18 deg); a square with no line down at any of them is refused before anything
moves. Each end takes the first tilt of TILTS_DEG (about the board's tangent) whose line down
MoveIt plans in full: /compute_ik at the approach height from up to LINE_SEEDS seeds, then
/compute_cartesian_path down to the grasp, collisions on; planning only, nothing moves. With
more tilts: + is the tip towards the base (wrist out), - away from it.

The arm moves: on the real arm follow docs/guides/safety.md section 9, with a hand near the power.
It shows the plan and asks before moving; --yes skips the question, --dry-run only shows it.

--ghost plays the motion only, for a demonstration: over the from square, down, close the gripper,
up, over the to square, down, open it, up, then the idle pose (IDLE_DEG), with /move_to_pose,
/move_cartesian and the gripper directly: no /pick_and_place, so no grasp check; a move that ends
outside the node's tolerance goes on (the real arm misses it by 6 to 10 mm). The low point is
--ghost-lift-mm (default: chessboard.yaml's ghost_lift_m, else 18) above the piece's grasp height,
GHOST_RELEASE_M more at the place; over a square the tcp is at least GHOST_TRAVEL_M[0] above the
board (the next one where that is out of reach). The gripper: on the real arm (/arm/set_gripper
present) it closes fully, then eases to where the fingers stopped, and opens to REAL_GRIPPER_OPEN
(with /arm/set_gripper_value; without it, fully); in Gazebo it closes to GHOST_CLOSE (0 closed .. 1
open), not fully. Both squares are checked before the arm moves. The lines down run at
DOWN_VELOCITY, up at UP_VELOCITY, the trips over the squares at TRIP_VELOCITY (each capped by
move_to_pose's max_velocity_scaling).
"""

import argparse
import math
import os
import re
import sys

FILES = 'abcdefgh'
PIECES = 'pnbrqk'
PIECE_NAMES = {'p': 'pawn', 'n': 'knight', 'b': 'bishop', 'r': 'rook', 'q': 'queen', 'k': 'king'}
CORNERS = ('a1', 'h1', 'a8', 'h8')
MOVE_RE = re.compile(r'^([pnbrqk])?([a-h][1-8])(x)?([a-h][1-8])$')
# Tilts tried for each pick and place, in order: straight down first, then at most 18 deg, only
# where straight down does not plan. 20-30 deg knocked the pieces on the next squares over; rank 1
# needs about 6 deg (the real arm, put on a1 by hand, stood 5.7 deg off vertical) and h1 12
# (2026-12-11). 15 and 18 for rank 8 at the grasp height of the 2026-12-15 set (8 mm): c8 and e8
# plan at 15, d8 at 18, none at 12 or less.
TILTS_DEG = (0, 3, -3, 6, -6, 9, -9, 12, -12, 15, -15, 18, -18)
GHOST_LIFT_M = 0.018   # --ghost: the low point this far above the grasp height
# --ghost: over a square the tcp is at least this far above the board (4.5 in), so a piece in the
# fingers clears the others on the way (2026-12-15: the trips at approach_height_m were too low).
# The next height where the first is out of reach: h1 plans from 100 mm (at -12 deg), not 115.
GHOST_TRAVEL_M = (0.115, 0.100)
# --ghost: a piece is let go this far above where it was picked: pressed onto the board, the
# arm pushed on and dropped when the fingers opened (2026-12-15).
GHOST_RELEASE_M = 0.005
GHOST_CLOSE = 0.4      # --ghost in Gazebo: close to this fraction, 0 closed .. 1 open
# Gazebo's gripper (braco_mission's gripper defaults): the master joint at fraction 1 and 0
SIM_GRIPPER_JOINT, SIM_OPEN_RAD, SIM_CLOSED_RAD = 'gripper_controller', 0.15, -0.74
# The real gripper still moves after /arm/set_gripper answers: 1.5 s to fully open, 0.8 s to
# REAL_GRIPPER_OPEN (2026-12-15).
REAL_GRIPPER_SETTLE_S = 0.8
# --ghost: wait this long after closing before going up: 1.5 s left the real gripper loose on the
# piece (2026-12-11); 3 s held it, 2 s since the grip is eased afterwards (2026-12-15).
REAL_GRIPPER_CLOSE_S = 2.0
# --ghost, real arm with /arm/set_gripper_value: open only to REAL_GRIPPER_OPEN (0 closed .. 100
# open), wide enough for the small pieces of the 2026-12-15 set. After a close, the gripper goes
# back to where the fingers stopped minus REAL_GRIPPER_HOLD: a full close kept squeezing and the
# pieces slipped out of the fingers (2026-12-15).
REAL_GRIPPER_OPEN = 50
REAL_GRIPPER_HOLD = 3
# --ghost: after the last step the arm goes to the idle pose (degrees, joint1 .. joint6), the same
# as `make idle` on the Jetson: zero with joint 4 bent 40 deg, clear of the board.
IDLE_DEG = (0.0, 0.0, 0.0, 40.0, 0.0, 0.0)
# --ghost: at the bottom the gripper waits SETTLE_MIN_S, then until no joint moved more than
# SETTLE_RAD in SETTLE_WINDOW_S (at most SETTLE_TIMEOUT_S more). arm_driver stops the arm 300 ms
# after the last motion command, and the arm sags a few mm then: it did so right as the gripper
# let go of the piece (2026-12-11). The wait puts the sag before the gripper. 1.0 s and 0.5 s
# windows made a square take 10-14 s with the rest (2026-12-15).
SETTLE_MIN_S, SETTLE_RAD, SETTLE_WINDOW_S, SETTLE_TIMEOUT_S = 0.3, 0.002, 0.3, 3.0
# --ghost speeds (MoveToPose / MoveCartesian velocity_scaling): slower down to the pieces, faster
# up and between the squares. move_to_pose caps a goal at its max_velocity_scaling (0.7 by
# default), never runs it under its velocity_scaling (0.1), and gives it the same acceleration
# scaling. 0.1 down and up and 0.3 between the squares: a capture took over 80 s (2026-12-15).
DOWN_VELOCITY = 0.2
UP_VELOCITY = 0.3
TRIP_VELOCITY = 0.5
LINE_TRIES = 3   # --ghost: a line down or up whose execution fails is planned again
LINE_SEEDS = 12  # IK solutions at the top tried for the line down; one that plans keeps the tilt


# ---- Board and moves (no ROS) -------------------------------------------------------------

def parse_square(name):
    """Return (file, rank), both 0..7, of a square name such as 'e4'; ValueError if not one."""
    if not isinstance(name, str) or len(name) != 2 or name[0] not in FILES \
            or name[1] not in '12345678':
        raise ValueError('not a square: %r (a1 .. h8)' % (name,))
    return FILES.index(name[0]), int(name[1]) - 1


def square_name(file, rank):
    """Return the name of the square at (file, rank), both 0..7."""
    if not (0 <= file < 8 and 0 <= rank < 8):
        raise ValueError('no square at index [%r][%r] (0 .. 7)' % (file, rank))
    return FILES[file] + str(rank + 1)


def parse_move(text, captured=None):
    """
    Return the move as a dict: piece, from, to, capture and captured.

    `text` is [piece]<from>[x]<to>, e.g. d7d5, Ng8f6, d5xe4; `captured` is the taken piece's
    type, needed with a capture and refused without one.
    """
    m = MOVE_RE.match(text.strip().lower()) if isinstance(text, str) else None
    if not m:
        raise ValueError('not a move: %r (e.g. d7d5, Ng8f6, d5xe4)' % (text,))
    piece, src, capture, dst = m.group(1) or 'p', m.group(2), bool(m.group(3)), m.group(4)
    if src == dst:
        raise ValueError('%s: the piece does not move' % text)
    if captured is not None:
        captured = captured.strip().lower()
        if captured not in PIECES:
            raise ValueError('not a piece: %r (%s)' % (captured, ' '.join(PIECES)))
    if capture and captured is None:
        raise ValueError('%s is a capture: say which piece is taken (--captured p|n|b|r|q|k)'
                         % text)
    if not capture and captured is not None:
        raise ValueError('%s is not a capture (no x) but --captured was given' % text)
    return {'piece': piece, 'from': src, 'to': dst, 'capture': capture, 'captured': captured}


def _point(value, what):
    if not isinstance(value, (list, tuple)) or len(value) != 3 \
            or not all(isinstance(v, (int, float)) for v in value):
        raise ValueError('%s: needs [x, y, z]' % what)
    return [float(v) for v in value]


def _positive(value, what):
    if not isinstance(value, (int, float)) or value <= 0:
        raise ValueError('%s: needs a number > 0' % what)
    return float(value)


def parse_board(data):
    """Check a chessboard.yaml document; return it with numbers as floats. ValueError if bad."""
    if not isinstance(data, dict):
        raise ValueError('the chessboard file is not a mapping')
    for key in ('frame', 'corners', 'orientation', 'approach_height_m', 'pieces'):
        if key not in data:
            raise ValueError('missing key: %s' % key)
    corners = data['corners']
    if not isinstance(corners, dict) or set(corners) != set(CORNERS):
        raise ValueError('corners: needs exactly %s' % ', '.join(CORNERS))
    q = data['orientation']
    if not isinstance(q, (list, tuple)) or len(q) != 4 \
            or not all(isinstance(v, (int, float)) for v in q):
        raise ValueError('orientation: needs [x, y, z, w]')
    if sum(v * v for v in q) < 0.5:
        raise ValueError('orientation: not a rotation (all near 0)')
    pieces = data['pieces']
    if not isinstance(pieces, dict) or set(pieces) != set(PIECES):
        raise ValueError('pieces: needs exactly %s' % ' '.join(PIECES))
    discard = data.get('discard')
    offset = data.get('offset_m')
    place_offset = data.get('place_offset_m')
    place_fix = data.get('place_fix_m') or {}
    squares = data.get('squares') or {}
    lift = data.get('ghost_lift_m')
    for key, value in (('place_fix_m', place_fix), ('squares', squares)):
        if not isinstance(value, dict):
            raise ValueError('%s: needs square: [x, y, z]' % key)
        for square in value:
            parse_square(str(square))
    return {
        'frame': str(data['frame']),
        'corners': {k: _point(v, 'corners.' + k) for k, v in corners.items()},
        'orientation': [float(v) for v in q],
        'approach_height_m': _positive(data['approach_height_m'], 'approach_height_m'),
        'pieces': {k: _positive((v or {}).get('grasp_height_m'), 'pieces.%s.grasp_height_m' % k)
                   for k, v in pieces.items()},
        'discard': None if discard is None else _point(discard, 'discard'),
        'offset': [0.0, 0.0, 0.0] if offset is None else _point(offset, 'offset_m'),
        'place_offset': [0.0, 0.0, 0.0] if place_offset is None
        else _point(place_offset, 'place_offset_m'),
        'place_fix': {str(k): _point(v, 'place_fix_m.%s' % k) for k, v in place_fix.items()},
        'squares': {str(k): _point(v, 'squares.%s' % k) for k, v in squares.items()},
        'ghost_lift_m': None if lift is None else _positive(lift, 'ghost_lift_m'),
    }


def square_centre(board, square):
    """
    Return [x, y, z] of a square's centre (a name or (file, rank)), where the tcp touches it.

    A square measured on its own (`squares`) is taken as it is: offset_m is not added, it was
    measured where the board is. The others come from the 4 corners, bilinear, plus offset_m.
    """
    file, rank = parse_square(square) if isinstance(square, str) else square
    name = square_name(file, rank)   # range check of an index
    if name in board.get('squares', {}):
        return list(board['squares'][name])
    u, v = file / 7.0, rank / 7.0   # the corner squares' centres are at 0 and 7
    c = board['corners']
    offset = board.get('offset', [0.0, 0.0, 0.0])
    return [(1 - u) * (1 - v) * c['a1'][i] + u * (1 - v) * c['h1'][i]
            + (1 - u) * v * c['a8'][i] + u * v * c['h8'][i] + offset[i] for i in range(3)]


def matrix(board):
    """Return the 8x8 matrix [file][rank] -> [x, y, z] of the square centres."""
    return [[square_centre(board, (f, r)) for r in range(8)] for f in range(8)]


def grasp_point(board, square, piece):
    """Return the tcp position to grasp (or release) `piece` on `square`."""
    x, y, z = square_centre(board, square)
    return [x, y, z + board['pieces'][piece]]


def plan(board, move):
    """
    Return the pick-and-place steps of a move: dicts with what, pick, place and board_z.

    pick and place are [x, y, z]; board_z holds the z of the board (or of the discard spot)
    under each.

    A capture first takes the captured piece off the board to the discard spot.
    """
    steps = []
    if move['capture']:
        if board['discard'] is None:
            raise ValueError('a capture needs the discard spot: set `discard` in chessboard.yaml')
        taken = move['captured']
        steps.append({
            'what': 'take the %s on %s off the board' % (PIECE_NAMES[taken], move['to']),
            'pick': grasp_point(board, move['to'], taken),
            # Put down at the height it was taken at, over the table.
            'place': [*board['discard'][:2], board['discard'][2] + board['pieces'][taken]],
            'board_z': {'pick': square_centre(board, move['to'])[2],
                        'place': board['discard'][2]},
            'discard': True,   # --ghost lets go where it took the piece, not GHOST_RELEASE_M up
        })
    steps.append({
        'what': '%s %s -> %s' % (PIECE_NAMES[move['piece']], move['from'], move['to']),
        'pick': grasp_point(board, move['from'], move['piece']),
        'place': [a + b for a, b in zip(grasp_point(board, move['to'], move['piece']),
                                        place_offset(board, move['to']))],
        'board_z': {'pick': square_centre(board, move['from'])[2],
                    'place': square_centre(board, move['to'])[2]},
        'discard': False,
    })
    return steps


def place_offset(board, square):
    """Return the correction where a piece is put down on `square`: its own, else the default."""
    fix = board.get('place_fix', {})
    return fix[square] if square in fix else board.get('place_offset', [0.0, 0.0, 0.0])


def quat_mul(a, b):
    """Return the quaternion product a * b, both [x, y, z, w]."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def tilted(orientation, x, y, deg):
    """
    Return `orientation` turned `deg` about the horizontal axis normal to the radius at (x, y).

    Positive: a tool pointing down has its tip moved towards the base (joint 1's axis), its
    wrist away from it: what the squares near the base need.
    """
    phi = math.atan2(y, x)
    half = math.radians(deg) / 2
    turn = [-math.sin(phi) * math.sin(half), math.cos(phi) * math.sin(half), 0.0, math.cos(half)]
    return quat_mul(turn, orientation)


def choose_tilt(line_ok, orientation, point, approach_height_m, tilts=TILTS_DEG):
    """
    Return (deg, quaternion): the first tilt whose vertical line is plannable, else None.

    line_ok(low, top, quaternion) -> bool says whether the tcp can go straight down from `top`
    (the approach height above `point`) to `low` (`point`) with that orientation.
    """
    x, y, z = point
    top = [x, y, z + approach_height_m]
    for deg in tilts:
        q = tilted(orientation, x, y, deg)
        if line_ok(list(point), top, q):
            return deg, q
    return None


def format_step(i, step, frame):
    """Return one line describing step number i."""
    def p(v):
        return '(%.4f, %.4f, %.4f)' % tuple(v)
    return '%d. %s: pick %s, place %s in %s' % (i, step['what'], p(step['pick']),
                                                p(step['place']), frame)


# ---- ROS ----------------------------------------------------------------------------------

def line_checker(node, frame):
    """
    Return (clients, line_ok): line_ok(low, top, q) plans, without moving, the line down.

    IK at `top` from up to LINE_SEEDS seeds (the current state, then random joints); true when
    /compute_cartesian_path plans the whole line to `low` from one of the solutions. Not from
    every one: a random seed can land on the other elbow, where the line never plans, and refuse
    a square the arm reaches (real arm, 2026-12-11). Collisions on.
    """
    import random

    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetCartesianPath, GetPositionIK

    ik = node.create_client(GetPositionIK, 'compute_ik')
    cartesian = node.create_client(GetCartesianPath, 'compute_cartesian_path')
    joints = ['joint%d' % i for i in range(1, 7)]
    rng = random.Random(0)   # the same seeds on every run

    def ask(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future)
        return future.result()

    def pose(xyz, q):
        p = Pose()
        p.position.x, p.position.y, p.position.z = xyz
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        return p

    def line_ok(low, top, q):
        for seed in range(LINE_SEEDS):
            request = GetPositionIK.Request()
            r = request.ik_request
            r.group_name, r.ik_link_name, r.avoid_collisions = 'arm', 'tcp', True
            r.pose_stamped.header.frame_id = frame
            r.pose_stamped.pose = pose(top, q)
            r.timeout.nanosec = 100_000_000   # a seed that has no solution costs all of it
            if seed:
                r.robot_state.joint_state.name = joints
                r.robot_state.joint_state.position = [rng.uniform(-2.5, 2.5) for _ in joints]
            solution = ask(ik, request)
            if solution.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            down = GetCartesianPath.Request()
            down.header.frame_id = frame
            down.start_state = solution.solution
            down.group_name, down.link_name = 'arm', 'tcp'
            down.waypoints = [pose(low, q)]
            down.max_step = 0.005
            down.avoid_collisions = True
            if ask(cartesian, down).fraction >= 0.999:
                return True
        return False

    return (ik, cartesian), line_ok


OUTPUT = [print]   # where say() writes: print on the command line, the feedback under --serve


def say(text):
    """Write one line of progress (see OUTPUT)."""
    OUTPUT[0](text)


def call(node, client, goal, label):
    """Send one action goal, print its feedback stages; return the result or None if refused."""
    import rclpy

    def feedback(f):
        say('    %s %s' % (label, f.feedback.stage))

    sent = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, sent)
    handle = sent.result()
    if not handle.accepted:
        say('   refused: another goal is running')
        return None
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done)
    return done.result().result


def run(board, steps, approach_height_m):
    """Send each step as a /pick_and_place goal; return 0 when all succeed, else 1."""
    import rclpy
    from braco_interfaces.action import PickAndPlace
    from rclpy.action import ActionClient

    owner = not rclpy.ok()   # under --serve rclpy runs already
    if owner:
        rclpy.init()
    node = rclpy.create_node('chess_move')
    client = ActionClient(node, PickAndPlace, 'pick_and_place')
    services, line_ok = line_checker(node, board['frame'])
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            say('no /pick_and_place: is braco_mission move_to_pose.launch.py running?')
            return 1
        if not all(c.wait_for_service(timeout_sec=10.0) for c in services):
            say('no /compute_ik or /compute_cartesian_path: is MoveIt (move_group) running?')
            return 1
        for i, step in enumerate(steps, 1):
            goal = PickAndPlace.Goal()
            say('%d. %s ...' % (i, step['what']))
            for name, end, xyz in (('pick', goal.pick, step['pick']),
                                   ('place', goal.place, step['place'])):
                choice = choose_tilt(line_ok, board['orientation'], xyz, approach_height_m)
                if choice is None:
                    say('   no tilt of %s reaches the %s at %s: nothing moved for this step'
                        % (list(TILTS_DEG), name, xyz))
                    return 1
                say('   %s tilted %+d deg' % (name, choice[0]))
                end.header.frame_id = board['frame']
                end.pose.position.x, end.pose.position.y, end.pose.position.z = xyz
                o = end.pose.orientation
                o.x, o.y, o.z, o.w = choice[1]
            goal.approach_height_m = approach_height_m
            result = call(node, client, goal, '')
            if result is None:
                return 1
            if not result.success:
                say('   failed at %s: %s' % (result.failed_stage or '?', result.message))
                return 1
            say('   done: pick error %.1f mm, place error %.1f mm' % (
                result.pick_position_error_m * 1000, result.place_position_error_m * 1000))
        return 0
    finally:
        node.destroy_node()
        if owner:
            rclpy.try_shutdown()


def gripper_mover(node):
    """
    Return move(fraction) -> message ('' when done): the real arm's /arm/set_gripper if present.

    The real gripper opens (fraction 1, to REAL_GRIPPER_OPEN with /arm/set_gripper_value) or
    closes (anything under 1), then eases to where the fingers stopped; Gazebo's goes to the
    fraction.
    """
    import time

    import rclpy
    from control_msgs.action import ParallelGripperCommand
    from rclpy.action import ActionClient
    from std_srvs.srv import SetBool

    from braco_interfaces.srv import GetGripper, SetGripperValue

    real = node.create_client(SetBool, 'arm/set_gripper')
    read = node.create_client(GetGripper, 'arm/get_gripper')
    to_value = node.create_client(SetGripperValue, 'arm/set_gripper_value')
    if real.wait_for_service(timeout_sec=2.0):
        valued = to_value.wait_for_service(timeout_sec=2.0)
        say('gripper: the real arm (%s)' % ('opens to %d, eases after a close' % REAL_GRIPPER_OPEN
                                            if valued else 'open or fully closed only'))

        def answer(future):
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            if future.result() is None:
                return 'arm_driver did not answer'
            return '' if future.result().success else future.result().message

        def opening():
            """Return how open the gripper is (0 .. 100), or None without a reading."""
            if not read.service_is_ready():
                return None
            future = read.call_async(GetGripper.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            value = future.result()
            return value.value if value is not None and value.success else None

        def move_real(fraction):
            if fraction >= 1.0 and valued:
                why = answer(to_value.call_async(SetGripperValue.Request(value=REAL_GRIPPER_OPEN)))
            else:
                why = answer(real.call_async(SetBool.Request(data=fraction < 1.0)))
            if why:
                return why
            time.sleep(REAL_GRIPPER_SETTLE_S if fraction >= 1.0 else REAL_GRIPPER_CLOSE_S)
            value = opening()   # how far it closed, to see it on the piece
            if value is not None:
                say('    gripper at %d (0 closed .. 100 open)' % value)
            if fraction < 1.0 and valued and value is not None:
                eased = max(value - REAL_GRIPPER_HOLD, 0)
                why = answer(to_value.call_async(SetGripperValue.Request(value=eased)))
                if why:
                    return why
                say('    gripper eased to %d' % eased)
            return ''
        return move_real

    sim = ActionClient(node, ParallelGripperCommand, 'gripper_action_controller/gripper_cmd')
    if not sim.wait_for_server(timeout_sec=5.0):
        return None
    say('gripper: Gazebo (gripper_action_controller)')

    def move_sim(fraction):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [SIM_GRIPPER_JOINT]
        goal.command.position = [fraction * SIM_OPEN_RAD + (1 - fraction) * SIM_CLOSED_RAD]
        result = call(node, sim, goal, 'gripper')
        return '' if result is not None else 'gripper goal refused'
    return move_sim


def run_ghost(board, steps, approach_height_m, lift_m):
    """Play the steps' motion and gripper, no grasp check; return 0 when all succeed, else 1."""
    import time

    import rclpy
    from braco_interfaces.action import MoveCartesian, MoveToPose
    from geometry_msgs.msg import Pose
    from rclpy.action import ActionClient
    from sensor_msgs.msg import JointState

    owner = not rclpy.ok()   # under --serve rclpy runs already
    if owner:
        rclpy.init()
    node = rclpy.create_node('chess_move')
    to_pose = ActionClient(node, MoveToPose, 'move_to_pose')
    line = ActionClient(node, MoveCartesian, 'move_cartesian')
    joints = []   # the last /joint_states, for settled()
    node.create_subscription(JointState, 'joint_states', lambda m: joints.append(m.position), 10)

    def settled():
        """Wait until the joints stop moving (the real arm ends a line after it is reported)."""
        stop = time.monotonic() + SETTLE_MIN_S
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.02)
        end = time.monotonic() + SETTLE_TIMEOUT_S
        last = None
        while time.monotonic() < end:
            joints.clear()
            stop = time.monotonic() + SETTLE_WINDOW_S
            while time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.02)
            if joints:
                now = joints[-1]
                if last is not None and len(now) == len(last) \
                        and max(abs(a - b) for a, b in zip(now, last)) < SETTLE_RAD:
                    return
                last = now
        say('    the arm still moved after %.1f s: going on' % SETTLE_TIMEOUT_S)
    services, line_ok = line_checker(node, board['frame'])
    try:
        for name, c in (('/move_to_pose', to_pose), ('/move_cartesian', line)):
            if not c.wait_for_server(timeout_sec=10.0):
                say('no %s: is braco_mission move_to_pose.launch.py running?' % name)
                return 1
        if not all(c.wait_for_service(timeout_sec=10.0) for c in services):
            say('no /compute_ik or /compute_cartesian_path: is MoveIt (move_group) running?')
            return 1
        gripper = gripper_mover(node)
        if gripper is None:
            say('no gripper: neither /arm/set_gripper nor gripper_action_controller')
            return 1

        def moved(result, label):
            """Whether the arm got there; outside the tolerance counts (the ghost shows motion)."""
            if result.success:
                return True
            if result.message.startswith('outside the tolerance'):
                say('   %s: %s, going on' % (label, result.message))
                return True
            return False

        def line_to(x, y, z, q, label, velocity):
            move = MoveCartesian.Goal()
            move.header.frame_id = board['frame']
            move.min_fraction = 0.0   # 0: the whole line
            move.velocity_scaling = velocity
            w = Pose()
            w.position.x, w.position.y, w.position.z = x, y, z
            # The tool orientation spelled out: the real arm stops ~2 deg off it, and a line
            # that keeps the measured one often does not plan.
            w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w = q
            move.waypoints.append(w)
            # The real arm drifts a little while standing (the gripper closing): MoveIt then
            # refuses the line before it moves ("start point deviates"). Plan it again.
            for attempt in range(LINE_TRIES):
                result = call(node, line, move, label)
                if result is None or result.success \
                        or not result.message.startswith('execution failed') \
                        or attempt == LINE_TRIES - 1:
                    return result
                say('   %s: %s: again' % (label, result.message))
                time.sleep(0.5)

        def to_idle():
            """Go to IDLE_DEG: its tcp pose from /compute_fk, then /move_to_pose."""
            from moveit_msgs.srv import GetPositionFK
            fk = node.create_client(GetPositionFK, 'compute_fk')
            if not fk.wait_for_service(timeout_sec=5.0):
                return 'no /compute_fk'
            request = GetPositionFK.Request()
            request.header.frame_id = board['frame']
            request.fk_link_names = ['tcp']
            request.robot_state.joint_state.name = ['joint%d' % i for i in range(1, 7)]
            request.robot_state.joint_state.position = [math.radians(d) for d in IDLE_DEG]
            future = fk.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            answer = future.result()
            if answer is None or not answer.pose_stamped:
                return 'no tcp pose from /compute_fk'
            say('idle pose ...')
            goal = MoveToPose.Goal()
            goal.target = answer.pose_stamped[0]
            goal.velocity_scaling = TRIP_VELOCITY
            result = call(node, to_pose, goal, 'idle')
            if result is None:
                return 'goal refused'
            return '' if moved(result, 'idle') else result.message

        def ends(xyz, name, top_z, discard=False):
            x, y, z = xyz
            release = GHOST_RELEASE_M if name == 'place' and not discard else 0.0
            low = [x, y, z + lift_m + release]
            return low, [x, y, max(low[2] + approach_height_m, top_z)]

        def first_tilt(xyz, name, board_z, discard=False):
            """Return (tilt, top z): the first of GHOST_TRAVEL_M x TILTS_DEG that plans."""
            for travel in GHOST_TRAVEL_M:
                low, top = ends(xyz, name, board_z + travel, discard)
                for d in TILTS_DEG:
                    if line_ok(low, top, tilted(board['orientation'], xyz[0], xyz[1], d)):
                        return d, board_z + travel
            return None

        def at_discard(step, name):
            return name == 'place' and step.get('discard', False)

        is_open = [False]   # the gripper, as last set here: a pick after a place skips opening

        def grip(fraction):
            if fraction >= 1.0 and is_open[0]:
                return ''
            why = gripper(fraction)
            is_open[0] = fraction >= 1.0 and not why
            return why

        def visit(name, xyz, first, discard=False):
            """
            Over the square, down, the gripper, up; '' when done, else why it stopped.

            discard: the place at the discard spot, let go at the grasp height.
            """
            x, y, z = xyz
            first, top_z = first
            low, top = ends(xyz, name, top_z, discard)
            for deg in [first] + [d for d in TILTS_DEG if d != first]:
                q = tilted(board['orientation'], x, y, deg)
                if deg != first and not line_ok(low, top, q):   # first: checked already
                    continue
                say('   %s tilted %+d deg' % (name, deg))
                goal = MoveToPose.Goal()
                goal.target.header.frame_id = board['frame']
                p = goal.target.pose
                p.position.x, p.position.y, p.position.z = top
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
                goal.velocity_scaling = TRIP_VELOCITY
                result = call(node, to_pose, goal, 'over the ' + name)
                if result is None:
                    return 'goal refused'
                if not moved(result, 'over the ' + name):
                    if result.message.startswith('no plan'):
                        continue   # nothing moved: the next tilt
                    return 'over the square: ' + result.message
                # The real arm ends a fast trip still catching up (10 mm off, 2026-12-15): a line
                # down started then left the wrist 18 deg behind, and the controller aborted it.
                settled()
                if name == 'pick':
                    why = grip(1.0)
                    if why:
                        return 'open the gripper: ' + why
                result = line_to(x, y, low[2], q, 'down', DOWN_VELOCITY)
                if result is None:
                    return 'goal refused'
                if not moved(result, 'down'):
                    if 0.0 <= result.fraction < 0.999:
                        say('   down: %s: the next tilt' % result.message)
                        continue   # below min_fraction nothing moved
                    return 'down: ' + result.message
                settled()   # the gripper only once the arm stands still at the bottom
                why = grip(GHOST_CLOSE if name == 'pick' else 1.0)
                if why:
                    return 'the gripper: ' + why
                result = line_to(x, y, top[2], q, 'up', UP_VELOCITY)
                if result is None or not moved(result, 'up'):
                    return 'up: ' + (result.message if result else 'goal refused')
                return ''
            return 'no tilt of %s reaches it' % (list(TILTS_DEG),)

        # Every square checked before anything moves: a place that cannot be reached is refused
        # with the piece still on the board, and the arm does not stop to plan with the piece up
        # (the check took ~5 s there).
        firsts = {}
        for i, step in enumerate(steps, 1):
            for name in ('pick', 'place'):
                firsts[i, name] = first_tilt(step[name], name, step['board_z'][name],
                                             at_discard(step, name))
                if firsts[i, name] is None:
                    say('%d. %s: the %s: no tilt of %s reaches it, nothing moved'
                        % (i, step['what'], name, list(TILTS_DEG)))
                    return 1
        for i, step in enumerate(steps, 1):
            say('%d. %s (ghost) ...' % (i, step['what']))
            for name in ('pick', 'place'):
                why = visit(name, step[name], firsts[i, name], at_discard(step, name))
                if why:
                    say('   %s: %s' % (name, why))
                    return 1
            say('   done')
        why = to_idle()
        if why:
            say('idle pose: %s' % why)
            return 1
        return 0
    finally:
        node.destroy_node()
        if owner:
            rclpy.try_shutdown()


def serve(board_path):
    """Run the /chess_move action server (braco_interfaces/ChessMove) until shut down."""
    import threading

    import rclpy
    import yaml
    from rclpy.action import ActionServer, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

    from braco_interfaces.action import ChessMove

    rclpy.init()
    node = rclpy.create_node('chess_move_server')
    busy = threading.Lock()   # one move at a time

    def on_goal(request):
        if busy.locked():
            node.get_logger().warning('goal %r refused: a move runs' % request.move)
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(handle):
        goal, result = handle.request, ChessMove.Result()
        lines = []

        def out(text):
            text = text.strip()
            lines.append(text)
            node.get_logger().info(text)
            handle.publish_feedback(ChessMove.Feedback(stage=text))

        with busy:
            OUTPUT[0] = out
            try:
                with open(board_path) as f:   # read again: an edit counts from the next goal
                    board = parse_board(yaml.safe_load(f))
                steps = plan(board, parse_move(goal.move, goal.captured or None))
                for i, step in enumerate(steps, 1):
                    out(format_step(i, step, board['frame']))
                if goal.ghost:
                    lift_m = goal.ghost_lift_m if goal.ghost_lift_m > 0.0 else ghost_lift(board)
                    code = run_ghost(board, steps, board['approach_height_m'], lift_m)
                else:
                    code = run(board, steps, board['approach_height_m'])
            except (OSError, ValueError, yaml.YAMLError) as e:   # refused before any motion
                out('refused: %s' % e)
                code = 1
            finally:
                OUTPUT[0] = print
        result.success = code == 0
        result.message = lines[-1] if lines else ''
        if result.success:
            handle.succeed()
        else:
            handle.abort()
        return result

    ActionServer(node, ChessMove, 'chess_move', execute_callback=execute, goal_callback=on_goal,
                 callback_group=ReentrantCallbackGroup())
    executor = MultiThreadedExecutor()   # its own: the moves spin the global one
    executor.add_node(node)
    node.get_logger().info('/chess_move ready, board %s' % board_path)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def ghost_lift(board):
    """Return the --ghost low point's height over the grasp: the file's ghost_lift_m, or 18 mm."""
    return GHOST_LIFT_M if board.get('ghost_lift_m') is None else board['ghost_lift_m']


def default_board():
    """Return the path of the installed config/chessboard.yaml."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('braco_mission'), 'config', 'chessboard.yaml')


def main():
    """Parse the command line, show the plan and play it."""
    import yaml
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(prog='chess_move', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('move', nargs='?', help='[piece]<from>[x]<to>, e.g. d7d5, Ng8f6, d5xe4')
    parser.add_argument('--captured', help='the taken piece of a capture: p n b r q k')
    parser.add_argument('--board', help='chessboard YAML (default: config/chessboard.yaml)')
    parser.add_argument('--dry-run', action='store_true', help='show the plan, move nothing')
    parser.add_argument('--yes', action='store_true', help='do not ask before moving the arm')
    parser.add_argument('--ghost', action='store_true',
                        help='the motion and the gripper only, no grasp check (demonstration)')
    parser.add_argument('--ghost-lift-mm', type=float, default=None,
                        help='--ghost: low point this far above the grasp height (default: '
                        "the file's ghost_lift_m, else %g)" % (GHOST_LIFT_M * 1000))
    parser.add_argument('--serve', action='store_true',
                        help='no move: serve the /chess_move action (braco_interfaces/ChessMove)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.serve:
        return serve(args.board or default_board())
    if args.move is None:
        parser.error('a move, or --serve')
    try:
        with open(args.board or default_board()) as f:
            board = parse_board(yaml.safe_load(f))
        steps = plan(board, parse_move(args.move, args.captured))
    except (OSError, ValueError, yaml.YAMLError) as e:
        parser.error(str(e))
    for i, step in enumerate(steps, 1):
        print(format_step(i, step, board['frame']))
    if args.dry_run:
        return 0
    if not args.yes and input('The arm moves now. Continue? [y/N] ').strip().lower() != 'y':
        print('nothing moved')
        return 1
    if args.ghost:
        lift_m = ghost_lift(board) if args.ghost_lift_mm is None else args.ghost_lift_mm / 1000
        return run_ghost(board, steps, board['approach_height_m'], lift_m)
    return run(board, steps, board['approach_height_m'])


if __name__ == '__main__':
    sys.exit(main())
