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

A move is [piece]<from>[x]<to>: the piece is p n b r q k (any case, default p, a pawn); x means a
capture, and --captured says which piece is taken. A capture first moves the taken piece to the
board's discard spot, then plays the move. The script does not know where the pieces are: it moves
what is on the squares it is given.

The square centres come from config/chessboard.yaml of braco_mission (bilinear from the 4 measured
corner squares); each pick and place is one /pick_and_place goal in the board's frame, the tcp
the piece's grasp height above the board. Needs the move_to_pose node running
(move_to_pose.launch.py).

The tool cannot point straight down over the whole board: near the base (rank 8) the wrist folds
onto link2, and the far corners (rank 1) are out of reach. So each pick and place is tilted about
the board's tangent, by the first angle of TILTS_DEG whose line down MoveIt plans in full
(/compute_ik at the approach height from LINE_SEEDS seeds, then /compute_cartesian_path down to
the grasp, collisions on; planning only, nothing moves): 0 deg in the middle,
+ (tip towards the base, wrist out) near it, - far from it.

The arm moves: on the real arm follow docs/guides/safety.md section 9, with a hand near the power.
It shows the plan and asks before moving; --yes skips the question, --dry-run only shows it.

--ghost plays the motion only, for a demonstration: over the from square, down, close the gripper,
up, over the to square, down, open it, up, with /move_to_pose, /move_cartesian and the gripper
directly: no /pick_and_place, so no grasp check. The low point is --ghost-lift-mm (default 10)
above the piece's grasp height. The gripper: on the real arm (/arm/set_gripper present) it can
only open or close fully; in Gazebo it closes to GHOST_CLOSE (0 closed .. 1 open), not fully.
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
# Tilts tried for each pick and place, in order: straight down first, then more and more tilted
TILTS_DEG = (0, 10, -10, 20, -20, 30, -30)
GHOST_LIFT_M = 0.010   # --ghost: the low point this far above the grasp height
GHOST_CLOSE = 0.4      # --ghost in Gazebo: close to this fraction, 0 closed .. 1 open
# Gazebo's gripper (braco_mission's gripper defaults): the master joint at fraction 1 and 0
SIM_GRIPPER_JOINT, SIM_OPEN_RAD, SIM_CLOSED_RAD = 'gripper_controller', 0.15, -0.74
REAL_GRIPPER_SETTLE_S = 1.5   # the real gripper still moves after /arm/set_gripper answers
LINE_SEEDS = 3   # a tilt is kept when the line down plans from this many IK solutions at the top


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
    return {
        'frame': str(data['frame']),
        'corners': {k: _point(v, 'corners.' + k) for k, v in corners.items()},
        'orientation': [float(v) for v in q],
        'approach_height_m': _positive(data['approach_height_m'], 'approach_height_m'),
        'pieces': {k: _positive((v or {}).get('grasp_height_m'), 'pieces.%s.grasp_height_m' % k)
                   for k, v in pieces.items()},
        'discard': None if discard is None else _point(discard, 'discard'),
    }


def square_centre(board, square):
    """Return [x, y, z] of a square's centre (a name or (file, rank)), where the tcp touches it."""
    file, rank = parse_square(square) if isinstance(square, str) else square
    square_name(file, rank)   # range check of an index
    u, v = file / 7.0, rank / 7.0   # the corner squares' centres are at 0 and 7
    c = board['corners']
    return [(1 - u) * (1 - v) * c['a1'][i] + u * (1 - v) * c['h1'][i]
            + (1 - u) * v * c['a8'][i] + u * v * c['h8'][i] for i in range(3)]


def matrix(board):
    """Return the 8x8 matrix [file][rank] -> [x, y, z] of the square centres."""
    return [[square_centre(board, (f, r)) for r in range(8)] for f in range(8)]


def grasp_point(board, square, piece):
    """Return the tcp position to grasp (or release) `piece` on `square`."""
    x, y, z = square_centre(board, square)
    return [x, y, z + board['pieces'][piece]]


def plan(board, move):
    """
    Return the pick-and-place steps of a move: dicts with what, pick and place ([x, y, z]).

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
            'place': list(board['discard']),
        })
    steps.append({
        'what': '%s %s -> %s' % (PIECE_NAMES[move['piece']], move['from'], move['to']),
        'pick': grasp_point(board, move['from'], move['piece']),
        'place': grasp_point(board, move['to'], move['piece']),
    })
    return steps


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

    IK at `top` from LINE_SEEDS seeds (the current state, then random joints); from each solution
    /compute_cartesian_path must plan the whole line to `low`. Collisions on.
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
            r.timeout.nanosec = 200_000_000
            if seed:
                r.robot_state.joint_state.name = joints
                r.robot_state.joint_state.position = [rng.uniform(-2.5, 2.5) for _ in joints]
            solution = ask(ik, request)
            if solution.error_code.val != MoveItErrorCodes.SUCCESS:
                return False
            down = GetCartesianPath.Request()
            down.header.frame_id = frame
            down.start_state = solution.solution
            down.group_name, down.link_name = 'arm', 'tcp'
            down.waypoints = [pose(low, q)]
            down.max_step = 0.005
            down.avoid_collisions = True
            if ask(cartesian, down).fraction < 0.999:
                return False
        return True

    return (ik, cartesian), line_ok


def call(node, client, goal, label):
    """Send one action goal, print its feedback stages; return the result or None if refused."""
    import rclpy

    def feedback(f):
        print('   ', label, f.feedback.stage)

    sent = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, sent)
    handle = sent.result()
    if not handle.accepted:
        print('   refused: another goal is running')
        return None
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done)
    return done.result().result


def run(board, steps, approach_height_m):
    """Send each step as a /pick_and_place goal; return 0 when all succeed, else 1."""
    import rclpy
    from braco_interfaces.action import PickAndPlace
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node('chess_move')
    client = ActionClient(node, PickAndPlace, 'pick_and_place')
    services, line_ok = line_checker(node, board['frame'])
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print('no /pick_and_place: is braco_mission move_to_pose.launch.py running?')
            return 1
        if not all(c.wait_for_service(timeout_sec=10.0) for c in services):
            print('no /compute_ik or /compute_cartesian_path: is MoveIt (move_group) running?')
            return 1
        for i, step in enumerate(steps, 1):
            goal = PickAndPlace.Goal()
            print('%d. %s ...' % (i, step['what']))
            for name, end, xyz in (('pick', goal.pick, step['pick']),
                                   ('place', goal.place, step['place'])):
                choice = choose_tilt(line_ok, board['orientation'], xyz, approach_height_m)
                if choice is None:
                    print('   no tilt of %s reaches the %s at %s: nothing moved for this step'
                          % (list(TILTS_DEG), name, xyz))
                    return 1
                print('   %s tilted %+d deg' % (name, choice[0]))
                end.header.frame_id = board['frame']
                end.pose.position.x, end.pose.position.y, end.pose.position.z = xyz
                o = end.pose.orientation
                o.x, o.y, o.z, o.w = choice[1]
            goal.approach_height_m = approach_height_m
            result = call(node, client, goal, '')
            if result is None:
                return 1
            if not result.success:
                print('   failed at %s: %s' % (result.failed_stage or '?', result.message))
                return 1
            print('   done: pick error %.1f mm, place error %.1f mm' % (
                result.pick_position_error_m * 1000, result.place_position_error_m * 1000))
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def gripper_mover(node):
    """
    Return move(fraction) -> message ('' when done): the real arm's /arm/set_gripper if present.

    The real gripper only opens (fraction 1) or closes fully (anything under 1); Gazebo's goes to
    the fraction.
    """
    import time

    import rclpy
    from control_msgs.action import ParallelGripperCommand
    from rclpy.action import ActionClient
    from std_srvs.srv import SetBool

    real = node.create_client(SetBool, 'arm/set_gripper')
    if real.wait_for_service(timeout_sec=2.0):
        print('gripper: the real arm (/arm/set_gripper, open or fully closed only)')

        def move_real(fraction):
            future = real.call_async(SetBool.Request(data=fraction < 1.0))
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            if future.result() is None:
                return 'arm_driver did not answer'
            if not future.result().success:
                return future.result().message
            time.sleep(REAL_GRIPPER_SETTLE_S)
            return ''
        return move_real

    sim = ActionClient(node, ParallelGripperCommand, 'gripper_action_controller/gripper_cmd')
    if not sim.wait_for_server(timeout_sec=5.0):
        return None
    print('gripper: Gazebo (gripper_action_controller)')

    def move_sim(fraction):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [SIM_GRIPPER_JOINT]
        goal.command.position = [fraction * SIM_OPEN_RAD + (1 - fraction) * SIM_CLOSED_RAD]
        result = call(node, sim, goal, 'gripper')
        return '' if result is not None else 'gripper goal refused'
    return move_sim


def run_ghost(board, steps, approach_height_m, lift_m):
    """Play the steps' motion only (no gripper); return 0 when all succeed, else 1."""
    import rclpy
    from braco_interfaces.action import MoveCartesian, MoveToPose
    from geometry_msgs.msg import Pose
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node('chess_move')
    to_pose = ActionClient(node, MoveToPose, 'move_to_pose')
    line = ActionClient(node, MoveCartesian, 'move_cartesian')
    services, line_ok = line_checker(node, board['frame'])
    try:
        for name, c in (('/move_to_pose', to_pose), ('/move_cartesian', line)):
            if not c.wait_for_server(timeout_sec=10.0):
                print('no %s: is braco_mission move_to_pose.launch.py running?' % name)
                return 1
        if not all(c.wait_for_service(timeout_sec=10.0) for c in services):
            print('no /compute_ik or /compute_cartesian_path: is MoveIt (move_group) running?')
            return 1
        gripper = gripper_mover(node)
        if gripper is None:
            print('no gripper: neither /arm/set_gripper nor gripper_action_controller')
            return 1

        def line_to(x, y, z, label):
            move = MoveCartesian.Goal()
            move.header.frame_id = board['frame']
            w = Pose()   # orientation all 0: keep the tilt
            w.position.x, w.position.y, w.position.z = x, y, z
            move.waypoints.append(w)
            return call(node, line, move, label)

        def visit(name, xyz):
            """Over the square, down, the gripper, up; '' when done, else why it stopped."""
            x, y, z = xyz
            low = [x, y, z + lift_m]
            top = [x, y, low[2] + approach_height_m]
            for deg in TILTS_DEG:
                q = tilted(board['orientation'], x, y, deg)
                if not line_ok(low, top, q):
                    continue
                print('   %s tilted %+d deg' % (name, deg))
                goal = MoveToPose.Goal()
                goal.target.header.frame_id = board['frame']
                p = goal.target.pose
                p.position.x, p.position.y, p.position.z = top
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
                result = call(node, to_pose, goal, 'over the ' + name)
                if result is None:
                    return 'goal refused'
                if not result.success:
                    if result.message.startswith('no plan'):
                        continue   # nothing moved: the next tilt
                    return 'over the square: ' + result.message
                if name == 'pick':
                    why = gripper(1.0)
                    if why:
                        return 'open the gripper: ' + why
                result = line_to(x, y, low[2], 'down')
                if result is None:
                    return 'goal refused'
                if not result.success:
                    if 0.0 <= result.fraction < 0.999:
                        print('   the line down does not plan from here: the next tilt')
                        continue   # below min_fraction nothing moved
                    return 'down: ' + result.message
                why = gripper(GHOST_CLOSE if name == 'pick' else 1.0)
                if why:
                    return 'the gripper: ' + why
                result = line_to(x, y, top[2], 'up')
                if result is None or not result.success:
                    return 'up: ' + (result.message if result else 'goal refused')
                return ''
            return 'no tilt of %s reaches it' % (list(TILTS_DEG),)

        for i, step in enumerate(steps, 1):
            print('%d. %s (ghost) ...' % (i, step['what']))
            for name in ('pick', 'place'):
                why = visit(name, step[name])
                if why:
                    print('   %s: %s' % (name, why))
                    return 1
            print('   done')
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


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
    parser.add_argument('move', help='[piece]<from>[x]<to>, e.g. d7d5, Ng8f6, d5xe4')
    parser.add_argument('--captured', help='the taken piece of a capture: p n b r q k')
    parser.add_argument('--board', help='chessboard YAML (default: config/chessboard.yaml)')
    parser.add_argument('--dry-run', action='store_true', help='show the plan, move nothing')
    parser.add_argument('--yes', action='store_true', help='do not ask before moving the arm')
    parser.add_argument('--ghost', action='store_true',
                        help='the motion only: no gripper, no grasp check (demonstration)')
    parser.add_argument('--ghost-lift-mm', type=float, default=GHOST_LIFT_M * 1000,
                        help='--ghost: low point this far above the grasp height (default 10)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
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
        return run_ghost(board, steps, board['approach_height_m'], args.ghost_lift_mm / 1000)
    return run(board, steps, board['approach_height_m'])


if __name__ == '__main__':
    sys.exit(main())
