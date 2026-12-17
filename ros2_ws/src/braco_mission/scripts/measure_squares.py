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
Measure the chessboard square by square: the tcp on each centre, written to chessboard.yaml.

  ros2 run braco_mission measure_squares.py                 # every square, rank 8 first
  ros2 run braco_mission measure_squares.py --missing       # only the squares not in the file
  ros2 run braco_mission measure_squares.py e4 d5           # only these (again)

It does not move the arm. For each square it names, put the tcp on the square's centre (the
joystick of the web page), fingers closed, tool pointing down, touching the board, and press
Enter: it reads base_link -> tcp SAMPLES times and keeps the median. If the readings spread more
than STILL_M, the arm was still moving: it reads again. Each square is written to `squares:` in
chessboard.yaml at once, so a stop halfway loses nothing. s skips a square, q stops.

The squares are walked rank by rank, rank 8 (nearest the arm) first, back and forth along the
files, so the tcp goes to the square beside. A square in `squares:` is used by chess_move as it
is, in place of the corners and offset_m. Once all 64 are in, ghost_lift_m is set to
TIP_LIFT_M: the board is then where the real tip touches it (the camera plate is in the model).
"""

import argparse
import os
import re
import statistics
import sys

SAMPLES = 10           # tf readings per square; the median is kept
STILL_M = 0.001        # readings spread more than this: the arm was moving
TIP_LIFT_M = 0.002     # ghost_lift_m once every square is measured where the real tip touches
FILES = 'abcdefgh'


def walk(arm_plays='black'):
    """Return the 64 square names, nearest rank to the arm first, back and forth along files."""
    ranks = '87654321' if arm_plays == 'black' else '12345678'
    order = []
    for i, rank in enumerate(ranks):
        files = FILES if i % 2 == 0 else FILES[::-1]
        order += [f + rank for f in files]
    return order


def median_point(readings):
    """Return the per-coordinate median of [x, y, z] readings, and their largest spread."""
    p = [statistics.median(r[i] for r in readings) for i in range(3)]
    spread = max(max(r[i] for r in readings) - min(r[i] for r in readings) for i in range(3))
    return p, spread


def write_square(text, name, point, order, lift_m=TIP_LIFT_M):
    """
    Return chessboard.yaml's text with `name` at `point` in its `squares:` block.

    The block is written again in board order (`order`); the other lines stay. It is added at
    the end of the file if there is none. Once all of `order` are in it, ghost_lift_m is set to
    lift_m.
    """
    block = re.search(r'(?m)^squares:.*\n(  .*\n)*', text)
    squares = {}
    if block is not None:
        for m in re.finditer(r'(?m)^  ([a-h][1-8]): \[([^\]]*)\]', block.group(0)):
            squares[m.group(1)] = m.group(2)
    squares[name] = '%.4f, %.4f, %.4f' % tuple(point)
    lines = 'squares:\n' + ''.join('  %s: [%s]\n' % (k, squares[k])
                                   for k in order if k in squares)
    if block is None:
        text = text.rstrip('\n') + '\n\n' + lines
    else:
        text = text[:block.start()] + lines + text[block.end():]
    if all(k in squares for k in order):
        lift = 'ghost_lift_m: %.4f' % lift_m
        text, n = re.subn(r'(?m)^ghost_lift_m: .*$', lift, text)
        if n == 0:
            text = text.rstrip('\n') + '\n\n' + lift + '\n'
    return text


def read_tcp(node, tf, frame, samples=SAMPLES):
    """Return `samples` readings of the tcp in `frame`, about 0.1 s apart; None if no tf."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time

    readings = []
    for _ in range(samples * 20):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = tf.lookup_transform(frame, 'tcp', Time(), timeout=Duration(seconds=0.0))
        except Exception:   # noqa: BLE001 - no tf yet: keep spinning
            continue
        v = t.transform.translation
        readings.append([v.x, v.y, v.z])
        if len(readings) == samples:
            return readings
    return None


def main():
    """Parse the command line, then measure the squares one by one."""
    import yaml
    from rclpy.utilities import remove_ros_args

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import chess_move

    parser = argparse.ArgumentParser(prog='measure_squares', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('squares', nargs='*', help='only these squares (default: all 64)')
    parser.add_argument('--missing', action='store_true',
                        help='only the squares not yet in the file')
    parser.add_argument('--board', help='chessboard.yaml (default: the installed one)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    path = os.path.realpath(args.board or chess_move.default_board())   # the source file
    with open(path) as f:
        text = f.read()
    try:
        data = yaml.safe_load(text)
        board = chess_move.parse_board(data)
        for name in args.squares:
            chess_move.parse_square(name)
    except ValueError as e:
        print('%s: %s' % (path, e))
        return 2
    order = walk(data.get('arm_plays', 'black'))
    todo = [s for s in order if s in args.squares] if args.squares else order
    if args.missing:
        todo = [s for s in todo if s not in board['squares']]
    if not todo:
        print('nothing to measure: all in %s' % path)
        return 0

    import rclpy
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('measure_squares')
    tf = Buffer()
    TransformListener(tf, node)
    print('%d squares, into %s. Tcp on the centre, closed, pointing down, touching the board.'
          % (len(todo), path))
    done = 0
    try:
        for i, name in enumerate(todo):
            while True:
                answer = input('[%d/%d] %s: Enter to read, s skip, q stop: '
                               % (i + 1, len(todo), name)).strip().lower()
                if answer in ('s', 'q'):
                    break
                readings = read_tcp(node, tf, board['frame'])
                if readings is None:
                    print('  no tf %s -> tcp: is the arm (real) up?' % board['frame'])
                    continue
                p, spread = median_point(readings)
                if spread > STILL_M:
                    print('  spread %.1f mm: the arm was moving, again' % (spread * 1000))
                    continue
                old = chess_move.square_centre(board, name)
                print('  %s: [%.4f, %.4f, %.4f]   was %+.1f %+.1f %+.1f mm   spread %.1f mm'
                      % (name, *p, *((p[k] - old[k]) * 1000 for k in range(3)),
                         spread * 1000))
                with open(path) as f:
                    text = f.read()
                with open(path, 'w') as f:
                    f.write(write_square(text, name, p, order))
                board['squares'][name] = p
                done += 1
                break
            if answer == 'q':
                break
        left = [s for s in order if s not in board['squares']]
        print('%d written; %s' % (done, 'all 64 in, ghost_lift_m %.3f' % TIP_LIFT_M
                                  if not left else '%d not measured: %s'
                                  % (len(left), ' '.join(left))))
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
