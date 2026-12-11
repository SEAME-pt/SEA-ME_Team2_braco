#!/usr/bin/env python3
"""Can the gripper value be read (GET_GRIPPER_VALUE, 0x65), and does it tell a held object?

THE GRIPPER MOVES; the arm does not. The port has a single owner: run it with arm_driver STOPPED
(make down, which parks the arm first). It asks for ENTER before every motion of the gripper.

    python3 gripper_read.py                # 3 cycles of open / closed empty / closed on the object
    python3 gripper_read.py --read-only    # only reads, where the gripper is: nothing moves
    python3 gripper_read.py --type 1       # the request names the gripper type (1: adaptive)
    python3 gripper_read.py --lost 40      # are commands lost when a read follows them at once?

After each command it samples the value for --settle-s (when does the gripper stop?), then takes
-n reads at rest. Prints one row per state: the values, the raw data bytes and the read times. The
reply's format is not documented, so the raw bytes are shown next to the decoded value.
"""

import argparse
import sys
import time
from collections import Counter

from serial_rtt import open_exclusive
from stats import percentile

GET_GRIPPER_VALUE = 0x65
SET_GRIPPER_STATE = 0x66
OPEN, CLOSE = 0, 1
HALF = 50  # --lost, nothing between the fingers: under it closed (1), over it open (98)
REPLY_TIMEOUT_S = 0.5  # as mycobot.cpp (REPLY_TIMEOUT): long, to see how late a reply can come
STATES = ('open', 'closed, empty', 'closed, object')


def frame(cmd, data=()):
    """FE FE <len = data + 2> <cmd> <data...> FA."""
    return bytes([0xFE, 0xFE, len(data) + 2, cmd, *data, 0xFA])


def find_data(buf, cmd):
    """The data bytes of the first complete reply to `cmd` in `buf`, None if there is none yet."""
    for i in range(len(buf) - 4):
        if buf[i] != 0xFE or buf[i + 1] != 0xFE or buf[i + 3] != cmd:
            continue
        end = i + 2 + buf[i + 2]  # the footer: `len` counts the command and the footer
        # len 2 has no data: an echo of the request, not a reply
        if buf[i + 2] > 2 and end < len(buf) and buf[end] == 0xFA:
            return bytes(buf[i + 4 : end])
    return None


def decode(data):
    """The value in the data bytes, as pymycobot 4.0.7 reads them; None for any other length."""
    if len(data) == 1:
        return data[0]
    if len(data) in (2, 3):  # int16, big-endian; of three bytes the first is skipped
        return int.from_bytes(data[-2:], 'big', signed=True)
    return None


def read_value(port, request):
    """One read: (data bytes or None, time in ms, everything received)."""
    port.reset_input_buffer()  # a late reply to the previous read must not answer this one
    start = time.perf_counter()
    port.write(request)
    port.flush()
    buf, data = bytearray(), None
    while data is None and time.perf_counter() - start < REPLY_TIMEOUT_S:
        buf += port.read(port.in_waiting or 1)
        data = find_data(buf, GET_GRIPPER_VALUE)
    return data, (time.perf_counter() - start) * 1000.0, bytes(buf)


class Samples:
    """The reads of one state, over all the cycles."""

    def __init__(self):
        self.values, self.raw, self.times_ms, self.failed = [], Counter(), [], 0

    def add(self, data, ms):
        if data is None:
            self.failed += 1
            return
        self.raw[data.hex(' ')] += 1
        self.times_ms.append(ms)
        value = decode(data)
        if value is not None:
            self.values.append(value)

    def row(self, name):
        reads = len(self.times_ms)
        v = sorted(self.values)
        values = f'{v[0]} | {percentile(v, 0.50)} | {v[-1]}' if v else '- | - | -'
        t = sorted(self.times_ms)
        times = f'{percentile(t, 0.50):.1f} | {t[-1]:.1f}' if t else '- | -'
        raw = ', '.join(f'`{r}` x{n}' for r, n in self.raw.most_common(3)) or '-'
        return f'| {name} | {reads} | {self.failed} | {values} | {times} | {raw} |'


def take(port, request, n, samples):
    for _ in range(n):
        data, ms, buf = read_value(port, request)
        if data is None and samples.failed == 0:
            print(f'  first failed read, {len(buf)} bytes: {buf.hex(" ") or "(nothing)"}')
        samples.add(data, ms)
        time.sleep(0.005)


def move(port, request, state, speed, settle_s):
    """Open or close, and print the value about every 100 ms until `settle_s`."""
    port.write(frame(SET_GRIPPER_STATE, (state, speed)))
    port.flush()
    start, trace = time.perf_counter(), []
    while (t := time.perf_counter() - start) < settle_s:
        data, _, _ = read_value(port, request)
        value = decode(data) if data is not None else None
        trace.append(f'{t:.1f}s:{"-" if value is None else value}')
        time.sleep(0.1)
    print('  ' + ' '.join(trace))


def cycle(port, request, args, samples):
    """Open, closed empty, open, closed on the object, open: the person confirms each motion."""

    def go(state, prompt):
        input(f'{prompt} ENTER to {"close" if state == CLOSE else "open"}: ')
        move(port, request, state, args.speed, args.settle_s)

    go(OPEN, 'Fingers and objects away from the gripper.')
    take(port, request, args.n, samples['open'])
    go(CLOSE, 'Nothing between the fingers.')
    take(port, request, args.n, samples['closed, empty'])
    go(OPEN, 'Keep clear.')
    go(CLOSE, 'Gripper still: put the object between the fingers, on a support, then hands away.')
    take(port, request, args.n, samples['closed, object'])
    go(OPEN, 'Object supported, hands away.')


def count_lost(port, request, args, gap_ms, moves):
    """Send `moves` commands, each with a read `gap_ms` after it: (commands lost, reads lost).

    Each command asks for the end where the gripper is not, so a lost one shows: the value stays.
    """
    data, _, _ = read_value(port, request)
    if data is None:
        sys.exit('no valid reply: is arm_driver stopped and the Atom on?')
    closed = decode(data) < HALF
    lost = no_reply = 0
    for _ in range(moves):
        port.write(frame(SET_GRIPPER_STATE, (OPEN if closed else CLOSE, args.speed)))
        port.flush()
        time.sleep(gap_ms / 1000.0)
        data, _, _ = read_value(port, request)
        no_reply += data is None
        time.sleep(args.settle_s)
        data, _, _ = read_value(port, request)
        if data is None:
            sys.exit('no reply with the gripper at rest: the result would not mean anything')
        now_closed = decode(data) < HALF
        lost += now_closed == closed
        closed = now_closed
    return lost, no_reply


def lost_test(port, request, args):
    print('| gap ms | commands | commands lost | reads after them with no reply |')
    print('|---|---|---|---|')
    for gap_ms in args.gaps_ms:
        lost, no_reply = count_lost(port, request, args, gap_ms, args.lost)
        print(f'| {gap_ms:g} | {args.lost} | {lost} | {no_reply} |', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--port', default='/dev/ttyTHS1')
    ap.add_argument('--baud', type=int, default=1_000_000)
    ap.add_argument('-n', type=int, default=100, help='reads at rest, per state and cycle')
    ap.add_argument('--cycles', type=int, default=3)
    ap.add_argument('--speed', type=int, default=50, help="1..100; 50 is arm_driver's")
    ap.add_argument('--settle-s', type=float, default=3.0, help='sampling time after a command')
    ap.add_argument('--type', type=int, help='gripper type sent in the request (default: none)')
    ap.add_argument('--read-only', action='store_true', help='read where it is, move nothing')
    ap.add_argument(
        '--lost', type=int, metavar='N', help='N commands per gap, nothing between the fingers'
    )
    ap.add_argument('--gaps-ms', type=float, nargs='+', default=[0.0, 25.0], help='with --lost')
    args = ap.parse_args()
    if not 1 <= args.speed <= 100:
        ap.error('--speed must be 1..100')

    request = frame(GET_GRIPPER_VALUE, () if args.type is None else (args.type,))
    names = ('as it is',) if args.read_only else STATES
    samples = {name: Samples() for name in names}
    with open_exclusive(args.port, args.baud) as port:
        time.sleep(1.0)  # the Atom needs a moment after the port opens (as zero.cpp / park.cpp)
        if args.lost:
            print('The gripper opens and closes BY ITSELF until the end (Ctrl+C stops it).')
            try:
                input('Nothing between the fingers, hands away. ENTER to start: ')
                lost_test(port, request, args)
            except (KeyboardInterrupt, EOFError):
                print('\ninterrupted: the gripper ends its last motion')
            return
        try:
            if args.read_only:
                take(port, request, args.n, samples['as it is'])
            else:
                for i in range(args.cycles):
                    print(f'--- cycle {i + 1} of {args.cycles}')
                    cycle(port, request, args, samples)
        except (KeyboardInterrupt, EOFError):
            print('\ninterrupted: the gripper stays where it is')

    print(f'\nrequest {request.hex(" ")}, speed {args.speed}')
    print('| state | reads | failed | min | p50 | max | p50 ms | max ms | raw data bytes |')
    print('|---|---|---|---|---|---|---|---|---|')
    for name, s in samples.items():
        print(s.row(name))
    if not any(s.times_ms for s in samples.values()):
        sys.exit('no valid reply: is arm_driver stopped and the Atom on?')


if __name__ == '__main__':
    main()
