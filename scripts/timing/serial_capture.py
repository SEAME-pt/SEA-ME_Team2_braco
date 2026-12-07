#!/usr/bin/env python3
"""Serial capture proxy: arm_driver <-> pseudo-terminal <-> /dev/ttyTHS1, logging GET_SERVO_TEMPS.

The reply to GET_SERVO_TEMPS (0xE5) has no checksum, and a temperature outside 1..99 C sometimes
arrives. This proxy sits between arm_driver and the real port and writes every temperature reply
exactly as it came off the wire, so the bytes can be compared with what arm_driver logged:

  * a well-formed frame (FE FE len E5 ... FA) with a value outside the range: the Atom sent it
    so (a servo answered wrong or not at all), or one byte flipped with the framing intact
    (`flip` names the joint whose value differs from its last good one by one bit)
  * bytes that are not part of any frame (`junk`), or a frame that does not close: the serial
    link corrupted it

It forwards every byte unchanged in both directions; only arm->driver bytes are parsed.

Run it in the system container (it holds the port and arm_driver), with the arm at a safe pose
and a person next to it (docs/guides/safety.md). The port has one owner, so arm_driver lets go
of it first (deactivating the driver stops the arm):

    docker exec -it braco-real-1 ros_entrypoint.sh bash          # make shell is the dev container
    ros2 lifecycle set /arm_driver deactivate && ros2 lifecycle set /arm_driver cleanup
    python3 /opt/braco/scripts/timing/serial_capture.py --minutes 60 &
    ros2 param set /arm_driver port /tmp/braco-capture
    ros2 lifecycle set /arm_driver configure && ros2 lifecycle set /arm_driver activate

To end: deactivate and clean up arm_driver, stop the proxy (Ctrl+C or --minutes), set `port`
back to /dev/ttyTHS1, configure and activate (or make restart). The log goes to
/ws/bags/serial-capture/ (ros2_ws/bags/serial-capture on the host); the last line is a summary.
"""

import argparse
import datetime
import fcntl
import os
import select
import signal
import sys
import termios
import time
import tty

HEADER = 0xFE
FOOTER = 0xFA
GET_SERVO_TEMPS = 0xE5
PLAUSIBLE_MIN_C = 1  # as mycobot.hpp (TEMP_PLAUSIBLE_MIN_C / TEMP_PLAUSIBLE_MAX_C)
PLAUSIBLE_MAX_C = 99


def split_frames(buf):
    """Split `buf` into (frames, junk, rest).

    frames: (cmd, data) of every complete FE FE len cmd data FA frame, in order.
    junk:   the bytes that belong to no frame (before a header, or a header that never closed).
    rest:   the tail that may still become a frame when more bytes arrive.
    """
    frames, junk = [], bytearray()
    i = 0
    while i < len(buf):
        if buf[i] != HEADER or (i + 1 < len(buf) and buf[i + 1] != HEADER):
            junk.append(buf[i])
            i += 1
            continue
        if i + 3 >= len(buf):
            break  # header seen, length or command not yet
        length = buf[i + 2]
        footer = i + 2 + length
        if length < 2:
            junk.append(buf[i])
            i += 1
            continue
        if footer >= len(buf):
            break  # not complete yet
        if buf[footer] != FOOTER:
            junk.append(buf[i])  # no footer where the length says: not a frame
            i += 1
            continue
        frames.append((buf[i + 3], bytes(buf[i + 4 : footer])))
        i = footer + 1
    return frames, bytes(junk), bytes(buf[i:])


def decode_temps(data):
    """The six temperatures of a GET_SERVO_TEMPS reply, or None for an unknown format."""
    if len(data) == 6:
        return list(data)
    if len(data) == 12:
        return [int.from_bytes(data[2 * j : 2 * j + 2], 'big', signed=True) for j in range(6)]
    return None


def classify(temps, last_good):
    """'ok', 'unknown-format', or 'implausible' plus the hints that point at the cause."""
    if temps is None:
        return 'unknown-format'
    bad = [j for j, c in enumerate(temps) if not PLAUSIBLE_MIN_C <= c <= PLAUSIBLE_MAX_C]
    if not bad:
        return 'ok'
    hints = []
    for j in bad:
        if temps[j] == 0:
            hints.append(f'J{j + 1}=0 no-answer')
        elif last_good and bin((temps[j] ^ last_good[j]) & 0xFFFF).count('1') == 1:
            hints.append(f'J{j + 1}={temps[j]} flip(was {last_good[j]})')
        else:
            hints.append(f'J{j + 1}={temps[j]}')
    return 'implausible ' + ' '.join(hints)


class Capture:
    """Parses the arm's bytes and writes one log line per temperature reply."""

    def __init__(self, out):
        self.out = out
        self.buf = b''
        self.last_good = None
        self.counts = {'replies': 0, 'ok': 0, 'implausible': 0, 'unknown-format': 0, 'junk': 0}

    def feed(self, chunk, stamp):
        frames, junk, self.buf = split_frames(self.buf + chunk)
        if junk:
            self.counts['junk'] += len(junk)
            self.write(stamp, 'junk', junk.hex(' '))
        for cmd, data in frames:
            if cmd != GET_SERVO_TEMPS:
                continue
            temps = decode_temps(data)
            verdict = classify(temps, self.last_good)
            self.counts['replies'] += 1
            self.counts[verdict.split(' ')[0]] += 1
            if verdict == 'ok':
                self.last_good = temps
            self.write(stamp, verdict, data.hex(' '))

    def write(self, stamp, what, hexbytes):
        self.out.write(f'{stamp}\t{what}\t{hexbytes}\n')

    def summary(self):
        return 'summary\t' + ' '.join(f'{k}={v}' for k, v in self.counts.items())


def open_port(path, baud):
    """The real port, raw, like mycobot.cpp opens it (exclusive)."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, termios.TIOCEXCL)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    speed = getattr(termios, f'B{baud}')
    attrs[4] = attrs[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def write_all(fd, data):
    """Write all of `data` to a non-blocking fd."""
    while data:
        try:
            n = os.write(fd, data)
        except BlockingIOError:
            select.select([], [fd], [], 0.1)
            continue
        data = data[n:]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--baud', type=int, default=1000000)
    parser.add_argument('--link', default='/tmp/braco-capture', help='path arm_driver opens')
    parser.add_argument('--dir', default='/ws/bags/serial-capture')
    parser.add_argument('--minutes', type=float, default=0, help='stop after this long; 0: never')
    args = parser.parse_args()

    port = open_port(args.port, args.baud)
    master, slave = os.openpty()
    tty.setraw(master)
    if os.path.lexists(args.link):
        os.unlink(args.link)
    os.symlink(os.ttyname(slave), args.link)

    os.makedirs(args.dir, exist_ok=True)
    name = datetime.datetime.now().strftime('temps-%Y-%m-%d-%H%M%S.log')
    path = os.path.join(args.dir, name)
    stop = {'now': False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.update(now=True))
    end = time.monotonic() + args.minutes * 60 if args.minutes > 0 else None

    with open(path, 'w', buffering=1) as out:
        out.write(f'# {args.port} @ {args.baud} via {args.link}; started {time.ctime()}\n')
        capture = Capture(out)
        print(f'capturing into {path}; arm_driver port: {args.link}', file=sys.stderr)
        try:
            while not stop['now'] and (end is None or time.monotonic() < end):
                ready, _, _ = select.select([master, port], [], [], 0.5)
                if master in ready:
                    try:
                        data = os.read(master, 4096)
                    except OSError:  # arm_driver has not opened the pty yet, or closed it
                        data = b''
                        time.sleep(0.05)
                    if data:
                        write_all(port, data)
                if port in ready:
                    data = os.read(port, 4096)
                    if data:
                        write_all(master, data)
                        capture.feed(data, f'{time.time():.3f}')
        finally:
            out.write(capture.summary() + '\n')
            print(capture.summary(), file=sys.stderr)
            os.unlink(args.link)
            os.close(port)


if __name__ == '__main__':
    main()
