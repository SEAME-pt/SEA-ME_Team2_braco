"""Unit tests of the timing scripts: reply framing, statistics, and the STOP handling.

make timing-test (part of make ci). No serial port and no ROS: the ROS modules that hold_load
imports are replaced by small fakes, so its STOP logic runs on the host.
"""

import importlib
import math
import sys
import types

import fault_probe
import gripper_read
import plan_time
import pytest
import serial_capture
import serial_rtt
from stats import (
    interval_stats,
    intervals_ms,
    load_stamps,
    percentile,
    settle_time,
    windowed_speeds,
)

FRAME = serial_rtt.REPLY_HEAD + bytes(range(12)) + b'\xfa'  # a complete getAngles reply


class FakePort:
    """Gives the bytes in `chunks`, one chunk per read(); then nothing."""

    def __init__(self, *chunks):
        self.chunks = [bytes(c) for c in chunks]

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size):
        return self.chunks.pop(0) if self.chunks else b''


@pytest.fixture(autouse=True)
def short_timeout(monkeypatch):
    monkeypatch.setattr(serial_rtt, 'REPLY_TIMEOUT_S', 0.05)


def test_frame_is_17_bytes():
    assert serial_rtt.REPLY_LEN == len(FRAME) == 17


def test_complete_reply():
    ok, raw = serial_rtt.read_reply(FakePort(FRAME))
    assert ok and raw == FRAME


def test_reply_split_over_reads():
    ok, _ = serial_rtt.read_reply(FakePort(FRAME[:5], FRAME[5:11], FRAME[11:]))
    assert ok


def test_noise_before_the_reply():
    ok, _ = serial_rtt.read_reply(FakePort(b'\x00\xfe\x13', FRAME))
    assert ok


def test_one_byte_short_times_out():
    ok, raw = serial_rtt.read_reply(FakePort(FRAME[:-1]))
    assert not ok and raw == FRAME[:-1]


def test_wrong_footer_then_a_good_reply():
    bad = FRAME[:-1] + b'\x00'
    ok, _ = serial_rtt.read_reply(FakePort(bad, FRAME))
    assert ok


def test_wrong_footer_alone_times_out():
    ok, _ = serial_rtt.read_reply(FakePort(FRAME[:-1] + b'\x00'))
    assert not ok


def test_nothing_times_out():
    ok, raw = serial_rtt.read_reply(FakePort())
    assert not ok and raw == b''


# ---- gripper_read: the reply's length is not documented ----


def test_gripper_frames():
    assert gripper_read.frame(0x65) == bytes.fromhex('fe fe 02 65 fa')
    assert gripper_read.frame(0x66, (1, 50)) == bytes.fromhex('fe fe 04 66 01 32 fa')


@pytest.mark.parametrize(
    'received, data',
    [
        ('fe fe 03 65 2a fa', '2a'),
        ('fe fe 04 65 00 2a fa', '00 2a'),
        ('00 fe fe fe 03 65 2a fa', '2a'),  # noise before the reply
        ('fe fe 02 65 fa fe fe 03 65 2a fa', '2a'),  # an echo of the request first
        ('fe fe 03 65 2a', None),  # no footer yet
        ('fe fe 03 65 2a 00', None),  # wrong footer
        ('fe fe 03 20 2a fa', None),  # the reply to another command
        ('', None),
    ],
)
def test_gripper_find_data(received, data):
    expected = None if data is None else bytes.fromhex(data)
    assert gripper_read.find_data(bytes.fromhex(received), 0x65) == expected


@pytest.mark.parametrize(
    'data, value', [('2a', 42), ('ff', 255), ('00 2a', 42), ('ff ff', -1), ('01 00 2a', 42)]
)
def test_gripper_decode(data, value):
    assert gripper_read.decode(bytes.fromhex(data)) == value


def test_gripper_decode_unknown_length():
    assert gripper_read.decode(b'') is None
    assert gripper_read.decode(bytes(4)) is None


def test_gripper_samples_row():
    s = gripper_read.Samples()
    assert s.row('open') == '| open | 0 | 0 | - | - | - | - | - | - |'
    s.add(b'\x2a', 9.0)
    s.add(b'\x2b', 11.0)
    s.add(None, 500.0)
    assert s.row('open') == '| open | 2 | 1 | 42 | 42 | 43 | 9.0 | 11.0 | `2a` x1, `2b` x1 |'


class FakeGripper:
    """A port whose gripper moves at once, and ignores the commands whose index is in `drop`."""

    def __init__(self, drop=()):
        self.drop, self.value, self.commands, self.out = drop, 98, 0, b''

    @property
    def in_waiting(self):
        return len(self.out)

    def reset_input_buffer(self):
        self.out = b''

    def flush(self):
        pass

    def write(self, data):
        if data[3] == gripper_read.SET_GRIPPER_STATE:
            if self.commands not in self.drop:
                self.value = 1 if data[4] else 98
            self.commands += 1
        else:
            self.out = gripper_read.frame(gripper_read.GET_GRIPPER_VALUE, (self.value,))

    def read(self, size):
        out, self.out = self.out, b''
        return out


@pytest.mark.parametrize('drop, lost', [((), 0), ((0,), 1), ((1, 2, 5), 3)])
def test_gripper_count_lost(drop, lost):
    args = types.SimpleNamespace(speed=50, settle_s=0.0)
    request = gripper_read.frame(gripper_read.GET_GRIPPER_VALUE)
    assert gripper_read.count_lost(FakeGripper(drop), request, args, 0.0, 6) == (lost, 0)


@pytest.mark.parametrize('p, expected', [(0.0, 1), (0.01, 1), (0.5, 50), (0.99, 99), (1.0, 100)])
def test_percentile_nearest_rank(p, expected):
    assert percentile(list(range(1, 101)), p) == expected


def test_percentile_one_value():
    assert percentile([7.5], 0.99) == 7.5


def test_percentile_empty():
    with pytest.raises(ValueError):
        percentile([], 0.5)


def test_interval_stats_steady_rate():
    s = interval_stats([0.0, 0.05, 0.10, 0.15, 0.20], 20)
    assert s['achieved_hz'] == pytest.approx(20.0)
    assert s['mean_ms'] == pytest.approx(50.0)
    assert s['max_ms'] == pytest.approx(50.0)
    assert s['late_pct'] == 0.0


def test_interval_stats_counts_late_intervals():
    s = interval_stats([0.0, 0.05, 0.20], 20)  # 50 ms, then 150 ms (> 1.5 x 50 ms)
    assert s['late_pct'] == pytest.approx(50.0)
    assert s['max_ms'] == pytest.approx(150.0)
    assert s['achieved_hz'] == pytest.approx(10.0)


@pytest.mark.parametrize('stamps', [[], [1.0], [1.0, 1.0]])
def test_interval_stats_needs_advancing_stamps(stamps):
    with pytest.raises(ValueError):
        interval_stats(stamps, 20)


def test_load_stamps_skips_the_header(tmp_path):
    f = tmp_path / 'run.csv'
    f.write_text('stamp_s\n1.000000000\n1.050000000\n')
    assert load_stamps(f) == [1.0, 1.05]


def test_load_stamps_header_only_is_empty(tmp_path):
    f = tmp_path / 'run.csv'
    f.write_text('stamp_s\n')
    assert load_stamps(f) == []


@pytest.mark.parametrize('text', ['', '1.0\n2.0\n', '| requested Hz | load |\n'])
def test_load_stamps_refuses_other_files(tmp_path, text):
    f = tmp_path / 'other.csv'
    f.write_text(text)
    with pytest.raises(ValueError):
        load_stamps(f)


def test_intervals_ms_keeps_time_order():
    assert intervals_ms([0.0, 0.10, 0.15]) == pytest.approx([100.0, 50.0])  # not sorted


def test_intervals_ms_needs_two_stamps():
    assert intervals_ms([1.0]) == []


# ---- hold_load's STOP handling, with fake ROS modules -----------------------------------------

STOP, ALL_ANGLES = 0, 2


class FakeMsg:
    STOP, JOINTS, ALL_ANGLES = STOP, 1, ALL_ANGLES

    def __init__(self, **fields):
        self.__dict__.update(fields)


class FakeNode:
    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((topic, callback))


class FakePublisher:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


@pytest.fixture
def hold_load(monkeypatch):
    """hold_load imported against fake rclpy, braco_interfaces and sensor_msgs."""
    fakes = {
        'rclpy': types.ModuleType('rclpy'),
        'rclpy.node': types.ModuleType('rclpy.node'),
        'braco_interfaces': types.ModuleType('braco_interfaces'),
        'braco_interfaces.msg': types.ModuleType('braco_interfaces.msg'),
        'braco_interfaces.srv': types.ModuleType('braco_interfaces.srv'),
        'sensor_msgs': types.ModuleType('sensor_msgs'),
        'sensor_msgs.msg': types.ModuleType('sensor_msgs.msg'),
    }
    fakes['rclpy.node'].Node = FakeNode
    fakes['braco_interfaces.msg'].ArmCommand = FakeMsg
    fakes['braco_interfaces.srv'].TakeControl = FakeMsg
    fakes['sensor_msgs.msg'].JointState = FakeMsg
    for name, module in fakes.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delitem(sys.modules, 'hold_load', raising=False)
    module = importlib.import_module('hold_load')
    yield module
    sys.modules.pop('hold_load', None)


def test_watch_stop_is_set_by_a_stop_only(hold_load):
    node = FakeNode()
    stop = hold_load.watch_stop(node)
    [(topic, on_command)] = node.subscriptions
    assert topic == 'arm/command'
    on_command(FakeMsg(type=ALL_ANGLES))
    assert stop['stop'] is False
    on_command(FakeMsg(type=STOP))
    assert stop['stop'] is True


def test_nothing_is_published_after_a_stop(hold_load):
    pub, stop, cmd = FakePublisher(), {'stop': False}, FakeMsg(type=ALL_ANGLES)
    assert hold_load.publish_unless_stopped(pub, cmd, stop) is True
    stop['stop'] = True
    assert hold_load.publish_unless_stopped(pub, cmd, stop) is False
    assert pub.sent == [cmd]


def test_release_control_never_raises(hold_load, monkeypatch, capsys):
    def gone(node, release=False):
        raise RuntimeError('arm/take_control not available')

    monkeypatch.setattr(hold_load, 'take_control', gone)
    hold_load.release_control(FakeNode())
    assert 'could not release the control' in capsys.readouterr().out


def test_windowed_speeds_steady_motion():
    # 10 deg/s sampled every 20 ms: every window of 10 samples reads 10 deg/s
    pts = [(i * 0.02, i * 0.2) for i in range(50)]
    speeds = windowed_speeds(pts, 0.19)
    assert len(speeds) == 40
    assert all(v == pytest.approx(10.0) for v in speeds)


def test_windowed_speeds_smooth_out_one_step_quantization():
    # the same motion read through a 0.088 deg encoder: two-sample speeds jump, windowed ones don't
    step = 0.088
    pts = [(i * 0.02, round(i * 0.18 / step) * step) for i in range(100)]
    pair = windowed_speeds(pts, 0.0)
    window = windowed_speeds(pts, 0.2)

    def spread(v):
        return (max(v) - min(v)) / (sum(v) / len(v))

    assert spread(pair) > 0.4
    assert spread(window) < 0.1


def test_windowed_speeds_shorter_than_the_window():
    assert windowed_speeds([(0.0, 0.0), (0.1, 1.0)], 0.2) == []


def _settling(oscillate_until):
    # 50 Hz, one joint swinging +-0.5 deg around 10 until oscillate_until, then still at 10
    return [
        (i * 0.02, [10.0 + (0.5 if i % 2 else -0.5) * (i * 0.02 < oscillate_until), 0.0])
        for i in range(100)
    ]


def test_settle_time_waits_for_the_swing_to_end():
    assert settle_time(_settling(0.5), 0.0, 0.1) == pytest.approx(0.5)


def test_settle_time_is_zero_when_already_still():
    assert settle_time(_settling(0.0), 0.0, 0.1) == 0.0


def test_settle_time_none_when_it_never_settles():
    assert settle_time(_settling(10.0), 0.0, 0.1) is None


def test_settle_time_tolerance_wider_than_the_swing():
    assert settle_time(_settling(0.5), 0.0, 0.6) == 0.0


# ---- fault_probe's stop-time analysis --------------------------------------------------------


def record(times_and_j1):
    """watch record lines: joint 1 at each (t, deg), the other joints at 0."""
    return [f'{t:.6f} {math.radians(d):.6f} 0 0 0 0 0' for t, d in times_and_j1]


def test_stop_ms_from_the_last_moving_sample():
    # Moves 1 deg per 50 ms until t=10.20, then holds
    lines = record([(10.0 + 0.05 * i, min(i, 4)) for i in range(12)])
    samples, _ = fault_probe.load_record(lines)
    assert fault_probe.moving_at(samples, 10.10)
    assert fault_probe.stop_ms(samples, 10.10) == pytest.approx(100.0)


def test_stop_ms_already_still_is_zero():
    samples, _ = fault_probe.load_record(record([(1.0 + 0.05 * i, 3) for i in range(12)]))
    assert not fault_probe.moving_at(samples, 1.2)
    assert fault_probe.stop_ms(samples, 1.2) == 0.0


def test_stop_ms_never_still_is_none():
    samples, _ = fault_probe.load_record(record([(0.05 * i, i) for i in range(20)]))
    assert fault_probe.stop_ms(samples, 0.1) is None


def test_slow_motion_is_not_still():
    # 5 deg/s at 20 Hz: 0.25 deg per message, below STILL_DEG, still moving
    samples, _ = fault_probe.load_record(record([(0.05 * i, 0.25 * i) for i in range(40)]))
    assert fault_probe.moving_at(samples, 1.0)
    assert fault_probe.stop_ms(samples, 1.0) is None


def test_stop_ms_needs_the_whole_window_in_the_record():
    samples, _ = fault_probe.load_record(record([(0.0, 0), (0.05, 1), (0.10, 1), (0.15, 1)]))
    assert fault_probe.stop_ms(samples, 0.0) is None


def test_noise_below_the_threshold_is_still():
    samples, _ = fault_probe.load_record(record([(0.05 * i, 0.1 * (i % 2)) for i in range(10)]))
    assert fault_probe.stop_ms(samples, 0.0) == 0.0


def test_heartbeat_lost_only_after_the_gap():
    assert fault_probe.heartbeat_lost(None, 5.0) is None  # no heartbeat yet
    assert fault_probe.heartbeat_lost(5.0, 5.05) is None  # the next one is due
    assert fault_probe.heartbeat_lost(5.0, 5.12) is None  # late (the 119 ms worst case): not lost
    assert fault_probe.heartbeat_lost(5.0, 5.2) == 5.0  # the cable: the last one is the cut


def test_analyse_from_the_lost_heartbeat_mark():
    # fault.sh passes the heartbeat_lost mark as --since; the marks of load_record keep it
    lines = record([(10.0 + 0.05 * i, min(i, 4)) for i in range(12)])
    lines += ['# heartbeat 9.0', '# heartbeat_lost 10.10', '# stopped 10.33']
    _, marks = fault_probe.load_record(lines)
    assert marks['heartbeat_lost'] == 10.10
    assert fault_probe.analyse(lines, since=marks['heartbeat_lost']) == (
        'moving=yes stop_ms=100 latched_ms=230 travel_deg=2.0'
    )


def test_load_record_reads_marks_and_skips_log_lines():
    lines = ['# ready 5.0', '[INFO] [1.0] [x]: hi', '5.0 0 0 0 0 0 0', '# action 5.5', '']
    samples, marks = fault_probe.load_record(lines)
    assert marks == {'ready': 5.0, 'action': 5.5}
    assert samples == [(5.0, [0.0] * 6)]


def test_analyse_uses_the_action_mark_and_the_latch():
    lines = record([(10.0 + 0.05 * i, min(i, 4)) for i in range(12)])
    lines += ['# action 10.10', '# stopped 10.13']
    assert fault_probe.analyse(lines) == 'moving=yes stop_ms=100 latched_ms=30 travel_deg=2.0'


def test_analyse_since_overrides_and_without_samples():
    lines = record([(10.0 + 0.05 * i, 2) for i in range(8)])
    assert fault_probe.analyse(lines, since=10.0) == (
        'moving=no stop_ms=0 latched_ms=none travel_deg=0.0'
    )
    assert fault_probe.analyse(['# ready 1.0']) == (
        'moving=no stop_ms=none latched_ms=none travel_deg=0.0'
    )


def test_analyse_without_a_time_starts_at_the_record():
    # A bad stream that moved the arm 5 deg: the travel shows it
    lines = record([(1.0 + 0.05 * i, min(i, 5)) for i in range(12)])
    assert fault_probe.analyse(lines).endswith('travel_deg=5.0')


def test_travel_from_the_pose_before_the_fault():
    samples, _ = fault_probe.load_record(record([(0.0, 1), (1.0, 1), (2.0, -2), (3.0, 0)]))
    assert fault_probe.travel_deg(samples, 1.5) == pytest.approx(3.0, abs=1e-3)


def test_analyse_command_line(tmp_path, capsys):
    f = tmp_path / 'rec.txt'
    f.write_text('\n'.join(record([(1.0 + 0.05 * i, 2) for i in range(8)])))
    assert fault_probe.main(['analyse', str(f), '--since', '1.0']) == 0
    assert capsys.readouterr().out.strip() == 'moving=no stop_ms=0 latched_ms=none travel_deg=0.0'


def test_action_due_after_the_first_message():
    assert not fault_probe.action_due(10.9, 10.0, None, 1.0, False)
    assert fault_probe.action_due(11.0, 10.0, None, 1.0, False)


def test_action_due_after_the_motion_waits_for_it():
    # --after-motion: the first message does not count, only the start of the motion
    assert not fault_probe.action_due(20.0, 10.0, None, 0.3, True)
    assert not fault_probe.action_due(12.2, 10.0, 12.0, 0.3, True)
    assert fault_probe.action_due(12.3, 10.0, 12.0, 0.3, True)


def test_action_due_never_before_the_first_message():
    assert not fault_probe.action_due(99.0, None, None, 0.0, False)


def test_joint_moved_watches_one_joint_only():
    start = [0.0] * 6
    wobble = [0.0, 0.0, 0.0, math.radians(1.2), 0.0, math.radians(-1.1)]
    assert not fault_probe.joint_moved(start, wobble, 1)
    assert fault_probe.joint_moved(start, [math.radians(1.0)] + [0.0] * 5, 1)
    assert fault_probe.joint_moved(start, [0.0, 0.0, math.radians(-2.0), 0, 0, 0], 3)


# ---- serial_capture: framing of the arm's bytes and the verdict on temperature replies ----


def temps_frame(data):
    return (
        bytes([0xFE, 0xFE, len(data) + 2, serial_capture.GET_SERVO_TEMPS]) + bytes(data) + b'\xfa'
    )


def test_capture_splits_frames_junk_and_an_unfinished_tail():
    other = bytes([0xFE, 0xFE, 0x03, 0x2B, 0x01, 0xFA])  # a reply to another command
    buf = b'\x00\x13' + temps_frame([30] * 6) + other + b'\xfe\xfe\x08\xe5\x1e'
    frames, junk, rest = serial_capture.split_frames(buf)
    assert frames == [(0xE5, bytes([30] * 6)), (0x2B, b'\x01')]
    assert junk == b'\x00\x13'
    assert rest == b'\xfe\xfe\x08\xe5\x1e'


def test_capture_a_header_that_never_closes_is_junk():
    broken = bytes([0xFE, 0xFE, 0x08, 0xE5, 30, 30, 30, 30, 30, 30, 0x00])  # no footer
    frames, junk, _ = serial_capture.split_frames(broken + temps_frame([31] * 6))
    assert frames == [(0xE5, bytes([31] * 6))]
    assert junk.startswith(b'\xfe')
    _, junk, _ = serial_capture.split_frames(b'\xfe\xfe\x01\xe5\xfa')  # length below 2
    assert junk


def test_capture_decodes_one_and_two_byte_formats():
    assert serial_capture.decode_temps(bytes([30, 31, 32, 33, 34, 35])) == [30, 31, 32, 33, 34, 35]
    wide = b''.join(v.to_bytes(2, 'big', signed=True) for v in (40, 41, -2, 43, 44, 300))
    assert serial_capture.decode_temps(wide) == [40, 41, -2, 43, 44, 300]
    assert serial_capture.decode_temps(b'\x01\x02') is None


def test_capture_verdicts():
    good = [40, 41, 42, 43, 44, 45]
    assert serial_capture.classify(good, None) == 'ok'
    assert serial_capture.classify(None, None) == 'unknown-format'
    assert serial_capture.classify([40, 0, 42, 43, 44, 45], good) == 'implausible J2=0 no-answer'
    # 45 = 0b0101101, 173 = 0b10101101: one bit apart
    assert serial_capture.classify([40, 41, 42, 43, 44, 173], good) == (
        'implausible J6=173 flip(was 45)'
    )
    assert serial_capture.classify([40, 41, 42, 43, 44, 200], good) == 'implausible J6=200'
    assert serial_capture.classify([40, 41, 42, 43, 44, 173], None) == 'implausible J6=173'


class Lines:
    def __init__(self):
        self.lines = []

    def write(self, text):
        self.lines.append(text)


def test_capture_logs_temperature_replies_and_counts_them():
    out = Lines()
    cap = serial_capture.Capture(out)
    stream = b'\x55' + temps_frame([40] * 6) + temps_frame([40, 40, 40, 40, 40, 168])
    cap.feed(stream[:7], '1.000')  # a frame split across two reads
    cap.feed(stream[7:], '1.001')
    cap.feed(temps_frame([1, 2, 3]), '1.002')
    assert out.lines[0] == '1.000\tjunk\t55\n'
    assert out.lines[1] == '1.001\tok\t28 28 28 28 28 28\n'
    assert out.lines[2].startswith('1.001\timplausible J6=168 flip(was 40)\t')
    assert out.lines[3].startswith('1.002\tunknown-format\t')
    assert cap.summary() == ('summary\treplies=3 ok=1 implausible=1 unknown-format=1 junk=1')


# ---- plan_time.py: the cases and the summary (no ROS) ---------------------------------------

GOAL_SET = {
    'frame': 'world',
    'start': {'position': [0.2, -0.06, 0.11], 'orientation': [1.0, 0.0, 0.0, 0.0]},
    'goals': [
        {'name': 'line_y', 'line': [0.2, 0.06, 0.11]},
        {
            'name': 'pose_turn',
            'pose': {'position': [0.22, 0.0, 0.11], 'orientation': [0.0, 1.0, 0.0, 0.0]},
        },
    ],
}
ZERO = [0.0] * 6


def _cases(*cases):
    return plan_time.parse_cases({'cases': list(cases)}, GOAL_SET)


def test_plan_goal_poses_are_the_start_and_the_pose_goals_not_the_lines():
    assert set(plan_time.goal_poses(GOAL_SET)) == {'start', 'pose_turn'}


def test_plan_goal_poses_refuse_a_quaternion_that_is_not_unit():
    bad = dict(GOAL_SET, start={'position': [0, 0, 0], 'orientation': [1.0, 1.0, 0.0, 0.0]})
    with pytest.raises(ValueError, match='unit quaternion'):
        plan_time.goal_poses(bad)


def test_plan_goal_poses_need_a_start():
    with pytest.raises(ValueError, match='start'):
        plan_time.goal_poses({'goals': []})


def test_plan_case_takes_its_pose_from_the_goal_set():
    (case,) = _cases({'name': 'a', 'start': [0, 1, 2, 3, 4, 5], 'goal': 'pose_turn'})
    assert case['start'] == [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]
    assert case['position'] == [0.22, 0.0, 0.11]
    assert case['orientation'] == [0.0, 1.0, 0.0, 0.0]


@pytest.mark.parametrize(
    'case, message',
    [
        ({'start': ZERO, 'goal': 'start'}, 'needs a name'),
        ({'name': 'a', 'start': ZERO, 'goal': 'line_y'}, 'not a pose of the goal set'),
        ({'name': 'a', 'start': [0.0] * 5, 'goal': 'start'}, 'expected 6 numbers'),
        ({'name': 'a', 'start': [0.0] * 5 + [math.nan], 'goal': 'start'}, 'expected 6'),
        ({'name': 'a', 'start': [0.0] * 5 + [True], 'goal': 'start'}, 'expected 6'),
    ],
)
def test_plan_case_errors(case, message):
    with pytest.raises(ValueError, match=message):
        _cases(case)


def test_plan_case_names_are_unique_and_there_is_at_least_one():
    a = {'name': 'a', 'start': ZERO, 'goal': 'start'}
    with pytest.raises(ValueError, match='used twice'):
        _cases(a, a)
    with pytest.raises(ValueError, match='no cases'):
        plan_time.parse_cases({'cases': []}, GOAL_SET)


def test_plan_select_keeps_file_order_and_refuses_unknown_names():
    cases = _cases(*({'name': n, 'start': ZERO, 'goal': 'start'} for n in 'abc'))
    assert [c['name'] for c in plan_time.select(cases, 'c, a')] == ['a', 'c']
    assert plan_time.select(cases, '') == cases
    with pytest.raises(ValueError, match='no case named x'):
        plan_time.select(cases, 'a,x')


def test_plan_elbow_bounds_match_the_node():
    center, tolerance = plan_time.elbow_bounds(math.radians(20))
    assert center - tolerance == pytest.approx(-math.pi)
    assert center + tolerance == pytest.approx(math.radians(20))


def test_plan_schedule_sends_every_case_once_per_round():
    a, b = {'name': 'a'}, {'name': 'b'}
    assert plan_time.schedule([a, b], 2) == [(1, a), (1, b), (2, a), (2, b)]


def test_plan_summary_leaves_failed_plans_out_of_the_times():
    cases = [{'name': 'a'}, {'name': 'b'}]
    attempts = [
        {'case': 'a', 'ok': True, 'planning_time_s': 0.10, 'round_trip_s': 0.12},
        {'case': 'a', 'ok': True, 'planning_time_s': 0.30, 'round_trip_s': 0.33},
        {'case': 'a', 'ok': False, 'planning_time_s': 5.0, 'round_trip_s': 5.1},
        {'case': 'b', 'ok': False, 'planning_time_s': 5.0, 'round_trip_s': 5.1},
    ]
    a, b = plan_time.summarize(attempts, cases)
    assert (a['plans'], a['ok']) == (3, 2)
    assert a['plan_p50_ms'] == pytest.approx(100.0)
    assert a['plan_max_ms'] == a['plan_p99_ms'] == pytest.approx(300.0)
    assert a['trip_max_ms'] == pytest.approx(330.0)
    assert (b['plans'], b['ok'], b['plan_p50_ms']) == (1, 0, None)
    rows = plan_time.table_rows('pc', [a, b])
    assert rows.splitlines() == [
        '| pc | a | 3 | 2 | 100 | 300 | 300 | 120 | 330 |',
        '| pc | b | 1 | 0 | – | – | – | – | – |',
    ]
    assert plan_time.HEADER.count('|') == rows.splitlines()[0].count('|') * 2


def test_plan_raw_line():
    attempt = {
        'case': 'a',
        'ok': False,
        'error_code': -1,
        'planning_time_s': 5.0,
        'round_trip_s': 5.25,
    }
    assert plan_time.raw_line('pc', 3, attempt) == 'pc,a,3,0,-1,5.000000,5.250000\n'
    assert plan_time.RAW_FIELDS.count(',') == plan_time.raw_line('pc', 3, attempt).count(',')


def test_plan_cases_file_matches_the_goal_set():
    """The shipped plan_cases.yaml names only poses of braco_mission's goal_set.yaml."""
    yaml = pytest.importorskip('yaml')
    with open(plan_time.DEFAULT_GOAL_SET) as f:
        goal_set = yaml.safe_load(f)
    with open(plan_time.DEFAULT_CASES) as f:
        cases = plan_time.parse_cases(yaml.safe_load(f), goal_set)
    assert len(cases) == 4
