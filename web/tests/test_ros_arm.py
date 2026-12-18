"""RosArm and the ROS panels without ROS: the bridge, messages and services are faked.

What matters most: a move is a stream of bounded steps resent faster than
arm_driver's 300 ms watchdog, STOP cancels it, wake never powers or rests the arm by itself
(park releases and rests on arrival), and the page moves the arm only while it is
arm_driver's control owner ("web").
"""

import math
import threading
import time

import pytest

from web.server import arm, ros, ros_graph, ros_health


class FakeMsg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeArmCommand(FakeMsg):
    STOP = 0
    JOINTS = 1
    ALL_ANGLES = 2
    HALT = 3


STOPS = (FakeArmCommand.STOP, FakeArmCommand.HALT)  # emergency and routine


class FakeSrv:
    class Request(FakeMsg):
        pass


class FakePublisher:
    def __init__(self):
        self.sent = []
        self.times = []

    def publish(self, msg):
        self.sent.append(msg)
        self.times.append(time.monotonic())


class FakeBridge:
    """Records service calls; every call succeeds unless `fail` names it.

    take_control behaves like arm_driver's ControlLease, with `owner` as its state.
    """

    def __init__(self):
        self.node = None
        self.available = False
        self.error = 'fake bridge'
        self.calls = []
        self.fail = set()
        self.gripper = 98  # what /arm/get_gripper reads
        self.owner = ''

    def start(self):
        pass

    def when_ready(self, fn):
        pass

    def call(self, client, request, timeout=5.0):
        if client == 'take_control':
            return self._take_control(request)
        if client == 'release_joint':
            self.calls.append((client, (request.joint, request.release)))
        else:
            self.calls.append((client, getattr(request, 'data', None)))
        ok = client not in self.fail
        message = '' if ok else client + ' refused'
        return FakeMsg(success=ok, message=message, value=self.gripper if ok else 0)

    def _take_control(self, req):
        self.calls.append(('take_control', 'release' if req.release else 'take'))
        if req.release:
            ok = self.owner in ('', req.source)
            if ok:
                self.owner = ''
        else:
            ok = self.owner in ('', req.source) or req.force
            if ok:
                self.owner = req.source
        message = 'ok' if ok else 'the arm is controlled by ' + self.owner
        return FakeMsg(success=ok, owner=self.owner, message=message)


class Feeder:
    """Publishes /joint_states for `angles` every 20 ms, like arm_driver does."""

    def __init__(self, source, angles):
        self.source = source
        self.angles = list(angles)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            self.source._on_joint_state(joint_state(self.angles))
            time.sleep(0.02)

    def close(self):
        self._stop.set()
        self._thread.join()


def joint_state(degrees, names=None):
    return FakeMsg(
        name=names or ['joint{}'.format(i) for i in range(1, 7)],
        position=[math.radians(d) for d in degrees],
    )


@pytest.fixture
def ros_arm():
    bridge = FakeBridge()
    source = arm.RosArm(bridge=bridge)
    source._types = {
        'ArmCommand': FakeArmCommand,
        'ColorRGBA': FakeMsg,
        'SetBool': FakeSrv,
        'Trigger': FakeSrv,
        'TakeControl': FakeSrv,
        'GetGripper': FakeSrv,
        'ReleaseJoint': FakeSrv,
    }
    source._cmd_pub = FakePublisher()
    source._led_pub = FakePublisher()
    source._clients = {
        n: n
        for n in (
            'power_on',
            'release_servos',
            'release_joint',
            'set_gripper',
            'get_gripper',
            'set_read_only',
            'take_control',
            'release_stop',
        )
    }
    source._update(control_owner='web')  # most tests: the page holds the control
    feeders = []

    def feed(angles):
        f = Feeder(source, angles)
        feeders.append(f)
        time.sleep(0.05)
        return f

    source.feed = feed
    source.bridge = bridge
    yield source
    source.close()
    for f in feeders:
        f.close()


def wait_for(predicate, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return False


def moves(source):
    return [m for m in source._cmd_pub.sent if m.type == FakeArmCommand.ALL_ANGLES]


# ---- telemetry ----------------------------------------------------------------------


def test_joint_states_become_degrees_in_joint_order(ros_arm):
    names = ['joint6', 'joint5', 'joint4', 'joint3', 'joint2', 'joint1']
    ros_arm._on_joint_state(joint_state([6, 5, 4, 3, 2, 1], names))
    s = ros_arm.snapshot()
    assert s['source'] == 'ros' and s['connected'] is True and s['error'] is None
    assert s['angles'] == [1, 2, 3, 4, 5, 6]
    assert len(s['coords']) == 6
    assert 'gripper' in s['capabilities'] and 'rest' in s['capabilities']


def gripper_reads(source):
    return [c for c in source.bridge.calls if c[0] == 'get_gripper']


def test_gripper_is_read_while_the_arm_is_still(ros_arm):
    ros_arm._update(connected=True, moving=False)
    ros_arm._read_gripper()
    assert ros_arm.snapshot()['gripper_open'] == 98
    ros_arm.bridge.gripper = 1
    ros_arm._read_gripper()  # too soon after the last one
    assert len(gripper_reads(ros_arm)) == 1
    ros_arm._last_gripper -= arm.ROS_GRIPPER_PERIOD
    ros_arm._read_gripper()
    assert ros_arm.snapshot()['gripper_open'] == 1


@pytest.mark.parametrize('state', [{'moving': True}, {'connected': False}])
def test_gripper_is_not_read_while_the_arm_moves_or_is_gone(ros_arm, state):
    """A read keeps the serial port: a STOP would wait for it."""
    ros_arm._update(**dict({'connected': True, 'moving': False}, **state))
    ros_arm._read_gripper()
    assert gripper_reads(ros_arm) == []


def test_failed_gripper_read_keeps_the_last_value(ros_arm):
    ros_arm._update(connected=True, moving=False, gripper_open=60.0)
    ros_arm.bridge.fail.add('get_gripper')
    ros_arm._read_gripper()
    assert len(gripper_reads(ros_arm)) == 1
    assert ros_arm.snapshot()['gripper_open'] == 60.0

    def no_service(*_args, **_kwargs):
        raise RuntimeError('service /arm/get_gripper is not available')

    ros_arm.bridge.call = no_service
    ros_arm._last_gripper = 0.0
    ros_arm._read_gripper()
    assert ros_arm.snapshot()['gripper_open'] == 60.0


def diagnostics(levels):
    """/diagnostics as temperature_monitor publishes it: one status per joint."""
    return FakeMsg(
        status=[
            FakeMsg(name='mycobot: J{} servo temperature'.format(j + 1), level=lv)
            for j, lv in enumerate(levels)
        ]
    )


def test_temperatures_and_rest_mode(ros_arm):
    ros_arm._on_temps(FakeMsg(celsius=[30, 56, 66, 40, 41, 42], valid=True))
    s = ros_arm.snapshot()
    assert s['temps'] == [30, 56, 66, 40, 41, 42]
    assert s['temp_levels'] is None  # no copy of the limits: the levels come from /diagnostics
    ros_arm._on_temps(FakeMsg(celsius=[0] * 6, valid=False))
    assert ros_arm.snapshot()['temps'] is None
    ros_arm._on_read_only(FakeMsg(data=True))
    assert ros_arm.snapshot()['resting'] is True


def test_temperature_levels_come_from_diagnostics(ros_arm):
    ros_arm._on_diagnostics(diagnostics([b'\x00', b'\x01', b'\x02', 0, 0, 0]))
    assert ros_arm.snapshot()['temp_levels'] == [
        'normal',
        'warm',
        'hot',
        'normal',
        'normal',
        'normal',
    ]
    # Other diagnostics leave them alone
    ros_arm._on_diagnostics(FakeMsg(status=[FakeMsg(name='camera', level=2)]))
    assert ros_arm.snapshot()['temp_levels'][2] == 'hot'
    # STALE (no temperatures from arm_driver): unknown
    ros_arm._on_diagnostics(FakeMsg(status=[FakeMsg(name='mycobot: servo temperatures', level=3)]))
    assert ros_arm.snapshot()['temp_levels'] is None


def test_stale_joint_states_disconnect(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_STALE_AFTER', 0.1)
    ros_arm._on_joint_state(joint_state([0] * 6))
    ros_arm.start()
    assert wait_for(lambda: ros_arm.snapshot()['connected'] is False)
    assert 'arm_driver' in ros_arm.snapshot()['error']


def test_commands_before_ros_is_ready():
    source = arm.RosArm(bridge=FakeBridge())
    with pytest.raises(RuntimeError, match='fake bridge'):
        source.stop_motion()


def test_no_move_without_fresh_feedback(ros_arm):
    with pytest.raises(RuntimeError, match='joint_states'):
        ros_arm.move_joint(0, 10)


# ---- streamed moves -------------------------------------------------------------------


def test_move_is_streamed_in_bounded_steps(ros_arm):
    feeder = ros_arm.feed([0] * 6)  # the arm does not follow: the stream keeps going
    ros_arm.move_joint(0, 60, speed=40)
    assert wait_for(lambda: len(moves(ros_arm)) >= 4)
    sent = moves(ros_arm)
    for m in sent:
        assert m.angles_deg == [15.0, 0, 0, 0, 0, 0]  # at most ROS_STEP_DEG ahead
        assert m.speed == 40
    gaps = [b - a for a, b in zip(ros_arm._cmd_pub.times, ros_arm._cmd_pub.times[1:])]
    assert max(gaps) < 0.3  # always inside arm_driver's 300 ms watchdog

    feeder.angles = [60, 0, 0, 0, 0, 0]  # arrived
    time.sleep(0.2)
    count = len(moves(ros_arm))
    time.sleep(0.3)
    assert len(moves(ros_arm)) == count  # the stream ended by itself


def test_all_joints_arrive_together(ros_arm):
    ros_arm.feed([0, 0, 0, 0, 0, 0])
    ros_arm._start_move([30, -60, 0, 0, 0, 0], 30)
    assert wait_for(lambda: moves(ros_arm))
    assert moves(ros_arm)[0].angles_deg == [7.5, -15.0, 0, 0, 0, 0]


def test_stop_cancels_the_stream(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(2, 90)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm.stop_motion()
    assert ros_arm._cmd_pub.sent[-1].type == FakeArmCommand.STOP
    count = len(ros_arm._cmd_pub.sent)
    time.sleep(0.3)
    assert len(ros_arm._cmd_pub.sent) == count


def test_newer_command_replaces_the_running_one(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 90)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm.move_joint(1, -90)
    time.sleep(0.25)
    assert moves(ros_arm)[-1].angles_deg == [0, -15.0, 0, 0, 0, 0]


def test_every_command_is_signed_web(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 30)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm.stop_motion()
    assert {m.source for m in ros_arm._cmd_pub.sent} == {'web'}


def test_move_timeout_stops_and_notifies(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_MOVE_TIMEOUT', 0.3)
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 90)
    assert wait_for(lambda: ros_arm.snapshot()['notice'] is not None)
    assert ros_arm._cmd_pub.sent[-1].type == FakeArmCommand.HALT  # routine: no latch
    assert 'not reached' in ros_arm.snapshot()['notice']['text']


# ---- control owner ----------------------------------------------------------------------


def test_take_and_release_the_control(ros_arm):
    ros_arm._update(control_owner='')
    ros_arm.take_control()
    assert ros_arm.bridge.owner == 'web' and ros_arm.snapshot()['control_owner'] == 'web'
    ros_arm.take_control()  # renewing it is fine
    ros_arm.release_control()
    assert ros_arm.bridge.owner == '' and ros_arm.snapshot()['control_owner'] == ''
    assert ros_arm.bridge.calls == [('take_control', 'take')] * 2 + [('take_control', 'release')]


def test_take_control_refused_while_the_joystick_has_it(ros_arm):
    ros_arm.bridge.owner = 'joystick'
    with pytest.raises(arm.ControlError, match='joystick'):
        ros_arm.take_control()
    assert ros_arm.snapshot()['control_owner'] == 'joystick'


def test_losing_the_control_ends_the_move_without_stop(ros_arm):
    lost = []
    ros_arm.on_control_lost = lost.append
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 90)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm._on_control_owner(FakeMsg(data='joystick'))  # held button 8
    assert lost == ['joystick']
    time.sleep(0.15)
    count = len(ros_arm._cmd_pub.sent)
    time.sleep(0.3)
    assert len(ros_arm._cmd_pub.sent) == count  # the stream stopped
    # and the page did not STOP the joystick's motion
    assert all(m.type not in STOPS for m in ros_arm._cmd_pub.sent)


def test_idle_release_by_the_driver_is_not_a_loss(ros_arm):
    lost = []
    ros_arm.on_control_lost = lost.append
    ros_arm._on_control_owner(FakeMsg(data=''))
    assert lost == [] and ros_arm.snapshot()['control_owner'] == ''


def test_no_timeout_stop_without_the_control(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_MOVE_TIMEOUT', 0.3)
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 90)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm._update(control_owner='script')  # without the callback: only the final stop is checked
    time.sleep(0.6)
    assert all(m.type not in STOPS for m in ros_arm._cmd_pub.sent)


# ---- STOP latch (ADR-0005) --------------------------------------------------------------


def test_a_latched_stop_from_anyone_cancels_the_running_move(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.move_joint(0, 90)
    assert wait_for(lambda: moves(ros_arm))
    ros_arm._on_stopped(FakeMsg(data=True))  # e.g. from the terminal
    assert ros_arm.snapshot()['stopped'] is True
    time.sleep(0.15)
    count = len(ros_arm._cmd_pub.sent)
    time.sleep(0.3)
    assert len(ros_arm._cmd_pub.sent) == count  # the stream ended
    # not ours to send: the driver already stopped the arm
    assert all(m.type not in STOPS for m in ros_arm._cmd_pub.sent)


def test_nothing_that_moves_runs_while_stopped(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm._on_stopped(FakeMsg(data=True))
    for action in (
        lambda: ros_arm.move_joint(0, 10),
        lambda: ros_arm.go_to_pose('zero'),
        lambda: ros_arm.set_gripper(True),
        ros_arm.wake_up,
        lambda: ros_arm.set_rest(False),
    ):
        with pytest.raises(arm.StoppedError, match='STOP latched'):
            action()
    assert moves(ros_arm) == []
    assert ros_arm.bridge.calls == []  # refused here, before any service call
    ros_arm.set_rest(True)  # entering rest is still fine
    assert ros_arm.bridge.calls == [('set_read_only', True)]


def test_release_stop(ros_arm):
    ros_arm._on_stopped(FakeMsg(data=True))
    ros_arm.bridge.fail = {'release_stop'}  # inside the hold
    with pytest.raises(arm.StoppedError, match='release_stop refused'):
        ros_arm.release_stop()
    assert ros_arm.snapshot()['stopped'] is True
    ros_arm.bridge.fail = set()
    ros_arm.release_stop()
    assert ros_arm.snapshot()['stopped'] is False
    assert ros_arm.bridge.calls == [('release_stop', None), ('release_stop', None)]
    assert ros_arm._cmd_pub.sent == []  # the release moves nothing
    ros_arm._on_stopped(FakeMsg(data=False))
    assert ros_arm.snapshot()['stopped'] is False


def test_the_page_stop_is_the_emergency_stop(ros_arm):
    ros_arm.stop_motion()
    assert ros_arm._cmd_pub.sent[-1].type == FakeArmCommand.STOP


# ---- poses, rest, wake ------------------------------------------------------------------


def test_servo_voltages_come_from_the_driver(ros_arm):
    ros_arm._on_volts(FakeMsg(volts=[12.04, 11.9, 12.0, 11.8, 12.1, 12.0], valid=True))
    assert ros_arm.snapshot()['volts'] == [12.0, 11.9, 12.0, 11.8, 12.1, 12.0]
    ros_arm._on_volts(FakeMsg(volts=[0.0] * 6, valid=False))
    assert ros_arm.snapshot()['volts'] is None


def test_park_releases_the_servos_and_rests_on_arrival(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_PARK_SETTLE_S', 0.05)
    feeder = ros_arm.feed([0] * 6)
    ros_arm.go_to_pose('park')
    assert wait_for(lambda: moves(ros_arm))
    assert ros_arm.bridge.calls == []  # nothing is released while it is still moving
    feeder.angles = list(arm.POSES['park'])
    assert wait_for(
        lambda: ros_arm.bridge.calls == [('release_servos', None), ('set_read_only', True)]
    )
    s = ros_arm.snapshot()
    assert s['resting'] is True and s['power_on'] is False


def test_park_stopped_before_arrival_does_not_release(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_PARK_SETTLE_S', 0.2)
    feeder = ros_arm.feed([0] * 6)
    ros_arm.go_to_pose('park')
    assert wait_for(lambda: moves(ros_arm))
    feeder.angles = list(arm.POSES['park'])
    time.sleep(0.05)
    ros_arm.stop_motion()  # during the settle pause
    time.sleep(0.4)
    assert ros_arm.bridge.calls == []
    assert ros_arm.snapshot()['resting'] is False


def test_park_asks_again_while_the_driver_counts_the_arm_as_moving(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_PARK_SETTLE_S', 0.01)
    monkeypatch.setattr(arm, 'ROS_RELEASE_RETRY_S', 0.05)
    ros_arm.bridge.fail.add('release_servos')
    ros_arm.feed(arm.POSES['park'])
    ros_arm.go_to_pose('park')
    assert wait_for(lambda: len(ros_arm.bridge.calls) == 2)
    ros_arm.bridge.fail.clear()
    assert wait_for(lambda: ros_arm.bridge.calls[-1] == ('set_read_only', True))
    assert wait_for(lambda: ros_arm.snapshot()['resting'] is True)
    assert ros_arm.snapshot()['notice'] is None


def test_park_tells_when_the_release_is_always_refused(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_PARK_SETTLE_S', 0.01)
    monkeypatch.setattr(arm, 'ROS_RELEASE_RETRY_S', 0.01)
    ros_arm.bridge.fail.add('release_servos')
    ros_arm.feed(arm.POSES['park'])
    ros_arm.go_to_pose('park')
    assert wait_for(lambda: ros_arm.snapshot()['notice'] is not None)
    assert 'not released' in ros_arm.snapshot()['notice']['text']
    assert ros_arm.bridge.calls == [('release_servos', None)] * arm.ROS_RELEASE_TRIES
    assert ros_arm.snapshot()['resting'] is False


def test_a_newer_command_ends_the_release_tries_of_park(ros_arm, monkeypatch):
    monkeypatch.setattr(arm, 'ROS_PARK_SETTLE_S', 0.01)
    monkeypatch.setattr(arm, 'ROS_RELEASE_RETRY_S', 0.1)
    ros_arm.bridge.fail.add('release_servos')
    ros_arm.feed(arm.POSES['park'])
    ros_arm.go_to_pose('park')
    assert wait_for(lambda: len(ros_arm.bridge.calls) == 1)
    ros_arm.stop_motion()
    ros_arm.bridge.fail.clear()
    time.sleep(0.3)
    assert ros_arm.bridge.calls == [('release_servos', None)]


def test_release_and_lock_one_joint(ros_arm):
    ros_arm.feed([0] * 6)
    assert ros_arm.snapshot()['released'] is None  # not known before the driver says it
    ros_arm.release_joint(3, True)
    assert ros_arm.bridge.calls == [('release_joint', (4, True))]  # the driver counts from 1
    ros_arm._on_released_joints(FakeMsg(released=[False, False, False, True, False, False]))
    assert ros_arm.snapshot()['released'] == [False, False, False, True, False, False]
    for move in (lambda: ros_arm.move_joint(0, 10), lambda: ros_arm.go_to_pose('park')):
        with pytest.raises(arm.RefusedError, match='J4'):
            move()
    assert moves(ros_arm) == []
    ros_arm.release_joint(3, False)
    assert ros_arm.bridge.calls[-1] == ('release_joint', (4, False))
    ros_arm._on_released_joints(FakeMsg(released=[False] * 6))
    ros_arm.move_joint(0, 10)
    assert wait_for(lambda: moves(ros_arm))


def test_release_all_neither_parks_nor_rests(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm._on_released_joints(FakeMsg(released=[False] * 6))
    assert ros_arm.snapshot()['power_on'] is None  # what was asked so far, not a reading
    ros_arm.release_all()
    assert ros_arm.bridge.calls == [('release_servos', None)]
    ros_arm._on_released_joints(FakeMsg(released=[True] * 6))
    s = ros_arm.snapshot()
    assert s['power_on'] is False and s['resting'] is False
    ros_arm._on_released_joints(FakeMsg(released=[False] * 6))  # power_on, or any stop
    assert ros_arm.snapshot()['power_on'] is True
    assert ros_arm._cmd_pub.sent == []


def test_a_release_the_driver_refuses_is_an_error(ros_arm):
    ros_arm.bridge.fail |= {'release_joint', 'release_servos'}
    with pytest.raises(arm.RefusedError, match='release_joint refused'):
        ros_arm.release_joint(0, True)
    with pytest.raises(arm.RefusedError, match='release_servos refused'):
        ros_arm.release_all()


def test_zero_streams_all_angles(ros_arm):
    ros_arm.feed([10] * 6)
    ros_arm.go_to_pose('zero')
    assert wait_for(lambda: moves(ros_arm))
    assert moves(ros_arm)[0].type == FakeArmCommand.ALL_ANGLES


def test_resting_arm_refuses_motion(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm._on_read_only(FakeMsg(data=True))
    with pytest.raises(arm.RestingError):
        ros_arm.move_joint(0, 10)
    with pytest.raises(arm.RestingError):
        ros_arm.go_to_pose('zero')
    with pytest.raises(arm.RestingError):
        ros_arm.set_gripper(True)
    ros_arm.stop_motion()  # STOP always goes out


def test_wake_leaves_rest_and_powers_on_without_moving(ros_arm):
    ros_arm.feed([0, 131, -148, 146, 4.5, 0])
    ros_arm._on_read_only(FakeMsg(data=True))
    ros_arm.wake_up()
    assert ros_arm.bridge.calls == [('set_read_only', False), ('power_on', None)]
    s = ros_arm.snapshot()
    assert s['resting'] is False and s['power_on'] is True
    time.sleep(0.3)
    assert moves(ros_arm) == []  # it stays in the park pose


def test_service_refusal_is_an_error(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.bridge.fail.add('power_on')
    with pytest.raises(RuntimeError, match='power_on refused'):
        ros_arm.wake_up()


def test_gripper_led_and_rest(ros_arm):
    ros_arm.feed([0] * 6)
    ros_arm.set_gripper(True)
    assert ros_arm.bridge.calls[-1] == ('set_gripper', True)
    assert ros_arm.snapshot()['gripper'] == 'closed'
    ros_arm.set_led(255, 0, 51)
    sent = ros_arm._led_pub.sent[-1]
    assert (sent.r, sent.g, round(sent.b, 1)) == (1.0, 0.0, 0.2)
    assert ros_arm.snapshot()['led'] == [255, 0, 51]
    ros_arm.set_rest(True)
    assert ros_arm.bridge.calls[-1] == ('set_read_only', True)
    assert ros_arm.snapshot()['resting'] is True


def test_park_pose_matches_park_py():
    assert arm.POSES['park'] == [0, 131, -148, 146, 4.5, 0]


# ---- mock arm extras ----------------------------------------------------------------------


def test_mock_gripper_closes_gradually():
    mock = arm.MockArm()
    mock.start()
    try:
        assert mock.snapshot()['gripper_open'] == 100
        mock.set_gripper(True)
        assert wait_for(lambda: 0 < mock.snapshot()['gripper_open'] < 100)
        assert wait_for(lambda: mock.snapshot()['gripper_open'] == 0)
    finally:
        mock.close()


def test_mock_rest_gripper_led():
    mock = arm.MockArm()
    mock.set_led(1, 2, 3)
    mock.set_gripper(False)
    mock.set_rest(True)
    s = mock.snapshot()
    assert s['led'] == [1, 2, 3] and s['gripper'] == 'open' and s['resting'] is True
    with pytest.raises(arm.RestingError):
        mock.set_gripper(True)
    mock.wake_up()
    s = mock.snapshot()
    assert s['resting'] is False and s['power_on'] is True


def test_mock_release_and_lock():
    mock = arm.MockArm()
    mock.release_joint(1, True)
    assert mock.snapshot()['released'] == [False, True, False, False, False, False]
    with pytest.raises(arm.RefusedError, match='J2'):
        mock.move_joint(0, 10)
    mock.release_joint(1, False)
    mock.release_all()
    s = mock.snapshot()
    assert s['released'] == [True] * 6 and s['power_on'] is False and s['resting'] is False
    mock.wake_up()
    assert mock.snapshot()['released'] == [False] * 6
    mock.move_joint(0, 10)
    with pytest.raises(arm.RefusedError, match='moving'):
        mock.release_all()


def test_mock_release_like_the_driver_during_a_stop_and_in_rest():
    mock = arm.MockArm()
    mock.release_all()
    mock.stop_motion()
    assert mock.snapshot()['released'] == [False] * 6  # a stop locks the joints
    with pytest.raises(arm.StoppedError):
        mock.release_joint(0, True)
    mock = arm.MockArm()
    mock.set_rest(True)
    mock.release_joint(0, True)
    with pytest.raises(arm.RestingError):
        mock.release_joint(0, False)


def test_mock_park_does_not_rest():
    mock = arm.MockArm()
    mock.go_to_pose('park')
    time.sleep(0.1)
    s = mock.snapshot()
    assert s['resting'] is False and s['power_on'] is True


# ---- ROS panels without ROS ----------------------------------------------------------------


def test_panels_report_unavailable_ros():
    bridge = ros.RosBridge()
    bridge.error = 'rclpy not available'
    for panel in (ros_health.Health(bridge), ros_graph.Graph(bridge)):
        assert panel.snapshot() == {'available': False, 'error': 'rclpy not available'}
    assert ros_graph.Graph(bridge).watch('/chatter', 'a') == 'rclpy not available'


def test_bridge_without_rclpy(monkeypatch):
    import sys

    monkeypatch.setitem(sys.modules, 'rclpy', None)
    bridge = ros.RosBridge()
    seen = []
    bridge.when_ready(seen.append)
    bridge.start()
    assert wait_for(lambda: seen == [None])
    assert 'rclpy not available' in bridge.error and bridge.available is False
    bridge.when_ready(seen.append)  # after the fact: called at once
    assert seen == [None, None]


def test_diagnostic_levels():
    assert ros_health.level_name(b'\x00') == 'ok'
    assert ros_health.level_name(b'\x01') == 'warn'
    assert ros_health.level_name(2) == 'error'
    assert ros_health.level_name(b'\x09') == 'unknown'


def test_echo_payload_is_plain_and_bounded():
    import array

    data = ros_graph.jsonable(
        {'a': array.array('d', [1.0, 2.0]), 'b': b'\x01\x02', 'c': (1, 'x'), 'd': object}
    )
    assert (
        data['a'] == [1.0, 2.0]
        and data['b'] == [1, 2]
        and data['c'] == [1, 'x']
        and isinstance(data['d'], str)
    )
    assert ros_graph.cut({'x': 1}) == {'x': 1}
    long = ros_graph.cut({'x': 'y' * 10000})
    assert (
        isinstance(long, str)
        and long.endswith('(cut)')
        and len(long) < ros_graph.ECHO_MAX_CHARS + 20
    )


def test_internal_services_are_flagged():
    assert ros_graph.is_internal_service('/arm_driver/get_parameters')
    assert ros_graph.is_internal_service('/fibonacci/_action/send_goal')
    assert not ros_graph.is_internal_service('/arm/power_on')


def test_echo_rate():
    echo = ros_graph._Echo('/t', 'std_msgs/msg/String')
    now = time.time()
    for i in range(11):
        echo.stamps.append(now - 1 + i * 0.1)
    assert echo.rate(now) == 10.0
