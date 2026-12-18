"""Arm sources for the braco web page: telemetry plus a small set of commands.

    RosArm     the real arm through arm_driver (ROS 2), the only way to the real arm
    GazeboArm  the arm simulated in Gazebo (ROS 2, PC only)
    MockArm    synthetic data, for developing the page without the arm

The page never opens the serial port: arm_driver owns it (docs/architecture/architecture.md).

All of them expose start(), snapshot(), stop_motion(), go_to_pose(), move_joint()
and wake_up() (leave rest, servos on, no movement); RosArm and MockArm also
set_rest(), set_gripper(), set_led() and release_stop(): their STOP latches like arm_driver's
(docs/decisions/ADR-0005-stop-latch.md) and snapshot()["stopped"] shows it.
release_joint() and release_all() free the joints to move them by hand: snapshot()["released"] says
which are free, and nothing moves the arm until they are locked again (release_joint, wake_up).
take_control() / release_control() follow the page's control lease: RosArm asks arm_driver
for the control (docs/decisions/ADR-0002-unique-control.md), the others have nobody to ask.
snapshot()["capabilities"] tells the page which of these a source supports.
Commands only come from explicit actions on the page; nothing here powers the
servos or moves the arm by itself, and no setting is written.
"""

import math
import random
import threading
import time

from . import ros
from .ros_health import level_name
from .session import ControlError

# Same thresholds as TEMP_WARM_C / TEMP_HOT_C in ros2_ws/src/mycobot_cpp/includes/mycobot.hpp.
# Only the mock uses them: on the real arm the level comes from temperature_monitor (/diagnostics).
TEMP_WARM_C = 55
TEMP_HOT_C = 65

# JOINT_LIMITS from mycobot.hpp, used by the mock
JOINT_LIMITS = [(-166, 166), (-138, 138), (-149, 149), (-149, 149), (-153, 158), (-178, 178)]

# myCobot 280 standard DH: theta offset (rad), d (mm), a (mm), alpha (rad).
DH = [
    (0, 131.22, 0, math.pi / 2),
    (-math.pi / 2, 0, -110.4, 0),
    (0, 0, -96, 0),
    (-math.pi / 2, 63.4, 0, math.pi / 2),
    (math.pi / 2, 75.05, 0, -math.pi / 2),
    (0, 45.6, 0, 0),
]

# Fixed poses, same as ZERO_ANGLES / PARK_ANGLES in ros2_ws/src/mycobot_cpp/includes/mycobot.hpp
# (J3 -148: just inside the J3 limit)
POSES = {'park': [0, 131, -148, 146, 4.5, 0], 'zero': [0, 0, 0, 0, 0, 0]}
POSE_SPEED = 30
POSE_HOLD = 10  # mock only: seconds to stay in the pose before wandering again

# Gazebo (ros2_control) source: braco_bringup sim:=true. Joint names are braco_description's
# (the same as arm_driver's /joint_states); override them with GZ_JOINT_NAMES (comma
# separated) if the simulated model differs. The topic is arm_controller's, from
# ros2_ws/src/braco_description/config/controllers.yaml.
GZ_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
GZ_STATE_TOPIC = '/joint_states'
GZ_TRAJ_TOPIC = '/arm_controller/joint_trajectory'
GZ_DEG_PER_SPEED = 1.0  # the arm's speed (1-100) in degrees per second
GZ_MIN_MOVE_TIME = 0.5  # seconds, so a tiny move is not an instant jump
GZ_MOVING_EPS = 0.05  # degrees: smaller changes between two states count as standing still
GZ_GRIPPER_JOINT = 'gripper_controller'  # the gripper's master joint
GZ_GRIPPER_RANGE = (-0.74, 0.15)  # its limits in braco.urdf, rad: closed, open
GZ_STALE_AFTER = 2.0  # seconds without /joint_states before the page shows "disconnected"

# arm_driver (ROS 2) source: same values as ros2_ws/src/braco_bringup/src/arm_moves.cpp.
# The driver stops the arm when no motion command arrives for 300 ms, so a move is a
# stream of targets at most ROS_STEP_DEG ahead of the real angles, resent every ROS_RESEND_S.
ROS_STEP_DEG = 15.0
ROS_RESEND_S = 0.1
ROS_TOLERANCE_DEG = 2.0
ROS_MOVE_TIMEOUT = 20.0
ROS_PARK_SETTLE_S = 0.5  # same pause as `make park` before it releases the servos
# arm_driver refuses a release while it counts the arm as moving: ask again, like `make park`
ROS_RELEASE_TRIES = 5
ROS_RELEASE_RETRY_S = 0.3
ROS_STATE_TIMEOUT = 0.5  # older /joint_states = no feedback for a move
ROS_STALE_AFTER = 2.0  # seconds without /joint_states before the page shows "disconnected"
# /arm/get_gripper: a read keeps arm_driver's serial port ~10 ms, 30 ms at most, and a STOP waits
# for it. So only while the arm is still, and slowly.
ROS_GRIPPER_PERIOD = 1.0
ROS_GRIPPER_TIMEOUT = 1.0
ROS_SOURCE = 'web'  # ArmCommand.source and the control owner name of the page
# /diagnostics from temperature_monitor: "mycobot: J<n> servo temperature", level -> temp level
DIAG_TEMP_NAME = 'mycobot: J{} servo temperature'
DIAG_TEMP_LEVELS = {'ok': 'normal', 'warn': 'warm', 'error': 'hot'}

ANGLE_PERIOD = 0.2  # 5 Hz
STATE_PERIOD = 1.0  # power / moving
TEMP_PERIOD = 2.0  # same as temps_lcd.cpp: temperatures change slowly
MOCK_MOVE_S = 3.0  # any move of the mock
MOCK_GRIPPER_S = 1.2  # a full open or close, as on the real gripper
MOCK_STOP_HOLD_S = 3.0  # like arm_driver's stop_hold_s: the mock's STOP latches the same way


class RestingError(RuntimeError):
    """The arm is resting (servos released): wake_up() first."""


def check_awake(resting):
    if resting:
        raise RestingError('arm is resting, wake it up first')


class StoppedError(RuntimeError):
    """A STOP is latched (ADR-0005): release_stop() first, stop_hold_s after the last STOP."""


def check_not_stopped(stopped):
    if stopped:
        raise StoppedError('STOP latched: release the STOP first')


class RefusedError(RuntimeError):
    """The arm's state does not allow it now (a joint is free, the arm moves...)."""


def check_locked(released):
    """A motion command would lock a free joint in the hand of whoever holds it."""
    free = ['J{}'.format(i) for i, r in enumerate(released or [], 1) if r]
    if free:
        raise RefusedError('free to move by hand: {}; lock first'.format(', '.join(free)))


def temp_level(celsius):
    if celsius is None:
        return None
    if celsius >= TEMP_HOT_C:
        return 'hot'
    if celsius >= TEMP_WARM_C:
        return 'warm'
    return 'normal'


def dh_coords(angles):
    """Flange position from the arm's DH parameters (same as the 3D view)."""
    m = [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
    for (offset, d, a, alpha), q in zip(DH, angles):
        th = math.radians(q) + offset
        c, s, ca, sa = math.cos(th), math.sin(th), math.cos(alpha), math.sin(alpha)
        t = [
            [c, -s * ca, s * sa, a * c],
            [s, c * ca, -c * sa, a * s],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
        m = [[sum(m[i][k] * t[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
    return [
        round(m[0][3], 1),
        round(m[1][3], 1),
        round(m[2][3], 1),
        round(angles[3], 2),
        round(angles[4], 2),
        round(angles[5], 2),
    ]


class _Base:
    CAPABILITIES = ('stop', 'poses', 'joints', 'wake')

    def __init__(self):
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._state = {
            'mock': False,
            'source': 'real',  # real | mock | gazebo
            'connected': False,
            'error': None,
            'angles': None,
            'coords': None,
            'temps': None,
            'temp_levels': None,
            'volts': None,  # servo supply voltage per joint, V
            'power_on': None,
            'resting': False,  # rest mode (motion refused): set_rest() sets it, wake_up() clears
            'stopped': False,  # STOP latched (ADR-0005): stop_motion() sets, release_stop() clears
            'released': None,  # per joint: free to move by hand. None: the source does not say
            'moving': None,
            'gripper': None,  # "open" | "closed" | None (unknown), last commanded
            'gripper_open': None,  # how open it is now, 0 (closed) .. 100 (open); None: not known
            'led': None,  # [r, g, b] 0-255, last commanded
            'control_owner': None,  # arm_driver's control owner ("web", "joystick"...; "" free)
            'notice': None,  # {"t", "text"}: for the operators to know (move timed out...)
            'capabilities': list(self.CAPABILITIES),
            'updated': None,
        }

    def snapshot(self):
        with self._lock:
            return dict(self._state)

    def _update(self, **fields):
        with self._lock:
            self._state.update(fields)
            self._state['updated'] = time.time()

    def close(self):
        """Stop the polling thread (server shutdown, tests)."""
        self._closed.set()

    def _set_temps(self, temps):
        levels = [temp_level(t) for t in temps] if temps else None
        self._update(temps=temps, temp_levels=levels)

    def _set_released(self, released):
        before = self.snapshot()['released'] or []
        fields = {'released': [bool(r) for r in released]}
        if all(released):
            fields['power_on'] = False
        elif any(before):  # some torque is back. All False at the start says nothing: not read
            fields['power_on'] = True
        self._update(**fields)

    def take_control(self):
        """The page's lease was taken (or is still held). Nobody else to ask here."""

    def release_control(self):
        """The page's lease ended."""


class MockArm(_Base):
    """Synthetic arm: slow sine waves inside the joint limits, warming servos."""

    CAPABILITIES = (
        'stop',
        'poses',
        'joints',
        'wake',
        'rest',
        'gripper',
        'led',
        'release_stop',
        'release',
    )

    def __init__(self):
        super().__init__()
        self._last_stop = 0.0
        self._t0 = time.time()
        self._temps = [32.0, 35.0, 36.0, 38.0, 34.0, 31.0]
        self._volts = [12.0] * 6
        self._stopped_until = 0.0
        self._frozen = None
        self._pose = None  # (angles, started_at, from_angles) while holding a pose
        self._gripper_target = 100.0
        self._update(
            mock=True,
            source='mock',
            connected=True,
            power_on=True,
            gripper_open=100.0,
            released=[False] * 6,
        )

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last_temp = 0.0
        while not self._closed.is_set():
            now = time.time()
            snap = self.snapshot()
            if snap['resting']:
                angles, moving = self._frozen, False  # resting: servos released
            elif snap['stopped'] or now < self._stopped_until:
                angles, moving = self._frozen, False
            elif self._pose and now < self._pose[1] + MOCK_MOVE_S + POSE_HOLD:
                target, started, origin = self._pose
                k = min(1.0, (now - started) / MOCK_MOVE_S)
                angles = [round(o + (g - o) * k, 2) for o, g in zip(origin, target)]
                moving = k < 1.0
            else:
                t = now - self._t0
                angles = [
                    round(0.55 * hi * math.sin(t * (0.15 + 0.05 * i) + i), 2)
                    for i, (_, hi) in enumerate(JOINT_LIMITS)
                ]
                moving = True
            self._frozen = angles
            coords = self._fake_coords(angles)
            step = 100.0 * ANGLE_PERIOD / MOCK_GRIPPER_S
            opening = snap['gripper_open']
            opening += max(-step, min(step, self._gripper_target - opening))
            self._update(angles=angles, coords=coords, moving=moving, gripper_open=opening)

            if now - last_temp >= TEMP_PERIOD:
                last_temp = now
                for i in range(6):
                    drift = random.uniform(-0.3, 0.9) if moving else random.uniform(-0.8, 0.1)
                    self._temps[i] = min(72.0, max(28.0, self._temps[i] + drift))
                self._set_temps([int(round(t)) for t in self._temps])
                # the supply sags a little while the joints move
                self._volts = [
                    round(
                        12.0 - (random.uniform(0.2, 0.9) if moving else random.uniform(0.0, 0.2)),
                        1,
                    )
                    for _ in range(6)
                ]
                self._update(volts=self._volts)

            self._closed.wait(ANGLE_PERIOD)

    @staticmethod
    def _fake_coords(angles):
        return dh_coords(angles)

    def stop_motion(self):
        self._pose = None
        self._stopped_until = time.time() + 5
        self._last_stop = time.time()  # a second STOP restarts the hold
        self._set_released([False] * 6)  # like the real arm: a stop locks the joints
        self._update(stopped=True)

    def release_stop(self):
        if not self.snapshot()['stopped']:
            return
        left = self._last_stop + MOCK_STOP_HOLD_S - time.time()
        if left > 0:
            raise StoppedError(
                'release refused: {:.1f} s left of the hold after the last STOP'.format(left)
            )
        self._stopped_until = math.inf  # like the real arm: still until a new command
        self._update(stopped=False)

    def _check_can_move(self):
        s = self.snapshot()
        check_not_stopped(s['stopped'])
        check_awake(s['resting'])
        check_locked(s['released'])

    def release_joint(self, index, free):
        s = self.snapshot()
        if free:
            self._check_can_release()
        else:
            check_awake(s['resting'])
        released = list(s['released'])
        released[index] = bool(free)
        self._set_released(released)

    def release_all(self):
        self._check_can_release()
        self._set_released([True] * 6)

    def _check_can_release(self):
        check_not_stopped(self.snapshot()['stopped'])
        if self._pose and time.time() < self._pose[1] + MOCK_MOVE_S:
            raise RefusedError('release refused: the arm is moving')
        self._pose = None
        self._stopped_until = math.inf  # no more wandering: still until a new command

    def go_to_pose(self, name, speed=POSE_SPEED):
        if name not in POSES:
            raise ValueError('unknown pose: ' + name)
        self._check_can_move()
        self._start_move(POSES[name])

    def move_joint(self, index, angle, speed=POSE_SPEED):
        self._check_can_move()
        target = list(self._frozen or [0.0] * 6)
        target[index] = angle
        self._start_move(target)

    def wake_up(self):
        check_not_stopped(self.snapshot()['stopped'])
        self._set_released([False] * 6)
        self._update(power_on=True, resting=False)  # stays where it is

    def set_rest(self, on):
        if not on:
            check_not_stopped(self.snapshot()['stopped'])
        self._pose = None
        self._stopped_until = time.time() + 5
        self._update(resting=bool(on))

    def set_gripper(self, closed):
        self._check_can_move()
        self._gripper_target = 0.0 if closed else 100.0
        self._update(gripper='closed' if closed else 'open')

    def set_led(self, r, g, b):
        self._update(led=[int(r), int(g), int(b)])

    def _start_move(self, target):
        self._update(power_on=True, resting=False)
        origin = list(self._frozen or [0.0] * 6)
        self._stopped_until = 0.0
        self._pose = (target, time.time(), origin)


class _ReleaseClient(_Base):
    """Releases and locks joints through the services of arm_driver, or of Gazebo's sim_servos.

    sub  /arm/released_joints     the joints free to move by hand (latched)
    srv  /arm/release_joint       frees one joint or locks it again
    srv  /arm/release_servos      frees the six
    srv  /arm/power_on            locks the six
    """

    def __init__(self, bridge=None):
        super().__init__()
        self._bridge = bridge or ros.bridge
        self._types = {}
        self._clients = {}

    def _setup_release(self, node):
        """Needs braco_interfaces: ImportError without it."""
        from braco_interfaces.msg import ReleasedJoints
        from braco_interfaces.srv import ReleaseJoint
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_srvs.srv import Trigger

        self._types.update({'ReleaseJoint': ReleaseJoint, 'Trigger': Trigger})
        self._clients.update(
            {
                'power_on': node.create_client(Trigger, '/arm/power_on'),
                'release_servos': node.create_client(Trigger, '/arm/release_servos'),
                'release_joint': node.create_client(ReleaseJoint, '/arm/release_joint'),
            }
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            ReleasedJoints, '/arm/released_joints', self._on_released_joints, latched
        )

    def _on_released_joints(self, msg):
        self._set_released(list(msg.released))

    def _ask_release(self, name, request):
        """The driver decides: refused during a STOP, while the arm moves or a mission has it."""
        result = self._bridge.call(self._clients[name], request)
        if not result.success:
            raise RefusedError(result.message or name + ' refused')

    def release_joint(self, index, free):
        """Free one joint (index 0-5) to move it by hand, or lock it where it is."""
        self._ready()
        request = self._types['ReleaseJoint'].Request(joint=index + 1, release=bool(free))
        self._ask_release('release_joint', request)  # /arm/released_joints confirms it

    def release_all(self):
        """Free the six joints where they are: no park, no rest mode."""
        self._ready()
        self._ask_release('release_servos', self._types['Trigger'].Request())


class GazeboArm(_ReleaseClient):
    """Arm simulated in Gazebo, read and commanded through ROS 2.

    Uses the shared node of ros.py, so it only works where ROS is sourced (the
    sim container). Reads sensor_msgs/JointState and commands a
    joint_trajectory_controller. There are no temperatures or servo power in
    simulation: those stay None. braco_simulation's sim_servos.py serves the release of the
    joints, as a state only: the capability appears with its first message.
    """

    def __init__(
        self, joint_names=None, state_topic=GZ_STATE_TOPIC, traj_topic=GZ_TRAJ_TOPIC, bridge=None
    ):
        super().__init__(bridge)
        self.joint_names = list(joint_names or GZ_JOINT_NAMES)
        self.state_topic = state_topic
        self.traj_topic = traj_topic
        self._publisher = None
        self._msgs = None
        self._last_msg = 0.0
        self._last_move = 0.0
        self._update(
            source='gazebo', connected=False, power_on=True, error='waiting for ' + state_topic
        )

    def start(self):
        self._bridge.start()
        self._bridge.when_ready(self._setup)
        self._thread = threading.Thread(target=self._watch, daemon=True)
        self._thread.start()

    def close(self):
        super().close()
        thread = getattr(self, '_thread', None)
        if thread is not None:
            thread.join(timeout=5)

    def _setup(self, node):
        if node is None:
            self._update(
                connected=False,
                error='{}, run inside the sim container'.format(self._bridge.error),
            )
            return
        from builtin_interfaces.msg import Duration
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        node.create_subscription(JointState, self.state_topic, self._on_joint_state, 10)
        self._msgs = (Duration, JointTrajectory, JointTrajectoryPoint)
        self._publisher = node.create_publisher(JointTrajectory, self.traj_topic, 10)
        try:
            self._setup_release(node)
        except ImportError as e:  # the arm still moves without it
            print('braco: no release of the joints, build the workspace ({})'.format(e))

    def _on_released_joints(self, msg):
        super()._on_released_joints(msg)
        self._update(capabilities=[*self.CAPABILITIES, 'release'])

    def _watch(self):
        while not self._closed.wait(0.1):
            self._check_stale()

    def _on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        missing = [n for n in self.joint_names if n not in positions]
        if missing:
            self._update(connected=False, error='joint_states has no joint ' + ', '.join(missing))
            return
        angles = [round(math.degrees(positions[n]), 2) for n in self.joint_names]
        now = time.time()
        previous = self.snapshot()['angles']
        if previous is None or max(abs(a - b) for a, b in zip(angles, previous)) > GZ_MOVING_EPS:
            self._last_move = now
        self._last_msg = now
        self._update(
            angles=angles,
            coords=dh_coords(angles),
            connected=True,
            error=None,
            moving=now - self._last_move < 0.5,
            gripper_open=self._gripper_open(positions.get(GZ_GRIPPER_JOINT)),
        )

    @staticmethod
    def _gripper_open(position):
        if position is None:  # a model without the actuated gripper
            return None
        closed, opened = GZ_GRIPPER_RANGE
        return round(max(0.0, min(100.0, 100 * (position - closed) / (opened - closed))), 1)

    def _check_stale(self):
        if self._last_msg and time.time() - self._last_msg > GZ_STALE_AFTER:
            self._last_msg = 0.0
            self._update(
                connected=False,
                moving=None,
                gripper_open=None,
                error='no {} for {:.0f} s, is Gazebo running?'.format(
                    self.state_topic, GZ_STALE_AFTER
                ),
            )

    def _ready(self):
        if self._publisher is None:
            raise RuntimeError('ROS 2 not ready')

    def _send(self, target, seconds):
        self._ready()
        Duration, JointTrajectory, JointTrajectoryPoint = self._msgs
        point = JointTrajectoryPoint()
        point.positions = [math.radians(a) for a in target]
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        trajectory = JointTrajectory()
        trajectory.joint_names = list(self.joint_names)
        trajectory.points = [point]
        self._publisher.publish(trajectory)

    def _current(self):
        angles = self.snapshot()['angles']
        if angles is None:
            raise RuntimeError('no joint states from Gazebo yet')
        return angles

    def _move_to(self, target, speed):
        check_locked(self.snapshot()['released'])
        seconds = max(
            GZ_MIN_MOVE_TIME,
            max(abs(t - c) for t, c in zip(target, self._current())) / (speed * GZ_DEG_PER_SPEED),
        )
        self._send(target, seconds)

    def stop_motion(self):
        self._send(self._current(), 0.1)  # a new trajectory replaces the running one
        if any(self.snapshot()['released'] or []):  # as on the real arm: a stop locks the joints
            self._lock_all()

    def go_to_pose(self, name, speed=POSE_SPEED):
        if name not in POSES:
            raise ValueError('unknown pose: ' + name)
        self._move_to([float(a) for a in POSES[name]], speed)

    def move_joint(self, index, angle, speed=POSE_SPEED):
        target = list(self._current())
        target[index] = angle
        self._move_to(target, speed)

    def wake_up(self):
        """Lock the joints. Nothing else to do: the simulated servos never rest."""
        if 'release' in self.snapshot()['capabilities']:
            self._lock_all()

    def _lock_all(self):
        self._ask_release('power_on', self._types['Trigger'].Request())


class RosArm(_ReleaseClient):
    """The real arm through arm_driver (ros2_ws/src/braco_driver/src/arm_driver.cpp).

    arm_driver owns the serial port; this source only uses its ROS interface:

        sub  /joint_states            angles (radians, joint1..joint6)
        sub  /arm/servo_temperatures  temperatures (valid = false: no answer)
        sub  /arm/read_only           rest mode (latched)
        sub  /arm/stopped             STOP latch (latched, ADR-0005): a running move is cancelled
        pub  /arm/command             STOP / HALT / ALL_ANGLES, streamed (see ROS_STEP_DEG)
        pub  /arm/led                 Atom LED colour
        srv  /arm/set_gripper, /arm/set_read_only
        srv  /arm/get_gripper         how open the gripper is, every second while the arm is still
        srv  /arm/release_stop        clears the STOP latch (refused for 3 s after the STOP)

        sub  /arm/control_owner       who may move the arm (latched)
        sub  /diagnostics             temperature levels, from temperature_monitor
        srv  /arm/take_control        while the page's lease is held (source "web")
        and _ReleaseClient's, to release and lock the joints

    A move runs in a worker thread that resends bounded steps until the arm is
    within ROS_TOLERANCE_DEG of the target, exactly like ArmMoves::moveTo(). A
    newer command or STOP cancels it, and so does losing the control (the joystick
    forced it); if the web server dies, the driver's 300 ms watchdog stops the arm.
    on_control_lost(owner) is called (from a ROS thread) when another client takes it.
    """

    CAPABILITIES = (
        'stop',
        'poses',
        'joints',
        'wake',
        'rest',
        'gripper',
        'led',
        'release_stop',
        'release',
    )

    def __init__(self, bridge=None):
        super().__init__(bridge)
        self._cmd_pub = None
        self._led_pub = None
        self._last_msg = 0.0
        self._last_move = 0.0
        self._last_gripper = 0.0
        self._motion = 0  # bumped by every command; a worker stops when it changes
        self._motion_lock = threading.Lock()
        self.on_control_lost = None
        self._update(source='ros', connected=False, error='waiting for arm_driver (/joint_states)')

    # ---- setup ----------------------------------------------------------------

    def start(self):
        self._bridge.start()
        self._bridge.when_ready(self._setup)
        self._thread = threading.Thread(target=self._watch, daemon=True)
        self._thread.start()

    def close(self):
        super().close()
        thread = getattr(self, '_thread', None)
        if thread is not None:
            thread.join(timeout=5)

    def _setup(self, node):
        if node is None:
            self._update(connected=False, error=self._bridge.error)
            return
        try:
            from braco_interfaces.msg import ArmCommand, ServoTemperatures, ServoVoltages
            from braco_interfaces.srv import GetGripper, TakeControl

            self._setup_release(node)
        except ImportError as e:
            self._update(
                connected=False,
                error='braco_interfaces not found, build and source the workspace ({})'.format(e),
            )
            return
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, ColorRGBA, String
        from std_srvs.srv import SetBool, Trigger

        types = {
            'ArmCommand': ArmCommand,
            'ColorRGBA': ColorRGBA,
            'SetBool': SetBool,
            'TakeControl': TakeControl,
            'GetGripper': GetGripper,
        }
        self._types.update(types)
        node.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        node.create_subscription(ServoTemperatures, '/arm/servo_temperatures', self._on_temps, 10)
        node.create_subscription(ServoVoltages, '/arm/servo_voltages', self._on_volts, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Bool, '/arm/read_only', self._on_read_only, latched)
        node.create_subscription(Bool, '/arm/stopped', self._on_stopped, latched)
        node.create_subscription(String, '/arm/control_owner', self._on_control_owner, latched)
        self._cmd_pub = node.create_publisher(ArmCommand, '/arm/command', 10)
        self._led_pub = node.create_publisher(ColorRGBA, '/arm/led', 10)
        clients = {
            'set_gripper': node.create_client(SetBool, '/arm/set_gripper'),
            'get_gripper': node.create_client(GetGripper, '/arm/get_gripper'),
            'set_read_only': node.create_client(SetBool, '/arm/set_read_only'),
            'take_control': node.create_client(TakeControl, '/arm/take_control'),
            'release_stop': node.create_client(Trigger, '/arm/release_stop'),
        }
        self._clients.update(clients)

    # ---- telemetry --------------------------------------------------------------

    def _on_joint_state(self, msg):
        if len(msg.position) < 6:
            return
        names = list(msg.name)
        wanted = ['joint{}'.format(i) for i in range(1, 7)]
        if all(n in names for n in wanted):
            positions = [msg.position[names.index(n)] for n in wanted]
        else:
            positions = list(msg.position[:6])
        angles = [round(math.degrees(p), 2) for p in positions]
        now = time.time()
        previous = self.snapshot()['angles']
        if previous is None or max(abs(a - b) for a, b in zip(angles, previous)) > GZ_MOVING_EPS:
            self._last_move = now
        self._last_msg = now
        self._update(
            angles=angles,
            coords=dh_coords(angles),
            connected=True,
            error=None,
            moving=now - self._last_move < 0.5,
        )

    def _on_temps(self, msg):
        # The levels come from /diagnostics (temperature_monitor), not from a copy of the limits
        self._update(temps=[int(c) for c in msg.celsius] if msg.valid else None)

    def _on_volts(self, msg):
        self._update(volts=[round(float(v), 1) for v in msg.volts] if msg.valid else None)

    def _on_diagnostics(self, msg):
        levels = list(self.snapshot()['temp_levels'] or [None] * 6)
        seen = False
        for status in msg.status:
            if status.name == 'mycobot: servo temperatures':  # STALE: no data at all
                self._update(temp_levels=None)
                return
            for j in range(6):
                if status.name == DIAG_TEMP_NAME.format(j + 1):
                    levels[j] = DIAG_TEMP_LEVELS.get(level_name(status.level))
                    seen = True
        if seen:
            self._update(temp_levels=levels)

    def _on_read_only(self, msg):
        self._update(resting=bool(msg.data))

    def _on_stopped(self, msg):
        stopped = bool(msg.data)
        if stopped:
            # Whoever sent the STOP: a move of ours must not go on after the release
            self._cancel()
        self._update(stopped=stopped)

    def _on_control_owner(self, msg):
        owner = str(msg.data)
        self._update(control_owner=owner)
        if owner != ROS_SOURCE:
            self._cancel()  # a running move stops streaming (no STOP: it is not ours to send)
            if owner and self.on_control_lost is not None:
                self.on_control_lost(owner)

    def _watch(self):
        while not self._closed.wait(0.2):
            if self._last_msg and time.time() - self._last_msg > ROS_STALE_AFTER:
                self._last_msg = 0.0
                self._update(
                    connected=False,
                    moving=None,
                    gripper_open=None,
                    error='no /joint_states for {:.0f} s, is arm_driver running? '
                    '(make logs)'.format(ROS_STALE_AFTER),
                )
            self._read_gripper()

    def _read_gripper(self):
        """arm_driver does not publish the gripper, and not only the page moves it: ask."""
        s = self.snapshot()
        now = time.monotonic()
        if not s['connected'] or s['moving'] or now - self._last_gripper < ROS_GRIPPER_PERIOD:
            return
        self._last_gripper = now
        try:
            request = self._types['GetGripper'].Request()
            result = self._bridge.call(
                self._clients['get_gripper'], request, timeout=ROS_GRIPPER_TIMEOUT
            )
        except Exception:
            return  # no answer: the last value stays, the next read is in a second
        if result.success:  # a lost reply is normal (arm_driver asks the arm once)
            self._update(gripper_open=float(result.value))

    def _fresh_angles(self):
        if not self._last_msg or time.time() - self._last_msg > ROS_STATE_TIMEOUT:
            return None
        return self.snapshot()['angles']

    def _notice(self, text):
        self._update(notice={'t': time.time(), 'text': text})

    # ---- low level ----------------------------------------------------------------

    def _ready(self):
        if self._cmd_pub is None:
            raise RuntimeError(self._bridge.error or 'ROS 2 not ready')

    def _service(self, name, data=None):
        self._ready()
        srv = self._types['SetBool' if data is not None else 'Trigger']
        request = srv.Request(data=data) if data is not None else srv.Request()
        result = self._bridge.call(self._clients[name], request)
        if not result.success:
            raise RuntimeError(result.message or name + ' failed')
        return result.message

    def _publish_angles(self, angles, speed):
        ArmCommand = self._types['ArmCommand']
        self._cmd_pub.publish(
            ArmCommand(
                type=ArmCommand.ALL_ANGLES,
                angles_deg=[float(a) for a in angles],
                speed=int(speed),
                source=ROS_SOURCE,
            )
        )

    def _publish_stop(self, emergency=True):
        """STOP latches the arm until make resume (ADR-0005); HALT is a routine stop."""
        ArmCommand = self._types['ArmCommand']
        kind = ArmCommand.STOP if emergency else ArmCommand.HALT
        self._cmd_pub.publish(ArmCommand(type=kind, source=ROS_SOURCE))

    def _has_control(self):
        return self.snapshot()['control_owner'] == ROS_SOURCE

    def _cancel(self):
        with self._motion_lock:
            self._motion += 1
            return self._motion

    def _start_move(self, target, speed, on_arrival=None):
        """Stream `target` in a worker thread; on_arrival() runs there once it is reached."""
        token = self._cancel()
        threading.Thread(
            target=self._stream, args=(token, list(target), speed, on_arrival), daemon=True
        ).start()
        return token

    def _park_finish(self, token):
        """Like `make park`: let the arm settle, release the servos, then enter rest mode."""
        if (
            self._closed.wait(ROS_PARK_SETTLE_S)
            or token != self._motion
            or not self._has_control()
        ):
            return  # STOP, a newer command or a lost control: do not release a moving arm
        try:
            for left in reversed(range(ROS_RELEASE_TRIES)):
                try:
                    self._ask_release('release_servos', self._types['Trigger'].Request())
                    break
                except RefusedError:
                    if not left:
                        raise
                if self._closed.wait(ROS_RELEASE_RETRY_S) or token != self._motion:
                    return
            self._update(power_on=False)
            self._service('set_read_only', True)
            self._update(resting=True)
        except Exception as e:
            self._notice('park: the arm arrived but the servos were not released ({})'.format(e))

    def _stream(self, token, target, speed, on_arrival=None):
        end = time.monotonic() + ROS_MOVE_TIMEOUT
        while token == self._motion and not self._closed.is_set():
            angles = self._fresh_angles()
            if angles is not None:
                deviation = max(abs(a - p) for a, p in zip(angles, target))
                if deviation <= ROS_TOLERANCE_DEG:
                    if on_arrival is not None:
                        on_arrival(token)
                    return
                # Same fraction for every joint, so they all arrive together
                scale = min(1.0, ROS_STEP_DEG / deviation)
                self._publish_angles(
                    [round(a + (p - a) * scale, 1) for a, p in zip(angles, target)], speed
                )
            if time.monotonic() >= end:
                break
            self._closed.wait(ROS_RESEND_S)
        if token == self._motion and not self._closed.is_set() and self._has_control():
            self._publish_stop(emergency=False)
            self._notice(
                'target not reached in {:.0f} s (or no feedback): arm stopped'.format(
                    ROS_MOVE_TIMEOUT
                )
            )

    # ---- control owner ----------------------------------------------------------------

    def _control_call(self, release=False):
        self._ready()
        TakeControl = self._types['TakeControl']
        request = TakeControl.Request(source=ROS_SOURCE, force=False, release=release)
        return self._bridge.call(self._clients['take_control'], request)

    def take_control(self):
        """Become arm_driver's control owner, or renew it.

        ControlError if another client has it.
        """
        result = self._control_call()
        self._update(control_owner=result.owner)
        if not result.success:
            raise ControlError(result.message or 'the arm is controlled by ' + result.owner)

    def release_control(self):
        """Give the control back; best effort (arm_driver frees it after control_idle_s anyway)."""
        self._cancel()
        try:
            result = self._control_call(release=True)
            self._update(control_owner=result.owner)
        except Exception as e:  # driver gone or not ready: nothing to give back
            print('braco: release control: {}'.format(e))

    # ---- commands -------------------------------------------------------------------

    def _check_can_move(self):
        self._ready()
        if self._fresh_angles() is None:
            raise RuntimeError('no fresh /joint_states from arm_driver')
        s = self.snapshot()
        check_not_stopped(s['stopped'])
        check_awake(s['resting'])
        check_locked(s['released'])

    def stop_motion(self):
        """The emergency STOP: arm_driver latches it until release_stop()."""
        self._ready()
        self._cancel()
        self._publish_stop()

    def release_stop(self):
        """Clear the STOP latch. Nothing moves: a client takes the control and commands again."""
        self._ready()
        request = self._types['Trigger'].Request()
        result = self._bridge.call(self._clients['release_stop'], request)
        if not result.success:  # inside the hold: the driver says how long is left
            raise StoppedError(result.message or 'release refused')
        self._update(stopped=False)  # /arm/stopped confirms it

    def go_to_pose(self, name, speed=POSE_SPEED):
        if name not in POSES:
            raise ValueError('unknown pose: ' + name)
        self._check_can_move()
        self._start_move(POSES[name], speed, self._park_finish if name == 'park' else None)

    def move_joint(self, index, angle, speed=POSE_SPEED):
        self._check_can_move()
        target = list(self._fresh_angles())
        target[index] = float(angle)
        self._start_move(target, speed)

    def wake_up(self):
        """Leave rest mode and power the servos on: every joint locks where it is."""
        self._ready()
        check_not_stopped(self.snapshot()['stopped'])
        self._cancel()
        self._service('set_read_only', False)
        self._service('power_on')
        self._update(power_on=True, resting=False)

    def set_rest(self, on):
        """Rest mode on/off without moving: motion is refused, temperatures keep coming."""
        self._ready()
        if on:
            self._cancel()
        else:
            check_not_stopped(self.snapshot()['stopped'])
        self._service('set_read_only', bool(on))
        self._update(resting=bool(on))

    def set_gripper(self, closed):
        self._ready()
        s = self.snapshot()
        check_not_stopped(s['stopped'])
        check_awake(s['resting'])
        self._service('set_gripper', bool(closed))
        self._update(gripper='closed' if closed else 'open')

    def set_led(self, r, g, b):
        self._ready()
        ColorRGBA = self._types['ColorRGBA']
        self._led_pub.publish(ColorRGBA(r=r / 255.0, g=g / 255.0, b=b / 255.0, a=1.0))
        self._update(led=[int(r), int(g), int(b)])
