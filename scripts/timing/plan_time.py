#!/usr/bin/env python3
"""Planning time of move_group: plan-only requests, nothing is executed.

Sends the cases of plan_cases.yaml to move_group's /move_action with plan_only, --repeat times
each, one case after the other in every round (so a slow period, a hot board for example, hits
every case alike). Each request is built as /move_to_pose builds it: group `arm`, the tcp at a
pose of braco_mission's goal_set.yaml, joint3 kept at or below --elbow-max-deg, one attempt,
--planning-time seconds at most. The start state is fixed by the case, so the same problem is
planned on every machine.

Two times per request:
  planning time  move_group's own (MoveGroup result planning_time): the planner alone
  round trip     from sending the goal to its result, as a client sees it (DDS included)

The arm never moves: plan_only is set, and move_group does not execute a plan-only goal.

    python3 plan_time.py --label raspberry-pi --repeat 20 --out /ws/bags/timing/plan.md \\
        --raw /ws/bags/timing/plan-raspberry-pi.csv

Appends one Markdown row per case to --out (writes the header first if the file is new).
"""

import argparse
import math
import os
import time

from stats import percentile

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CASES = os.path.join(HERE, 'plan_cases.yaml')
DEFAULT_GOAL_SET = os.path.join(
    HERE, '..', '..', 'ros2_ws', 'src', 'braco_mission', 'config', 'goal_set.yaml'
)

GROUP = 'arm'
TIP_LINK = 'tcp'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
ELBOW_JOINT = 'joint3'
# MoveGroupInterface's defaults, which /move_to_pose plans with: it sets no goal tolerance.
GOAL_POSITION_TOLERANCE_M = 1e-4
GOAL_ORIENTATION_TOLERANCE_RAD = 1e-3
QUAT_NORM_TOLERANCE = 1e-3  # as run_goal_set.py: far from unit length is a typo
SUCCESS = 1  # moveit_msgs/MoveItErrorCodes SUCCESS

HEADER = (
    '| machine | case | plans | ok | planning p50 ms | p99 ms | max ms '
    '| round trip p50 ms | max ms |\n'
    '|---|---|---|---|---|---|---|---|---|\n'
)
RAW_FIELDS = 'label,case,round,ok,error_code,planning_time_s,round_trip_s\n'


# ---- the cases (no ROS: test_timing.py) -----------------------------------------------------


def _finite_list(value, length, what):
    if (
        not isinstance(value, (list, tuple))
        or len(value) != length
        or not all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            for v in value
        )
    ):
        raise ValueError(f'{what}: expected {length} numbers, got {value!r}')
    return [float(v) for v in value]


def goal_poses(goal_set):
    """{name: (position, orientation)} of goal_set.yaml: its `start` and its `pose` goals."""
    if not isinstance(goal_set, dict) or not isinstance(goal_set.get('start'), dict):
        raise ValueError('goal set: needs a start pose')
    poses = {'start': goal_set['start']}
    for goal in goal_set.get('goals') or []:
        if isinstance(goal, dict) and isinstance(goal.get('pose'), dict):
            poses[goal.get('name')] = goal['pose']
    out = {}
    for name, pose in poses.items():
        position = _finite_list(pose.get('position'), 3, f'{name} position')
        orientation = _finite_list(pose.get('orientation'), 4, f'{name} orientation')
        if abs(math.sqrt(sum(v * v for v in orientation)) - 1.0) > QUAT_NORM_TOLERANCE:
            raise ValueError(f'{name}: orientation {orientation} is not a unit quaternion')
        out[name] = (position, orientation)
    return out


def parse_cases(cases_data, goal_set):
    """The cases, checked: [{'name', 'start': 6 joints, 'goal', 'position', 'orientation'}]."""
    poses = goal_poses(goal_set)
    cases = (cases_data or {}).get('cases') if isinstance(cases_data, dict) else None
    if not cases:
        raise ValueError('no cases')
    out = []
    for i, case in enumerate(cases):
        if not isinstance(case, dict) or not isinstance(case.get('name'), str):
            raise ValueError(f'case {i}: needs a name')
        name = case['name']
        if any(c['name'] == name for c in out):
            raise ValueError(f'case {name}: the name is used twice')
        goal = case.get('goal')
        if goal not in poses:
            raise ValueError(
                f'case {name}: goal {goal!r} is not a pose of the goal set '
                f'({", ".join(sorted(poses))})'
            )
        position, orientation = poses[goal]
        out.append(
            {
                'name': name,
                'start': _finite_list(case.get('start'), len(JOINTS), f'{name} start'),
                'goal': goal,
                'position': position,
                'orientation': orientation,
            }
        )
    return out


def select(cases, only):
    """The cases named in `only` (comma-separated, file order), all when it is empty."""
    if not only:
        return cases
    names = [n.strip() for n in only.split(',') if n.strip()]
    unknown = [n for n in names if not any(c['name'] == n for c in cases)]
    if unknown:
        raise ValueError(f'no case named {", ".join(unknown)}')
    return [c for c in cases if c['name'] in names]


def elbow_bounds(elbow_max_rad):
    """(position, tolerance) of the joint3 constraint: [-pi, elbow_max_rad], as /move_to_pose."""
    half = (elbow_max_rad + math.pi) / 2.0
    return elbow_max_rad - half, half


def schedule(cases, repeat):
    """(round, case) in the order they are sent: every case once per round."""
    return [(r, c) for r in range(1, repeat + 1) for c in cases]


def summarize(attempts, cases):
    """One row per case, in case order, from attempts {'case', 'ok', 'planning_time_s',
    'round_trip_s'}. Times of failed plans are left out (they say how long the planner gave up
    after, not how long it takes to plan); their count is in plans - ok.
    """
    rows = []
    for case in cases:
        mine = [a for a in attempts if a['case'] == case['name']]
        ok = [a for a in mine if a['ok']]
        plan_ms = sorted(1000.0 * a['planning_time_s'] for a in ok)
        trip_ms = sorted(1000.0 * a['round_trip_s'] for a in ok)
        rows.append(
            {
                'case': case['name'],
                'plans': len(mine),
                'ok': len(ok),
                'plan_p50_ms': percentile(plan_ms, 0.50) if ok else None,
                'plan_p99_ms': percentile(plan_ms, 0.99) if ok else None,
                'plan_max_ms': plan_ms[-1] if ok else None,
                'trip_p50_ms': percentile(trip_ms, 0.50) if ok else None,
                'trip_max_ms': trip_ms[-1] if ok else None,
            }
        )
    return rows


def table_rows(label, rows):
    """The Markdown rows of `summarize` for machine `label` (no header)."""

    def ms(v):
        return '–' if v is None else f'{v:.0f}'

    return ''.join(
        f'| {label} | {r["case"]} | {r["plans"]} | {r["ok"]} | {ms(r["plan_p50_ms"])} '
        f'| {ms(r["plan_p99_ms"])} | {ms(r["plan_max_ms"])} | {ms(r["trip_p50_ms"])} '
        f'| {ms(r["trip_max_ms"])} |\n'
        for r in rows
    )


def raw_line(label, rnd, attempt):
    return (
        f'{label},{attempt["case"]},{rnd},{int(attempt["ok"])},{attempt["error_code"]},'
        f'{attempt["planning_time_s"]:.6f},{attempt["round_trip_s"]:.6f}\n'
    )


# ---- move_group (ROS) -----------------------------------------------------------------------


def build_goal(case, frame, args):
    """The MoveGroup goal of a case: plan only, fixed start, pose goal, elbow constraint."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import (
        BoundingVolume,
        Constraints,
        JointConstraint,
        OrientationConstraint,
        PositionConstraint,
    )
    from shape_msgs.msg import SolidPrimitive

    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = GROUP
    req.num_planning_attempts = 1
    req.allowed_planning_time = args.planning_time
    req.max_velocity_scaling_factor = args.velocity_scaling
    req.max_acceleration_scaling_factor = args.velocity_scaling
    req.workspace_parameters.header.frame_id = frame
    req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -1.0
    req.workspace_parameters.min_corner.z = -1.0
    req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 1.0
    req.workspace_parameters.max_corner.z = 1.0

    # is_diff: only the arm joints are set; the rest (the gripper) stays as move_group has it
    req.start_state.is_diff = True
    req.start_state.joint_state.name = list(JOINTS)
    req.start_state.joint_state.position = list(case['start'])

    target = Pose()
    target.position.x, target.position.y, target.position.z = case['position']
    (target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w) = (
        case['orientation']
    )

    position = PositionConstraint()
    position.header.frame_id = frame
    position.link_name = TIP_LINK
    sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[GOAL_POSITION_TOLERANCE_M])
    position.constraint_region = BoundingVolume(primitives=[sphere], primitive_poses=[target])
    position.weight = 1.0

    orientation = OrientationConstraint()
    orientation.header.frame_id = frame
    orientation.link_name = TIP_LINK
    orientation.orientation = target.orientation
    orientation.absolute_x_axis_tolerance = GOAL_ORIENTATION_TOLERANCE_RAD
    orientation.absolute_y_axis_tolerance = GOAL_ORIENTATION_TOLERANCE_RAD
    orientation.absolute_z_axis_tolerance = GOAL_ORIENTATION_TOLERANCE_RAD
    orientation.weight = 1.0

    req.goal_constraints = [
        Constraints(position_constraints=[position], orientation_constraints=[orientation])
    ]

    center, tolerance = elbow_bounds(math.radians(args.elbow_max_deg))
    elbow = JointConstraint(
        joint_name=ELBOW_JOINT,
        position=center,
        tolerance_above=tolerance,
        tolerance_below=tolerance,
        weight=1.0,
    )
    req.path_constraints = Constraints(name='elbow', joint_constraints=[elbow])

    goal.planning_options.plan_only = True  # never execute
    goal.planning_options.look_around = False
    goal.planning_options.replan = False
    return goal


def plan_once(node, client, goal, timeout_s):
    """Send one goal and wait for its result: an attempt without the case name."""
    import rclpy

    t0 = time.monotonic()
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=timeout_s)
    handle = send.result()
    if handle is None or not handle.accepted:
        return {
            'ok': False,
            'error_code': 'rejected',
            'planning_time_s': 0.0,
            'round_trip_s': time.monotonic() - t0,
        }
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=timeout_s)
    trip = time.monotonic() - t0
    if result.result() is None:
        return {'ok': False, 'error_code': 'timeout', 'planning_time_s': 0.0, 'round_trip_s': trip}
    r = result.result().result
    return {
        'ok': r.error_code.val == SUCCESS,
        'error_code': r.error_code.val,
        'planning_time_s': r.planning_time,
        'round_trip_s': trip,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--label', required=True, help='the machine, e.g. raspberry-pi, pc')
    ap.add_argument('--repeat', type=int, default=20, help='plans per case (default 20)')
    ap.add_argument('--cases', default=DEFAULT_CASES)
    ap.add_argument('--goal-set', default=DEFAULT_GOAL_SET)
    ap.add_argument('--only', default='', help='comma-separated case names')
    ap.add_argument('--planning-time', type=float, default=5.0, help='s, as planning_time_s')
    ap.add_argument('--elbow-max-deg', type=float, default=20.0, help='as elbow_max_deg')
    ap.add_argument('--velocity-scaling', type=float, default=0.1, help='as velocity_scaling')
    ap.add_argument('--action', default='move_action')
    ap.add_argument('--out', default='plan.md')
    ap.add_argument('--raw', help='CSV with one line per plan')
    args = ap.parse_args()
    if args.repeat < 1:
        ap.error('--repeat must be at least 1')

    import yaml

    with open(args.goal_set) as f:
        goal_set = yaml.safe_load(f)
    with open(args.cases) as f:
        cases = select(parse_cases(yaml.safe_load(f), goal_set), args.only)
    frame = goal_set.get('frame', 'world')

    import rclpy
    from moveit_msgs.action import MoveGroup
    from rclpy.action import ActionClient
    from rclpy.node import Node

    rclpy.init()
    node = Node('plan_time')
    client = ActionClient(node, MoveGroup, args.action)
    attempts = []
    raw = open(args.raw, 'w') if args.raw else None  # written line by line, as it goes
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print(f'/{args.action} not available: is move_group running?')
            return
        if raw:
            raw.write(RAW_FIELDS)
        timeout_s = args.planning_time + 10.0
        for rnd, case in schedule(cases, args.repeat):
            attempt = plan_once(node, client, build_goal(case, frame, args), timeout_s)
            attempt['case'] = case['name']
            attempts.append(attempt)
            print(
                f'{rnd:3d} {case["name"]:<16} {"ok  " if attempt["ok"] else "FAIL"} '
                f'plan {1000 * attempt["planning_time_s"]:7.1f} ms  '
                f'round trip {1000 * attempt["round_trip_s"]:7.1f} ms'
                + ('' if attempt['ok'] else f'  ({attempt["error_code"]})')
            )
            if raw:
                raw.write(raw_line(args.label, rnd, attempt))
    finally:
        if raw:
            raw.close()
        node.destroy_node()
        rclpy.shutdown()

    rows = table_rows(args.label, summarize(attempts, cases))
    new = not os.path.exists(args.out)
    with open(args.out, 'a') as f:
        f.write(HEADER if new else '')
        f.write(rows)
    print(HEADER + rows, end='')


if __name__ == '__main__':
    main()
