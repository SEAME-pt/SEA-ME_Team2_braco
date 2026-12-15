# braco_moveit_config

MoveIt 2 configuration of the braco arm: MoveIt loads the model of `braco_workcell` (the arm of `braco_description` on
the lab bench), plans for the group `arm`
(joint1..joint6, for the tool tip `tcp`) within the same joint limits as the rest of the stack, and sends the plans
to `arm_controller`.

On the real arm `move_group` runs only on the Raspberry Pi (the `mission` container) and reaches the arm on the
Jetson over the cable: the Jetson builds only what the real arm needs, without MoveIt 2
([architecture.md](../../../docs/architecture/architecture.md#6-packages)). Its memory and CPU:
[resources.md](../../../docs/architecture/resources.md#per-process).

## Contents

| File | What it holds |
|---|---|
| `config/braco.srdf` | Planning group `arm` (chain `base_link` -> `tcp`), group `gripper` and its end effector, named states `home` and `park`, disabled collision pairs |
| `config/kinematics.yaml` | IK of `arm`: KDL, timeout and resolution |
| `config/joint_limits.yaml` | Position limits = `JOINT_LIMITS` of `mycobot.hpp`; velocity measured on the real arm (from the URDF); acceleration UNMEASURED (5 rad/s²); default scaling 0.1 (ADR-0004: the real arm) |
| `config/moveit_controllers.yaml` | `arm_controller`, `FollowJointTrajectory` on `/arm_controller/follow_joint_trajectory` |
| `config/braco.urdf.xacro` | The demo's model: `braco_workcell`'s `workcell.urdf.xacro` + a `mock_components/GenericSystem` `<ros2_control>` |
| `config/moveit.rviz` | RViz with the MotionPlanning panel on `arm` |
| `launch/demo.launch.py` | ros2_control with the mock hardware, then `move_group` and RViz once `arm_controller` is active |
| `launch/sim.launch.py` | Gazebo (`braco_simulation`'s `gazebo.launch.py`), then the domain check (`--target sim`), then `move_group` and RViz once `arm_controller` is active |
| `launch/real.launch.py` | The real arm, on the Pi: the domain check (`--target real`), then `move_group` (`braco_mission`'s `mission.launch.py` includes it without RViz); its exit ends the launch |
| `launch/rviz.launch.py` | RViz only, on a `move_group` already running (`make rviz-gui`) |
| `.setup_assistant` | Lets MoveItConfigsBuilder and the Setup Assistant find the model and the SRDF |

The ros2_control controllers are not copied here: the demo starts those of `braco_description/config/controllers.yaml`,
the one set used in Gazebo and on the real arm.

Named states (radians in the SRDF) are the fixed poses of `mycobot_cpp/includes/mycobot.hpp`:
`home` = `ZERO_ANGLES` (all 0, the arm upright) and `park` = `PARK_ANGLES` {0, 131, -148, 146, 4.5, 0} deg.
Change them there first; `test/test_moveit_config.py` fails if they disagree.

## Run the demo

In the dev container (pc image), after `colcon build`:

```bash
ros2 launch braco_moveit_config demo.launch.py              # RViz window
ros2 launch braco_moveit_config demo.launch.py rviz:=false  # move_group only (headless)
```

In RViz, panel **MotionPlanning** > tab **Planning**: *Goal State* `home` or `park`, then **Plan & Execute**. Or
drag the marker at the tool tip and plan to a Cartesian pose (KDL solves the IK). The mock hardware reports back the
position it is commanded, so `/joint_states` follows the plan.

Ctrl+C on the launch can end with `move_group ... exit code -11`: a crash of `move_group` while it shuts down,
after everything ran; it does not affect planning.

## Run on the Gazebo arm

The `sim` container runs `move_group` by default (`SIM_MOVEIT=true` in `docker/.env`), through
`braco.launch.py sim:=true moveit:=true`. From the host:

```bash
make up SIM=1     # the simulation and move_group (make restart SIM=1 after changing docker/.env)
make sim-gui      # Gazebo and RViz, in the background (only one: make gaze-gui, make rviz-gui)
```

In RViz, panel **MotionPlanning** > tab **Planning**: *Goal State* `home` or `park`, then **Plan & Execute**. The plan
goes to `/arm_controller/follow_joint_trajectory` and the arm moves in Gazebo; `/joint_states` follows it. Everything
runs on simulated time (`use_sim_time`). Closing a window leaves the simulation running.

The two tables of the lab bench are links of the model (`lab_table_left`, `lab_table_right`, from `braco_workcell`), so
RViz shows them with the arm and MoveIt refuses a goal in the table (`GOAL_STATE_INVALID`) or plans around it. They are
there from the start, also after a restart of `move_group`.

Without the `sim` container, `sim.launch.py` runs the whole thing in one launch, in a dev shell:

```bash
ros2 launch braco_moveit_config sim.launch.py                         # Gazebo and RViz windows
ros2 launch braco_moveit_config sim.launch.py gui:=false rviz:=false  # headless
```

Run it with `sim` stopped (`make down`, then `make up`) or on another domain (`export ROS_DOMAIN_ID=78`). On one domain,
`gazebo.launch.py` sees the running `/controller_manager` and stops before starting Gazebo.

`move_group` and RViz start only once the `arm_controller` spawner has succeeded, because nothing can execute without
the controller. If it fails, the launch shuts down, so RViz never opens: look for that spawner's error in the log.
Then `docker/tests/domain-check.sh --target sim` runs: not the real arm's domain, one simulation on it. On
FAIL the launch shuts down before `move_group` starts.

## Run on the real arm

Read [safety.md §9](../../../docs/guides/safety.md#9-first-moveit-2-motion-on-the-real-arm) first. The Jetson runs the
arm (`make up`: `arm_driver`, `braco_hardware`, `arm_controller`). Its image has no MoveIt, so `move_group` runs on the
Raspberry Pi, on the arm's domain (22): there `make up` starts it, without RViz, together with `move_to_pose`
(`braco_mission`'s `mission.launch.py`, in the `mission` container).

Never from a PC: a second `move_group` on domain 22 would send goals to the same `arm_controller`, and a PC cannot
see the Pi's nodes to check for one. `make moveit` refuses on every machine. By hand, on the Pi with `mission` stopped
(`make down`):

```bash
make run CMD='ros2 launch braco_moveit_config real.launch.py rviz:=false'
```

`real.launch.py` first runs `docker/tests/domain-check.sh --target real`: domain 22, one `/joint_states` publisher
(`arm_driver`), no `/clock`. On FAIL it shuts down and `move_group` never starts, so MoveIt cannot take a simulation
for the real arm. A goal moves the arm only while `mission` holds the control (ADR-0004): use `move_to_pose`, not RViz
alone.

The model is `braco_workcell`'s, the one the Jetson publishes: the two tables of the lab bench are in it, so MoveIt sees a pose in the table as a collision and plans over it. The arm's place on the bench is measured ([braco_mission](../braco_mission/README.md#the-bench-and-the-spots)) and written once, in `workcell.urdf.xacro`. If the arm is moved on the bench, measure it again and change it there: the simulation and the real arm follow.

## Rules of the config

- **Joint limits** must never be wider than `JOINT_LIMITS` of `mycobot.hpp`: MoveIt would plan moves the driver
  then clamps. Change `mycobot.hpp` first, then the URDF and `config/joint_limits.yaml`; `test/test_joint_limits.py`
  fails if they disagree.
- **Speed**: the default scaling (0.1 of the measured speed, ADR-0004) is applied by the clients (RViz, `MoveGroupInterface`),
  which read it from `robot_description_planning`. A raw `/move_action` request with scaling 0 runs at full speed.
- **Collisions**: the disabled pairs come from `collisions_updater` (below) plus three set by hand, each explained
  in the SRDF. Pairs in contact in the zero pose are never disabled automatically: a collision there is a model bug
  (the millimetre meshes once collided 1000x too big, see `braco_description`'s "Mesh units").

Regenerate the disabled pairs after a change of the meshes or of the joint origins (the hand-set pairs stay):

```bash
cd /ws/src/braco_moveit_config
xacro config/braco.urdf.xacro > /tmp/braco_moveit.urdf
ros2 run moveit_setup_assistant collisions_updater --urdf /tmp/braco_moveit.urdf \
  --srdf config/braco.srdf --output config/braco.srdf --always --keep --trials 100000
```

`collisions_updater` rewrites the file without its comments: restore them from git after it runs. The model has the
bench's tables: keep only the hand-set pairs of the mount (`g_base`, `base_link`) against them. A pair of a moving link
and a table that the updater marks `Never` turns off the check that keeps plans above the bench, and
`test_moveit_config.py` fails on it.

## Tests

`test/test_moveit_config.py` (`colcon test --packages-select braco_moveit_config`): the SRDF names exist in the
model, `arm` is joint1..joint6, `home`/`park` match `mycobot.hpp` and lie inside `joint_limits.yaml`, the MoveIt
controller matches `braco_description/config/controllers.yaml`, the mock `<ros2_control>` matches the Gazebo one, and
the SRDF turns off only the mount's checks against the bench's tables (every link that moves is still checked).

`test/test_plan_execute.launch.py` runs `demo.launch.py` headless, plans and executes to `park`, and checks the result
and the final `/joint_states` (120 s timeout). It fails on a config MoveIt cannot plan or execute with, which the
static test misses (e.g. a joint with `max_velocity: 0`, or the SRDF's disabled collision pairs removed).
`test/test_joint_limits.py`: the positions of `joint_limits.yaml` equal `JOINT_LIMITS` and the URDF `<limit>`, and its
velocities are not above the measured URDF ones.
`test/test_launch.py` builds the launch files without starting them and checks the order: `arm_controller` spawner,
domain check, then `move_group` and RViz; a failure at either step shuts the launch down.
