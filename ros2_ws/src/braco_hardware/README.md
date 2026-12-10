# braco_hardware

## What it is

A plugin that lets ros2_control see the real arm.

ros2_control runs `arm_controller`, the controller MoveIt uses. The controller does not talk to the arm itself:
a hardware plugin does. Each setup has its own plugin:

| Setup | Hardware plugin |
|---|---|
| Simulation | `gz_ros2_control/GazeboSimSystem` |
| Real arm | `braco_hardware/BracoSystem` (this package) |

## Where it was decided

[ADR-0004](../../../docs/decisions/ADR-0004-trajectories-through-arm-driver.md): the plugin never talks to the arm
directly. It goes through `arm_driver`, over topics.

| Why | Because |
|---|---|
| One serial port owner | Only `arm_driver` opens it |
| Safety in one place | STOP, rest mode, who controls the arm, the watchdog and park on overheat stay in `arm_driver` |
| One `/joint_states` publisher | `arm_driver` keeps publishing it; the plugin only listens |

## The flow

```
Reading:  arm_driver ──/joint_states──► BracoSystem ──read()──►  arm_controller
Sending:  arm_driver ◄──/arm/command─── BracoSystem ◄──write()── arm_controller
```

## What it reads and gives

| | Name | Why |
|---|---|---|
| Listens to | `/joint_states` | where the arm is, for `read()` |
| Listens to | `/arm/control_owner` | who controls the arm: `write()` sends only when it is `mission` |
| Listens to | `/arm/stopped` | the STOP latch ([ADR-0005](../../../docs/decisions/ADR-0005-stop-latch.md)): a STOP aborts the goal |
| Publishes | `/arm/command` | where the arm must go (`ALL_ANGLES`, `source: mission`) |
| Parameters | `min_speed` | optional, in the URDF: minimum servo speed 5 |

For each joint, `joint1` to `joint6`:

| Interface | Kind | Value |
|---|---|---|
| `position` | state | the joint angle from `/joint_states`, in radians |
| `velocity` | state | from `/joint_states`, or 0 when missing. `arm_driver` sends none, so it is always 0 |
| `position` | command | where `arm_controller` wants the joint; `write()` sends it to `arm_driver` in degrees |
| `velocity` | command | the planned velocity, rad/s; `write()` turns it into the servo speed, see [Servo speed](#servo-speed) |

`arm_controller` claims the velocity command only on the real arm: `braco_description/config/controllers_real.yaml`,
loaded after `controllers.yaml`. The MoveIt mock and Gazebo accept one command interface per joint.

## Servo speed

Why this rule: [ADR-0006](../../../docs/decisions/ADR-0006-servo-speed-from-planned-velocity.md).

`ALL_ANGLES` has one speed (1..100) for the six joints. Speed 100 is each joint's max velocity, the URDF's
`<limit velocity>` (measured at speed 100). For each command:

1. Each joint: `|velocity| / max velocity × 100`.
2. Keep the largest: the fastest joint sets the speed, so no joint falls behind.
3. × 1.5, rounded up: the arm starts ~200 ms after a command
   ([timing budget](../../../docs/architecture/timing-budget.md#3-command--motion-latency)) and must catch up with the
   trajectory.
4. Never below `min_speed` (5), never above 100. A velocity not written yet (NaN) gives `min_speed`.

Example: joint2 at 0.5 rad/s of its 2.44: 20.5, × 1.5 = 30.7, speed **31**.

Why `min_speed`: a trajectory starts and ends at velocity 0. Without it the last degrees, which the late arm still
has to cover, would go at speed 1.

The speed is a limit, not a motion: the target angles decide whether the arm moves. A fixed speed above the
trajectory's made the servo reach each target early and wait for the next one, so the arm moved in jerks.

## When it sends

1. The plugin sends only while `mission` controls the arm and `arm_controller` is on. Otherwise it sends nothing.
2. While the target moves, the plugin sends it on every controller cycle (100 times per second); `arm_driver` keeps only the latest.
3. When the target stops, it sends the same target for 2 more seconds, so the arm gets there.
4. Then it stops sending. 300 ms later `arm_driver` stops the arm (its watchdog): the arm is already there.
5. If `mission` forgot to give the control back, `arm_driver` takes it back after 5 s.

If someone presses STOP, or another client takes the control from `mission`, the plugin stops `arm_controller`
and the goal is aborted (`arm_driver` has already stopped the arm). A STOP latches (ADR-0005): `make resume`
releases it first, or the next `take_control` is refused. `braco_mission` turns both back on at the
start of its next goal, right after taking the control. Without `braco_mission` (a goal sent by hand):

```bash
ros2 control set_hardware_component_state BracoSystem active
ros2 control switch_controllers --activate arm_controller
```

The plugin does not check the joint limits: `arm_driver` does. ros2_control's command limiter is off on the real arm
(`controllers_real.yaml`): it walked each command from the previous one, so a goal sent after another client moved
the arm started from the last goal's pose and aborted.

## How it works

Nobody runs the plugin by hand. On the real arm, `make up` runs `braco.launch.py sim:=false`, which starts
`ros2_control_node` (the program that runs ros2_control), and that loads the plugin:

| # | What happens | Where |
|---|---|---|
| 1 | The robot model (URDF) is built with the real-arm option on: the arm on the lab bench, `braco_description`'s model inside | `braco_workcell/urdf/workcell.urdf.xacro real_arm:=true` |
| 2 | The model names the plugin to use: `braco_hardware/BracoSystem` | `braco_description/urdf/braco.real.xacro` |
| 3 | `ros2_control_node` reads the model and finds that name | |
| 4 | It looks the name up and loads the plugin's library | `braco_hardware.xml` → `libbraco_hardware.so` |
| 5 | It calls the plugin's steps, in the order below | `src/braco_system.cpp` |

The plugin's steps:

| Step | When | What it does | Fails if |
|---|---|---|---|
| `on_init` | once | checks the URDF joints, keeps their max velocities | a joint has no `position` or `velocity` state or command, or no velocity limit |
| `on_configure` | once | starts listening to the three topics, keeps the latest `/joint_states` | |
| `on_activate` | each time it is turned on | forgets a past STOP, waits up to 2 s for the first message | none arrives: `is arm_driver running?` |
| `read()` | 100 per second | copies the latest message into the joint states | there is no message yet |
| `write()` | 100 per second | sends the target to `arm_driver`, see [When it sends](#when-it-sends) | |

Why `on_activate` waits: `read()` starts less than a millisecond after `on_configure`, before any message can arrive.
A failing `read()` switches the plugin off, so without the wait it would switch off at every start.

## Try it on the PC, without the arm

Open four terminals with `make shell` and run one block in each:

| Terminal | Plays the part of |
|---|---|
| 1 | `arm_driver` (a fake `/joint_states`) |
| 2 | the URDF, given to ros2_control |
| 3 | `ros2_control_node`, which loads the plugin |
| 4 | you, checking the plugin |

```bash
# 1
ros2 topic pub -r 20 /joint_states sensor_msgs/msg/JointState \
  "{name: [joint1, joint2, joint3, joint4, joint5, joint6], position: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]}"
```

```bash
# 2 (through a file: the URDF is too long for -p)
xacro src/braco_description/urdf/braco.urdf.xacro real_arm:=true > /tmp/braco_real.urdf
python3 -c "import yaml; print(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': \
  {'robot_description': open('/tmp/braco_real.urdf').read()}}}))" > /tmp/rsp.yaml
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file /tmp/rsp.yaml
```

```bash
# 3
ros2 run controller_manager ros2_control_node
```

```bash
# 4
ros2 control list_hardware_components -v
```

| Terminal 1 | Expected in terminal 4 |
|---|---|
| running | `BracoSystem` is `active` |
| stopped | after 2 s, `BracoSystem` is `unconfigured`, and terminal 3 shows `is arm_driver running?` |

## Files

| File | What it is |
|---|---|
| `include/braco_hardware/braco_system.hpp`, `src/braco_system.cpp` | `BracoSystem`, the plugin, and the [Servo speed](#servo-speed) rule |
| `braco_hardware.xml` | Registers `braco_hardware/BracoSystem` with pluginlib |
| `test/test_braco_system.cpp`, `test/test_speed_for_velocity.cpp` | The tests, [below](#tests) |

## Tests

`test/test_braco_system.cpp`, run alone with `colcon test --packages-select braco_hardware`. It loads `BracoSystem`
through pluginlib from the real-arm URDF (`real_arm:=true`), as `ros2_control_node` does. It never opens a real serial
port: the `arm_driver` it starts talks to `PtyArm`, a fake arm on a pseudo-terminal.

| Test | Checks |
|---|---|
| `ReadGivesArmDriverAnglesInRadians` | `read()` gives `arm_driver`'s angles in radians, each to its own joint |
| `ReadFailsBeforeFirstJointStates` | `read()` fails before any `/joint_states` arrives |
| `ActivateFailsWithoutJointStates` | `on_activate` fails after 2 s without a message |
| `InitFailsWithoutVelocityState` | `on_init` refuses a joint with no `velocity` state |
| `ReadFailsWhenJointMissing` | `read()` fails when `/joint_states` lacks a URDF joint |
| `ReconfigureDropsStaleJointStates` | `on_configure` drops the message kept before it |
| `ConfigureFailsWithoutNode` | `on_configure` fails without a node from the controller manager |
| `InitFailsWithoutSixJoints` | `on_init` refuses a URDF without six joints |
| `InitFailsWithoutVelocityCommand` | `on_init` refuses a joint with no `velocity` command |
| `InitFailsWithoutVelocityLimit` | `on_init` refuses a joint with no velocity limit, or a limit of 0 |
| `InitChecksTheParameters` | `on_init` refuses `min_speed` outside 1..100 or not a number |
| `WriteSendsTheTargetsAsMissionInDegrees` | `write()` sends `ALL_ANGLES`, `source: mission`, in degrees; no velocity yet: speed 5 |
| `WriteSendsTheSpeedOfTheFastestJoint` | the velocity commands set the speed: joint2 at 0.5 rad/s gives 31 |
| `WriteSendsOnEveryCycle` | `write()` publishes a new target on every cycle, even 10 ms apart: no rate limit |
| `WriteSendsNothingWhileAnotherClientOwnsTheArm` | another owner: nothing sent, `OK` |
| `WriteSendsNothingWithoutAController` | no controller, or after it released the commands: nothing sent |
| `WriteHoldsAStillTargetForTwoSeconds` | a still target is resent for 2 s, then not; a new one is sent |
| `WriteAbortsTheGoalOnTheStopLatch` | `/arm/stopped` true: `DEACTIVATE` |
| `WriteAbortsOnTheStopLatchEvenWhenTheOwnerIsFreedFirst` | the STOP frees the owner first: still `DEACTIVATE` (ADR-0005) |
| `WriteAbortsTheGoalWhenTheControlIsTaken` | the owner changes from `mission` to another client: `DEACTIVATE` |
| `WriteStopsSendingWhenMissionReleasesTheControl` | owner free without a STOP: nothing sent, `OK` |
| `WriteSendsAgainAtTheNextGoalAfterAStop` | after a STOP and its release, the next claim sends again |

The `write()` tests fake `arm_driver`'s topics (`/arm/control_owner`, `/arm/stopped`, `/arm/command`) and drive
the manager's clock themselves, so the 2 s hold takes no real time.

`test/test_speed_for_velocity.cpp`: the [Servo speed](#servo-speed) rule alone, no ROS.

| Test | Checks |
|---|---|
| `StoppedGivesMinSpeed` | velocity 0: `min_speed` |
| `NanGivesMinSpeed` | a velocity not written yet: `min_speed` |
| `FastestJointWinsRoundedUp` | the fastest joint, relative to its own max, sets the speed, rounded up |
| `NegativeVelocityCountsItsSize` | moving backwards counts the same |
| `CappedAt100` | never above 100 |
| `SlowGivesAtLeastMinSpeed` | never below `min_speed` |

The domain, the timeout and a stuck `arm_driver`: see
[braco_hardware test](../../../docs/guides/ci.md#braco_hardware-test).
