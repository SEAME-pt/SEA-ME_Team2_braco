# braco_driver

The nodes that sit next to the hardware of the real arm. Built on `mycobot_cpp` (`../mycobot_cpp`).

Both nodes are classes in `include/braco_driver/` (`arm_driver.hpp`, `temperature_monitor.hpp`), built into the static
library `braco_driver_nodes`, so the tests can run them in-process; `src/arm_driver.cpp` and
`src/temperature_monitor.cpp` only hold `main()`.

## arm_driver

The **only** process that opens the myCobot 280 serial port (`/dev/ttyTHS1`, 1 Mbaud). Every other node, the
web page and the zero/park scripts reach the arm through its topics and services, so they can start, stop and
crash independently while the port keeps a single owner. It never powers the arm on or moves it by itself.

| | Name | Type |
|---|---|---|
| pub | `/joint_states` | `sensor_msgs/JointState` (radians, `joint1..joint6`): at `state_rate_hz` while idle, right after every motion command under commands, [timing](../../../docs/architecture/timing-budget.md)) |
| pub | `/arm/servo_temperatures` | `braco_interfaces/ServoTemperatures` (every 2 s, also in rest mode) |
| pub | `/arm/servo_voltages` | `braco_interfaces/ServoVoltages` (every 2 s, also in rest mode) |
| pub | `/arm/read_only` | `std_msgs/Bool`, latched: rest mode on/off |
| pub | `/arm/control_owner` | `std_msgs/String`, latched: who may move the arm (`""` = free) |
| pub | `/arm/stopped` | `std_msgs/Bool`, latched: STOP latch on/off |
| pub | `/arm/released_joints` | `braco_interfaces/ReleasedJoints`, latched: the joints that move by hand |
| sub | `/arm/command` | `braco_interfaces/ArmCommand` |
| sub | `/arm/led` | `std_msgs/ColorRGBA` |
| sub | `/arm/heartbeat` | `std_msgs/Empty`: the Pi's sign of life ([link_heartbeat](../braco_mission/README.md#link_heartbeat)) |
| srv | `/arm/take_control` | `braco_interfaces/TakeControl` |
| srv | `/arm/power_on`, `/arm/release_servos`, `/arm/release_stop` | `std_srvs/Trigger` |
| srv | `/arm/release_joint` | `braco_interfaces/ReleaseJoint`: free one joint, or lock it again |
| srv | `/arm/set_gripper`, `/arm/set_read_only` | `std_srvs/SetBool` |
| srv | `/arm/get_gripper` | `braco_interfaces/GetGripper`: how open the gripper is |

**Control owner** ([ADR-0002](../../../docs/decisions/ADR-0002-unique-control.md)): one client moves the arm at a time.
`/arm/take_control` gives the control to a `source` (`web`, `joystick`, `script`, `mission`) when it is free,
already that source's, or with `force` (which drops the previous owner's pending motion and stops the arm).
Motion (`JOINTS`, `ALL_ANGLES`) is obeyed only from the owner; **STOP and HALT always**, from anyone. The owner loses
the control with `release`, when another client forces it, after `control_idle_s` (5 s) without motion, or on a STOP.

**STOP latch** (ADR-0005): `STOP` is the emergency stop. It stops the arm, drops pending motion, frees the control
and latches: motion, `take_control` (even `force`), `power_on`, `set_gripper`, `release_servos` and
`set_read_only false` are refused until `/arm/release_stop` (`make resume`), which is refused for `stop_hold_s` (3 s)
after the last STOP. The release moves nothing. Routine stops (stick released, a move that timed out) send `HALT`:
the arm stops, nothing latches, the owner keeps the control.
**Serial link lost:** no valid angles for
`feedback_timeout_s` (1 s; 0 turns it off) latches a STOP from `feedback`. `/arm/release_stop` is refused until the
angles come back; when they do, the stop is sent again and the latch holds until a person releases it. It is seen
about 1.3 s after the loss (2.5 s at most): while the arm does not answer, temperatures and voltages are published
invalid without waiting on the port.
**Pi link lost:** `web` and `mission` run on the Raspberry Pi, and during a MoveIt goal the motion commands come from
`ros2_control_node` on the Jetson, so the watchdog cannot see the cable to the Pi. While the arm moves for `web` or
`mission`, no `/arm/heartbeat` for `heartbeat_timeout_ms` (150 ms; 0 turns it off) latches a STOP from
`heartbeat`. For the same silence `/arm/take_control` refuses `web` and `mission`, even with `force` ("no heartbeat
from the Pi"): a client the Jetson does not hear could not stop the arm, so it never starts a move. Idle, or for
`joystick` or `script`, nothing happens: those work without the Pi. Only the arrival time counts, on this machine's
clock. The latch frees the control, so it fires once; when the cable is back the heartbeats update the time by
themselves, and a person releases the latch as after any STOP. Tested by the `Heartbeat*` and `NoHeartbeat*` cases of
`test/test_arm_driver.cpp`.
`power_on`, `set_gripper`, `release_servos` and `release_joint` carry no source: clients call them only while they
own the control. The rule is `ControlLease` (`include/braco_driver/control.hpp`), tested by `test/test_control.cpp`.

```bash
ros2 topic echo /arm/control_owner
ros2 service call /arm/take_control braco_interfaces/srv/TakeControl "{source: script, force: true}"
ros2 service call /arm/take_control braco_interfaces/srv/TakeControl "{source: script, release: true}"
```

**Released joints:** `/arm/release_servos` frees every joint and `/arm/release_joint` one, while the others hold. Hold
the arm first: a free joint drops under gravity. How to do it safely:
[safety.md §6.4](../../../docs/guides/safety.md#64-moving-the-arm-by-hand).

| | Rule |
|---|---|
| Release refused | STOP latched, node inactive, the arm moving (until the watchdog's stop, ~300 ms after the last command), or `mission` in control |
| While any joint is free | Motion is ignored, and `take_control` is refused for `joystick` and `mission`, even with `force`. `web` and `script` can take it, to power the arm on |
| Locked again by | `/arm/power_on` (every joint), `/arm/release_joint` with `release: false` (one; refused in rest mode, like power on), or any stop sent to the arm |

A motion command or a stop locks a free joint by itself, in the hand of whoever holds it
([measured](../../../docs/hardware/protocol_commands.md#releasing-one-servo)): that is why motion is refused. The next
motion starts from the measured pose: the joints lock where they are, and nothing refused is kept.
`/arm/released_joints` is what the driver was asked, not a reading: it starts all `false`, also if the arm was left free.

```bash
make release J=4   # on the Jetson: one joint; without J, all six. Asks first, and fails if the driver refuses
make lock          # lock every joint where it is
ros2 service call /arm/release_joint braco_interfaces/srv/ReleaseJoint "{joint: 4, release: false}"   # lock it again
ros2 topic echo --once /arm/released_joints
```

**Gripper:** `/arm/set_gripper` answers once the command is sent, with the gripper still moving (about 1.2 s).
`/arm/get_gripper` reads once how open it is, 0 (closed) to 100 (open): wait for the motion to end, then a value in
between means something is between the fingers
([measured values](../../../docs/hardware/protocol_commands.md#gripper-value)). `success: false` means no valid reply
within 30 ms, and `value` then means nothing. It is read only on request and is not in `/joint_states`. Reading moves
nothing, so it needs no control and also works in rest mode, with a STOP latched and while the node is inactive.

```bash
ros2 service call /arm/get_gripper braco_interfaces/srv/GetGripper
```

**Serial loop:** one thread does the periodic work on the port; the services use it in between. Each motion, stop,
LED and gripper command is followed by a `command_gap_ms` (25 ms) pause. Under commands the angles are read right
after each one (send → 25 ms → read); while idle at `state_rate_hz` (20 Hz). An angle read with no reply within 30 ms
is skipped and the loop goes on.

Safety: angles are clamped to `JOINT_LIMITS` of `mycobot.hpp` and poses that put the wrist or tool below the table margin are refused; a **watchdog** stops the arm when motion commands
stop for `command_timeout_ms` (300 ms); in **rest mode** motion, gripper and power on are refused while angles and
temperatures keep being published. Not respawned on purpose: a driver fault must be seen (the launch shuts
down when it exits, and the container stops).

## temperature_monitor

Reads `/arm/servo_temperatures` (never the port), shows them on the LCD1602 (`/dev/i2c-0`) and publishes
`/diagnostics` per joint: normal, warm from 55 °C, hot from 65 °C. Shows "no feedback" when nothing arrives for
`stale_timeout_s`.

**Hot is confirmed per joint:** two readings in a row at 65 °C or above on the same joint (about 2 s). A single hot
reading is shown with its real value at the warm level and, if the next reading does not confirm it, logged as a
discarded spike. An invalid reading (`valid: false`) starts the count again. `arm_driver` publishes a reading as
invalid, with a WARN holding its raw bytes in hex, when any joint is outside 1–99 °C (the reply has no checksum);
that does not count as a lost link.

**Rest on overheat** ([ADR-0003](../../../docs/decisions/ADR-0003-rest-per-temp.md)): the first confirmed hot
joint runs `park` (fold, release the joints so the servos cool, rest mode on; parameter
`park_on_hot`, default `true`), once per episode (the episode ends when every joint is
below 60 °C, so a reading that jitters around 65 °C does not park it again), logs it (if `park` cannot run or fails, it calls `/arm/set_read_only true` instead) and shows `REST: SERVO HOT` / `J4 66 C cooling` on the LCD. It never leaves rest mode:
`make resume` does. Parameter `auto_rest_on_hot` (default `true`); the decision is `AutoRest`
(`include/braco_driver/auto_rest.hpp`), tested by `test/test_control.cpp`.

## Run

Both start with the whole system: `make up` on the Jetson (`braco_bringup/launch/braco.launch.py`).
Parameters are in `braco_bringup/config/braco.yaml`. By hand, in the dev container:

```bash
ros2 run braco_driver arm_driver --ros-args -p port:=/dev/ttyTHS1
ros2 lifecycle set /arm_driver configure && ros2 lifecycle set /arm_driver activate
ros2 run braco_driver temperature_monitor
```

`arm_driver` is a lifecycle node: configure opens the port and starts monitoring, activate allows
motion, deactivate is a STOP, cleanup closes the port.
