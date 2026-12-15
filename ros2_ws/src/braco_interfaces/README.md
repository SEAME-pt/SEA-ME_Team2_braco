# braco_interfaces

Messages, services and actions of the braco arm. Every node that commands or watches the myCobot 280 uses these types.

| Type | Used on | Meaning |
|---|---|---|
| `msg/ArmCommand` | `/arm/command` | Motion for `arm_driver`: `STOP`, `JOINTS` (one target per joint), `ALL_ANGLES` (six angles at one speed) or `HALT`, plus `source` (`web`, `joystick`, `script`, `mission`). The newest command replaces any pending one. Only the control owner's motion is obeyed; `STOP` and `HALT` always are. `STOP` latches until `/arm/release_stop`, `HALT` (routine stop) does not ([ADR-0005](../../../docs/decisions/ADR-0005-stop-latch.md)). |
| `msg/JointTarget` | inside `ArmCommand` | One joint goal: joint 1..6, angle in degrees, speed 1..100. |
| `msg/ServoTemperatures` | `/arm/servo_temperatures` | The six servo temperatures in °C; `valid = false` when the arm did not answer. |
| `msg/ServoVoltages` | `/arm/servo_voltages` | The six servo supply voltages in V; `valid = false` (and all zero) when the arm did not answer. |
| `srv/SetGripperValue` | `/arm/set_gripper_value` | Move the gripper to an opening, `value` 0 (closed) .. 100 (open); an object stops it before. Answers `success` and a `message`. |
| `srv/GetGripper` | `/arm/get_gripper` | Read once how open the gripper is. Answers `success`, `value` (0 closed .. 100 open; means nothing when `success` is false) and a `message`. |
| `srv/TakeControl` | `/arm/take_control` | Become the control owner (`source`, `force`) or give it back (`release`). Answers `success`, the `owner` after the call (`""` = free) and a `message`. |
| `action/MoveToPose` | `/move_to_pose` (`braco_mission`) | Move the `tcp` to a `PoseStamped` through MoveIt 2. An orientation of all zeros asks for the position only; `position_only_fallback` retries with the position when the full pose has no plan. `velocity_scaling` sets this goal's speed, between the node's `velocity_scaling` and `max_velocity_scaling` (0: the node's `velocity_scaling`). Result: `success`, the position and orientation error measured from TF after the move, `position_only`, `message`. Feedback: the `stage`. |
| `action/MoveCartesian` | `/move_cartesian` (`braco_mission`) | Move the `tcp` in straight lines from where it is through `waypoints` (one `header` frame for all) with MoveIt 2 `computeCartesianPath`. A waypoint orientation of all zeros keeps the start orientation; `velocity_scaling` as in `MoveToPose`; `eef_step_m` and `min_fraction` at 0 take the node's defaults (0.005 m, 1.0). Nothing moves when less than `min_fraction` of the path is planned. Result: `success`, `fraction`, `max_deviation_m` of the planned path from the lines, the position and orientation error at the last waypoint, `message`. Feedback: the `stage`. |
| `action/PickAndPlace` | `/pick_and_place` (`braco_mission`) | Pick an object and place it. Each end is a spot named in `braco_mission`'s workspace file (`pick_spot`, `place_spot`) or a `PoseStamped` (`pick`, `place`, same conventions as `MoveToPose`), not both; `object` names the object (grasp height, gripper openings, speed cap), empty for none. Stages: open, pre-grasp `approach_height_m` above the pick pose (vertical: +z of the planning frame), straight line down, close, grasp check, straight line up, pre-place, straight line down, open, straight line up. `approach_height_m` at 0 takes the node's default. A stage that fails ends the goal: nothing moves after it; an unknown name is refused before anything moves. Result: `success`, `failed_stage` (empty on success; `goal` or `control` when nothing moved), `grasp_checked` (the gripper said it held the object; `false` where it cannot tell), the position and orientation error measured from TF at pick and at place (NaN where not reached), `message`. Feedback: the `stage`, one of the `STAGE_*` constants. |
| `action/ChessMove` | `/chess_move` (`braco_mission` `chess_move.py --serve`) | Play one chess move: `move` as on the script's command line (`Nf6d5`, `d5xe4`), `captured` for a capture, `ghost` (motion and gripper only, no grasp check) and `ghost_lift_m` (0: the default). The squares come from `braco_mission`'s `config/chessboard.yaml`, read for every goal. One goal at a time, not cancellable. Result: `success`, `message`. Feedback: the `stage`. |

```bash
ros2 interface show braco_interfaces/msg/ArmCommand
ros2 topic echo --once /arm/servo_temperatures     # on the Jetson, with the arm running
ros2 service call /arm/take_control braco_interfaces/srv/TakeControl "{source: script, force: true}"
```

Python: `from braco_interfaces.msg import ArmCommand`. C++: `#include "braco_interfaces/msg/arm_command.hpp"`,
then link `${braco_interfaces_TARGETS}`.
