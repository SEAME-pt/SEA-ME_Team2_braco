# mycobot_cpp

The myCobot 280 without ROS: serial protocol, joint limits and poses, joystick, LCD1602 and teleop logic. It is a
colcon package like the others (so `braco_driver` and `braco_teleop` link it), but depends on nothing from ROS and
publishes no topics.

| Header (`includes/`) | What it holds |
|---|---|
| `mycobot.hpp` | Serial protocol ([protocol_commands.md](../../../docs/hardware/protocol_commands.md)), `JOINT_LIMITS`, `ZERO_ANGLES` / `PARK_ANGLES`, the table margin |
| `joystick.hpp` | `input::Joystick`: reads `/dev/input/js*` events |
| `lcd_display.hpp` | `ui::LcdDisplay`: the LCD1602 over I2C |
| `display.hpp` | `ui::TerminalDisplay`: full-screen terminal status |
| `teleop_logic.hpp` | Jogging logic shared by `joystick_teleop`, `joystick_all_joints` and `joystick_display`; tested in `braco_teleop/test/` |

**Servo temperatures:** `getTemps()` returns a `TempReading`: `Ok`, `NoReply` or `Implausible` (an unknown
format, or a joint outside `TEMP_PLAUSIBLE_MIN_C`..`TEMP_PLAUSIBLE_MAX_C`, 1–99 °C; 0 is a servo that did not
answer), plus the reply's raw bytes for the log (`hexBytes()`). The reply has no checksum, so one wrong byte is
refused instead of read as a hot servo. `checkTemps()` gives a level only for an `Ok` reading.

**Gripper value:** `getGripperValue()` returns how open the gripper is, 0 (closed) to 100 (open), or nothing without a
valid reply. An object between the fingers stops it in between:
[measured values](../../../docs/hardware/protocol_commands.md#gripper-value). Leave a pause after `setGripperState()`
before the next call: the arm can lose the gripper command.

The URDF (`braco_description`) and `braco_moveit_config/config/joint_limits.yaml` must keep their joint limits equal
to `JOINT_LIMITS`; their tests fail otherwise.

**Use from another package:**

```cmake
find_package(mycobot_cpp REQUIRED)
target_link_libraries(my_node mycobot_cpp::mycobot_cpp)
```

**Stand-alone tools** (`srcs/`, built by the `Makefile` next to `CMakeLists.txt`, not by colcon): `zero`, `park`,
`joystick_all_joints`, `joystick_display`, `pid_tool`, `temps_lcd`. They open the serial port themselves, so run
`make down` first. Prefer `make idle`, `make zero`, `make park` and `make temps`, which go through `arm_driver`.

```bash
cd ros2_ws/src/mycobot_cpp && make && ./temps_lcd
```

Their devices can be changed with environment variables (the tests point them at fakes):

| Variable | Default | Used by |
|---|---|---|
| `MYCOBOT_PORT` | `/dev/ttyTHS1` | every tool |
| `MYCOBOT_JOYSTICK` | `/dev/input/js0` | `joystick_all_joints`, `joystick_display` |
| `MYCOBOT_LCD_BUS` | `/dev/i2c-0` | `temps_lcd` |

**Tests** (`test/`, run by `make test` and `make coverage`): `test_serial` and `test_tools` use `PtyArm`
(`test/pty_arm.hpp`), a fake arm on a pseudo-terminal that answers like the real one. When tests are built (not on
the Jetson) it is installed with the headers, so other packages' tests can use it too: `#include "pty_arm.hpp"` and
link `util`.
