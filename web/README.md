# braco (web page)

The team's interface to the myCobot 280: live telemetry and control of the arm, its camera, its ROS 2 graph, the repository
docs and the sprints. It is served by the Jetson and opened from everybody's PC at the same time, and **every page
is in sync**: who is online, who controls the arm, what each person did, and the operator's control panel as it moves.

| Page | What it shows | Where it comes from |
|---|---|---|
| **Home** | arm summary, who is on the page, ROS 2 node health, activity log, current sprint, shortcuts | the other pages |
| **Arm** | 3D model with the gripper as it is and each joint marked 🔒 locked or ✋ free, angles with soft/firmware limits, temperatures, the camera, cartesian pose, 60 s history, activity, protocol table, limits and factory PID | `/ws` + `/model` + `js/specs.js` + `/api/camera/stream` |
| **Control** | moves the arm joint by joint: STOP, Park, Zero, wake up, shared speed, per-joint sliders, release one joint or all, gripper, LED, rest mode, with the camera and a chart of the servo temperatures beside them; activity | `/ws` + `/api/camera/stream` |
| **Pick & place** | the arm seen from above with its reach (tool pointing down), the pick and the place chosen by clicking or dragging on the map, a `/pick_and_place` goal for braco_mission and its stages and result | `/ws` (`mission`) + `js/kinematics.js` |
| **ROS 2** | *Health*: arm_driver / temperature_monitor / joystick_teleop up or missing, driver services, `/diagnostics`. *Graph*: every node, topic (with live echo and rate), service and action | the web server's ROS 2 node |
| **Docs** | every `.md` in the repository, grouped by topic, rendered | `GET /api/docs` |
| **Sprints** | milestone timeline, countdown, one card per `SPRINT N` issue with its sub-issues, and a page per sprint (`#/sprints/N`) | GitHub API, 5 min cache |

## Working together on the page

- **Your name** is asked once and remembered in the browser (change it with the 👤 button in the sidebar).
- **One operator at a time.** Click *Take control* in the sidebar. Everybody else sees "View only: <name> is in
  control", with your panel mirrored live (speed, step, the slider you are dragging). Every command except STOP
  needs control, and runs one at a time (a second one while the first is running is refused as *busy*).
- **STOP works for everybody**, operator or not, and stops the arm whoever moves it (the joystick too).
  It latches ([ADR-0005](../docs/decisions/ADR-0005-stop-latch.md)): the page shows a banner, motion is refused,
  and anyone can **Release STOP** from 3 s after it. The release does not move the arm.
- **Releasing joints** (operator only): *Release* on a joint, or *Release all*, frees them where they are to move the arm
  by hand, without parking. The page asks first: hold the arm, what the joint carries falls
  ([safety.md §6.4](../docs/guides/safety.md#64-moving-the-arm-by-hand)). `arm_driver` refuses it
  during a STOP, while the arm moves or while `mission` has the control. Everybody sees which joints are free, and
  nothing moves the arm until *Lock* or *Lock all* holds them where they are
  ([the driver's rules](../ros2_ws/src/braco_driver/README.md#arm_driver)). In Gazebo only the state is simulated:
  [nothing falls](../ros2_ws/src/braco_simulation/README.md#releasing-joints).
- **The page is one client among others.** On the real arm, taking control also asks `arm_driver` for the arm
  ([ADR-0002](../docs/decisions/ADR-0002-unique-control.md)): while another client (the **joystick**, `make zero` / `make park`
  or `mission`) has it, or a STOP is latched, *Take control* is refused (409) and the page shows who is in control. While the page has it, the
  joystick is ignored unless someone holds its button 8 for about 1 s; then the page's control ends at once.
- **Speed is shared**: one value held by the server, shown to everybody, changed only by the operator (viewers see
  it locked). It is capped at **80**; going above asks the operator to accept a warning, and the fast range is
  dropped again when control is released.
- Control is released by the operator, when the operator's page is closed (5 s later, so a reload keeps it), or
  after **60 s** without a command or a touch of the control panel. The sidebar shows the countdown.
- **The camera** (eye-in-hand) is shown live on the Arm and Control pages to everybody, operator or not. It comes
  from the `camera` node ([braco_camera](../ros2_ws/src/braco_camera/README.md)) through
  `/camera/image_raw/compressed`: the page never opens the camera. While no frames arrive (camera unplugged, node
  down, a page without ROS) it shows why and opens the stream again once they come back. *⤓ Frame* saves the
  current frame as a JPEG.
- **Pick & place** sends one [`/pick_and_place`](../ros2_ws/src/braco_mission/README.md#pick-and-place) goal: braco_mission
  plans and moves the arm, the page only chooses the two points. The map shows where the `tcp` reaches with the tool
  pointing down at the chosen heights (`js/kinematics.js`: the URDF's joint chain, joint limits, the elbow at most
  20° as braco_mission plans, the base kept clear); MoveIt still decides. It also draws the lab bench as measured
  (`braco_workcell`: tables, the gap from y = -92.5 to -82.5 mm, nothing behind x = -90 mm) as warnings only. Coordinates are braco_mission's
  `world` frame: the table surface under the arm, x forward, y to the left, in mm. The operator's points are
  mirrored live to everybody; the last ones are remembered in the browser. braco_mission must be running
  (`ros2 launch braco_mission move_to_pose.launch.py`, `real:=true` for the real arm), else *Run* stays disabled and
  the page says why. While the goal runs the operator **lends** the arm to it: on the real arm the page gives up
  `web` so braco_mission can take the control as `mission`, keeps the lease (it does not expire), refuses every other
  command as busy, and takes `web` back when the goal ends. *Cancel* (operator) stops the goal; STOP works for
  everybody; releasing the lease cancels it too. braco_mission moves at its own `velocity_scaling`, not the page's speed.
- **Activity log**: commands, STOPs, failures, control changes, joins and leaves, for everybody (Home and Arm pages).
  Other people's actions also pop up as toasts.

## The 3D arm

The Arm page draws [`braco_description`](../ros2_ws/src/braco_description/README.md)'s model, the same URDF and meshes as
RViz and Gazebo, with the camera and the gripper. Not the lab bench: the floor is the table surface.

- `js/arm-model.js` reads `urdf/braco.urdf` and the meshes from `/model`. It knows only what our URDF uses (fixed,
  revolute and mimic joints, one COLLADA mesh per visual) and throws on anything else.
- `js/arm3d.js` is the view: joint rings and labels, trail of the tool tip, camera.
- **The labels say if a joint is locked (🔒) or free to move by hand (✋)**, from `released` in the telemetry, and the
  ring of a free joint glows. Only the name: the page is not connected to the arm, or does not know.
- **The fingers follow the gripper** (`gripper_open` in the telemetry, 0 closed to 100 open) and are drawn open while it
  is unknown. Gazebo gives it in `/joint_states`. On the real arm the server asks `/arm/get_gripper` every second, only
  while the arm is still: a read keeps the serial port, and a STOP would wait for it. So there the fingers can be about
  1 s late, and do not change during a move.
- **Checked against RViz** on 2026-12-15 (PC, Gazebo simulation, gripper closed, same camera in both): at zero,
  `[0, 0, 0, 40, 0, 0]` and park the two silhouettes fit best with no shift, to the pixel, in the 3D and front views.
- **Checked on the real arm** on 2026-12-15 (page on a PC, Wi-Fi): the empty gripper opened and closed by another page
  read 99 and 0, and the fingers on the page matched it.
- **Load time**, 2026-12-15, page served by the Raspberry Pi 5 (mock data) to Chrome on a PC over the lab Wi-Fi, 5 loads
  each, from opening the Arm page to the arm drawn: first visit 1.2 to 2.2 s (6.45 MB of model), reload 0.9 to 1.8 s
  (0.01 MB). Not measured on a phone.

Presence and the lease live in the server's memory: run **one** uvicorn process (`--workers 1`, the default).

## Run

The page is separate from `make up`: `make web` adds it to the machine's running container, on port 8000 (`WEB_PORT`
in `docker/.env`), and runs `make up` first if that container is not running. `make web` again replaces it (after
editing `web/`), `make web-stop` stops it; the arm nodes keep running either way (no zero, no park).

**On the real arm** it runs on the Raspberry Pi, in the `mission` container, next to `move_group` and
`move_to_pose`, and reaches `arm_driver` on the Jetson over the cable. The Jetson has no page: there `make web`
refuses, so its RAM stays for the arm's nodes.

```bash
make up                  # MoveIt 2 and the mission node (no page)
make web                 # the page: http://<pi-ip>:8000 (the Pi's Wi-Fi address from a PC on the lab network)
make logs S=web          # only the page's log lines
```

There the page uses `ARM_SOURCE=ros`: it never opens the serial port, it is a client of `arm_driver`
([docker/README.md](../docker/README.md)). Without `ARM_SOURCE` or `ARM_MOCK=1` the server refuses to start: there
is no direct serial mode. Its lease is `arm_driver`'s control owner `web`, renewed every second while it lasts; the
temperature levels come from `/diagnostics` (`temperature_monitor`). A move is a stream of targets at most 15° ahead of the real angles, resent
every 100 ms, exactly like `braco_bringup/src/arm_moves.cpp`; if the page dies, the driver's 300 ms watchdog stops the
arm. Park uses the firmware limits and, like `make park`, releases the servos and enters rest mode once it arrives (STOP or a newer command before that cancels it). Wake up leaves rest mode
and powers the servos without moving the arm (rest mode is only entered with the *Rest on* button).

**On a PC** it runs in the `dev` container with `ARM_SOURCE=gazebo` (http://localhost:8000), on the PC's domain (`PC_ROS_DOMAIN_ID`),
so it drives whichever Gazebo runs there:

```bash
make up SIM=1 # the simulation (the sim container)  - or gazebo.launch.py in a make shell
make web                 # the page drives the Gazebo arm
```

The ROS 2 page then shows the PC's graph. The server finds the machine's role like the root Makefile does
(`SEAME_ROLE`, `COMPOSE_PROFILES`, then the CPU): `ARM_SOURCE=gazebo` refuses to start on the Jetson.

**Without the arm or Gazebo** (mock data, for working on the page itself), on either machine:

```bash
make web MOCK=1          # the page with synthetic arm data; make web again for the real source
```

## Tests

```bash
make ci          # with the host checks and lint; the tests alone: .venv/bin/python -m pytest web/tests -q
```

No arm, no ROS and no network needed:

- `tests/test_server.py`: HTTP routes, `/ws` (presence, lease, live mirror of the operator's panel, STOP for viewers,
  activity), docs path checks, GitHub sprint grouping (fake responses), cache, Gazebo source with fake messages.
- `tests/test_session.py`: the hub with a fake clock: one operator, commands locked for the others, STOP for
  everybody, one command at a time, idle expiry, reload vs closing the page, activity log; with a fake driver
  control: taking asks it, refused while the joystick has it, kept alive every tick, lost when forced away.
- `tests/test_server.py` also covers the 3D model's files: every mesh and texture the URDF names is served, compressed
  once, not sent again on a reload, and nothing else of the package is served.
- `tests/test_server.py` and `tests/test_ros_arm.py` also cover the gripper's opening: from Gazebo's joint, from
  `/arm/get_gripper` only while the arm is still, kept when a read fails.
- `tests/test_server.py` also covers the camera with fake frames: online/offline, rate, staleness, snapshot and
  the MJPEG stream.
- `tests/test_mission.py`: the goal check, the mock's stages and cancel, `PickPlace` against a fake action client
  (world poses with the tool down, feedback, result with NaN errors, cancel, no server, a refused goal).
- `tests/test_session.py` and `tests/test_server.py` also cover pick and place: lending the control (busy commands,
  no expiry, `mission` taking it is expected, the joystick is not), giving it back once braco_mission frees it, the
  routes with the mock (lease, 422, 409 while running, every stage over `/ws`, cancel, releasing the lease, STOP).
- `tests/test_ros_arm.py`: `RosArm` with a fake bridge: joint states, bounded steps resent inside the 300 ms watchdog,
  STOP and newer commands cancel a move, timeout, park (releases and rests on arrival, not when cancelled), wake (no movement), releasing and locking joints, gripper/LED,
  `source: web` on every command, take/release control, losing it ends a move without STOP, temperature levels
  from `/diagnostics`; the ROS panels without ROS.

The host fallback targets the Jetson's Python 3.8. To test that version from a PC:

```bash
docker run --rm -v "$PWD":/src:ro python:3.8 bash -c 'cp -r /src /w && cd /w && rm -rf .venv && make .venv/.web-test-installed && .venv/bin/python -m pytest web/tests -q'
```

## Environment variables

| Variable | Default | Use |
|---|---|---|
| `ARM_SOURCE` | — | `ros`: the arm through arm_driver (the `real` container sets it); `gazebo`: Gazebo over ROS 2 (PC only). One of `ARM_SOURCE` / `ARM_MOCK` is required |
| `ARM_MOCK` | — | `1` uses mock data |
| `BRACO_ROS` | `1` | `0` never starts ROS 2 (health and graph stay empty) |
| `GZ_JOINT_NAMES` | myCobot 280 URDF names | joints in `/joint_states` for Gazebo, comma separated |
| `WEB_PORT` | `8000` | port of the page in the `real` (Jetson) / `dev` (PC) container (`docker/.env`) |
| `GITHUB_TOKEN` | — | optional; raises the GitHub API limit (60 req/h without) |
| `GITHUB_REPO` | `SEAME-pt/SEA-ME_Team2_braco` | repository of the sprints |

## Layout

```
web/
  server/app.py         FastAPI: /api/*, the /ws live connection, static files
  server/session.py     presence, control lease, one command at a time, lending the arm to braco_mission, activity log
  server/mission.py     PickPlace (/pick_and_place action client), MockPickPlace
  server/arm.py         RosArm (arm_driver), GazeboArm, MockArm
  server/ros.py         the one shared rclpy node (imported lazily: the server runs without ROS)
  server/ros_health.py  arm nodes and /diagnostics
  server/ros_graph.py   read-only graph explorer and topic echo
  server/camera.py      the camera node's JPEG frames as an MJPEG stream
  server/model.py       the arm's URDF and meshes from braco_description, compressed once each
  server/docs.py        finds, groups and reads every Markdown file in the repository
  server/github.py      milestones, SPRINT issues and sub-issues
  static/js/arm3d.js    the 3D arm; static/js/arm-model.js reads its URDF and meshes
  static/               plain HTML/CSS/JS, no build (three.js, marked and highlight.js from a CDN)
```

## API

Commands take the tab's id in the `X-Client-Id` header. Without control they answer **423**, while another command
runs **409**.

| Route | Description |
|---|---|
| `WS /ws` | the page's connection. First message `{"type": "hello", "id", "name", "page"}`; then the server sends `telemetry` (200 ms), `presence`, `lease` (with `lent` while braco_mission has the arm), `activity`, `ui`, `speed`, `mission`, `health`, `graph` (ROS page), `echo` (watched topic); the page sends `ui`, `page`, `rename`, `watch` / `unwatch` |
| `WS /ws/telemetry` | bare snapshot stream every 200 ms (scripts, old pages) |
| `GET /api/status` | latest arm snapshot (`capabilities` lists what the source supports) |
| `POST /api/control/take` · `/release` | take / release control; take answers **409** while another client has the arm or a STOP is latched |
| `GET /api/session` | clients, lease and activity log |
| `POST /api/stop` | STOP, **anyone**; it latches |
| `POST /api/release_stop` | release a latched STOP, **anyone**; 409 inside the 3 s hold; the arm does not move |
| `POST /api/pose/{park\|zero}` | move to a fixed pose at the shared speed; 409 while resting |
| `POST /api/wake` | leave rest mode and power on; the arm does not move |
| `POST /api/joint/{1-6}` `{angle}` | move one joint, inside its soft limit, at the shared speed |
| `POST /api/joint/{1-6}/release` `{free}` | `true` frees one joint to move it by hand, `false` locks it where it is; 409 when `arm_driver` refuses |
| `POST /api/release_all` | free the six joints without parking; `/api/wake` locks them again. While a joint is free every move is 409 |
| `POST /api/speed` `{value, unlocked}` | the one speed everybody shares (1-100), **operator only**. Above 80 it needs `unlocked: true` (the page asks the operator to accept a warning); releasing control puts a speed above 80 back to 80 |
| `GET /api/pick_place` | `{available, error, running, stage, stages, goal, by, started, finished, result}` of the pick and place; the same comes over `/ws` as `mission` |
| `POST /api/pick_place` `{pick: {x, y, z}, place: {x, y, z}, approach_m}` | metres, `world` frame, tool pointing down; **operator only**, answers once braco_mission accepted the goal. **422** for a point that is surely wrong (z outside 20-250 mm, approach outside 20-100 mm, the same point twice), **409** while a goal runs, a STOP is latched or the arm rests, **503** without braco_mission. Every other command is **409** until the goal ends |
| `POST /api/pick_place/cancel` | stop the running goal, **operator only** |
| `POST /api/rest` `{on}` · `/api/gripper` `{closed}` · `/api/led` `{r, g, b}` | rest mode, gripper, Atom LED (ROS and mock sources) |
| `GET /api/ros/health` · `/graph` | the ROS 2 panels |
| `GET /model/{path}` | the arm's 3D model from [`braco_description`](../ros2_ws/src/braco_description/README.md): `urdf/braco.urdf` and `meshes/`, gzipped, **304** when the browser's copy is still good; **404** for any other file |
| `GET /api/camera/status` | `{online, fps, age, bytes, error}` of `/camera/image_raw/compressed` |
| `GET /api/camera/stream` | MJPEG (`multipart/x-mixed-replace`) of the camera, at most 15 fps per viewer, for an `<img>`; ends when the camera goes offline, **503** if it already is |
| `GET /api/camera/snapshot` | the newest frame as `image/jpeg`; **503** without one |
| `GET /api/docs` · `/api/docs/{path}` | document list / Markdown of one |
| `GET /api/sprints?refresh=1` | sprint data (`refresh` skips the cache) |

## Keeping it up to date

- **New document:** put the `.md` anywhere in the repository and it shows up (its group is set in `server/docs.py`).
- **New sprint:** create the issue titled `SPRINT N | Name` and add the tasks as sub-issues on GitHub.
- **Limits, PID or commands changed in `mycobot.hpp`:** update `static/js/specs.js`.
- **The robot model changed** (`braco_description`): run `make urdf` and commit `braco.urdf`; the page needs no edit.
  Only the joint rings' place and size (`RINGS` in `static/js/arm3d.js`) are set by hand.
- **arm_driver's interface changed:** update `RosArm` in `server/arm.py` (its docstring lists the topics and services).
