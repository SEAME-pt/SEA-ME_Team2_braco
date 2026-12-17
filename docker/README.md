# braco containers

Ubuntu 26.04 + ROS 2 Lyrical for the myCobot 280 Jetson Nano, in Docker.

Last checked against the code: **2026-12-11**.

## 1. Overview

- **Each machine has two containers:** `dev` for the tools, and the braco system (`real` on the Jetson, `mission` on
  the Raspberry Pi, `sim` on the PC).
- **One `Dockerfile`, five stages:** `base` (ROS 2, ros2_control, pymycobot), then `pc`, `jetson` and `rasp` built on
  top of it. So ROS is the same on every machine. `ci` is `base` plus the CI-only tools and headless MoveIt 2, for the
  CI jobs.
- **On each machine, `dev` and the system use the same image.** The system runs what `dev` built in `ros2_ws`.
- **`COMPOSE_PROFILES` in `docker/.env` says which machine this is** (`pc`, `jetson` or `rasp`). It turns on `sim`,
  `real` or `mission` and picks the image of `dev`.
- **The machines talk over DDS** (ROS 2), on the host network, with the same RMW.
- **The Jetson also runs a CI runner**, `jetson-braco`, as the user `gh-runner`, outside these containers. Its manual
  `hil` job only reads (`docker ps`, `ls -l /dev/ttyTHS1`) and never starts or stops `real`:
  [HIL runner](../docs/guides/ci.md#hil-runner).

| Container | Machine | Image | What it runs | Stays up? |
|---|---|---|---|---|
| `dev` | PC | `braco-image/pc` | Your tools: shell, build, tests, RViz2, MoveIt 2, Gazebo, PlotJuggler 4. `make web` runs the page here | Yes |
| `dev` | Jetson | `braco-image/jetson` | Build and tools | No: one throw-away container per command |
| `sim` | PC | `braco-image/pc` | The simulated arm (Gazebo). Only with `make up SIM=1` | While the simulation runs |
| `real` | Jetson | `braco-image/jetson` | The real arm (driver, temperatures, joystick, camera, `ros2_control_node` with `arm_controller`). No page: it runs on the Pi | Yes |
| `dev` | Raspberry Pi | `braco-image/rasp` | Build and tools | No: one throw-away container per command |
| `mission` | Raspberry Pi | `braco-image/rasp` | MoveIt 2 (`move_group`, no RViz) and the mission node (`move_to_pose`) for the real arm, and the page (`make web`). No devices: it reaches the Jetson over the cable | Yes |

## 2. Files

| Path | What it is |
|---|---|
| `Makefile`, `mk/*.mk` (repo root) | Every command. Paths are defined once in `mk/config.mk` |
| `docker/compose.yml` | The services `dev`, `real`, `mission`, `sim` |
| `docker/compose/nvidia.yml`, `dri.yml` | GPU overrides for the PC |
| `docker/compose/rasp.yml` | The Raspberry Pi's override: `dev` and `mission` use `config/fastdds-pi-cable.xml`, so ROS 2 goes only over the cable. `make` adds it on the Pi by itself |
| `docker/Dockerfile` | Stages `base`, `jetson`, `rasp`, `pc`, `ci` |
| `docker/.env.example` | Copied to `docker/.env` by `make setup` |
| `docker/config/` | `colcon-defaults.yaml`; `team-domains.tsv`: each teammate's ROS domain ([section 6](#6-the-sim-container-pc)); `fastdds-pi-cable.xml`: the Raspberry Pi's DDS only over the cable to the Jetson ([network.md](../docs/hardware/network.md#ros-2-across-the-machines)) |
| `docker/scripts/` | Entrypoint, environment, smoke test, installers; `team-domain.sh` (used by `make setup` and `make lint`) |
| `docker/tests/talker-listener.sh` | The ROS 2 network test (mounted read-only in `dev`) |
| `docker/tests/team-domain-test.sh` | Tests `team-domain.sh` (run by `make lint`) |
| `docker/tests/boot-unit-test.sh` | Tests the `braco.service` that `make boot-on` installs on the Jetson and the Pi (run by `make lint`) |
| `docker/tests/remove-ipc-test.sh` | Tests the `RemoveIPC` part of `make setup` and `make doctor` (run by `make lint`) |
| `docker/tests/domain-check.sh`, `domain_check.py` | Before MoveIt: right domain, exactly one arm. `make domain-check [TARGET=sim]`, or in the MoveIt shell: `bash /opt/seame/tests/domain-check.sh --target real\|sim` |
| `docker/systemd/braco.service` | Starts the system at boot (`make boot-on`): `real` on the Jetson (parks before it stops), `mission` on the Raspberry Pi |
| `docker/systemd/wait-clock.sh` | What `braco.service` runs first: waits until chrony has set the clock ([boot order](../docs/hardware/network.md#boot-order)) |
| `docker/systemd/logind-braco.conf` | Turns `RemoveIPC` off in the Jetson's `systemd-logind` (`make setup`): [section 11](#11-jetson-host) |
| `ros2_ws/` | The workspace, mounted at `/ws` in every container (`src/` = packages, `bags/` = recordings) |

- `make` creates `ros2_ws/src` and `ros2_ws/bags` **as your user**. If Docker created them, they would belong to root
  and `colcon build` could not write to them.
- `make doctor` checks that every project file is there. `make lint` checks the compose files, the scripts
  (shellcheck) and the Dockerfile (hadolint).

## 3. Quick start

```bash
make up          # creates .env if missing, checks the host, builds the image and the code if needed, starts
make status      # containers, CPU/RAM, what the page sees
make shell       # a shell in dev, ROS ready
make down        # stops everything (Jetson: parks the arm first; PARK=0 skips it)
```

- **`make up` is safe to run again:** it skips what is already done.
- After a code change it rebuilds (only what changed) and restarts the system.
- On the Jetson, and on the PC with `SIM=1`, it waits until the arm publishes `/joint_states` (90 s max).

**Without `make`** (from inside `docker/`):

```bash
cp .env.example .env                    # set COMPOSE_PROFILES, USER_UID, USER_GID
mkdir -p ../ros2_ws/src ../ros2_ws/bags # as your user
docker compose build dev
docker compose up -d dev
docker compose exec dev ros_entrypoint.sh colcon build --base-paths src
docker compose up -d sim                # or real on the Jetson
docker compose exec dev bash            # ROS ready
```

- `docker compose exec dev <command>` alone does **not** load ROS: prefix it with `ros_entrypoint.sh`, or use
  `make run CMD='...'`.

## 4. Make commands

`make` alone lists them all.

| Group | Commands |
|---|---|
| System | `up` (`SIM=1` on the PC), `down` (`PARK=0`), `restart` (`PARK=0`), `status`, `logs` (`S=web`, `S=arm_driver`, any word) |
| Web page | `web` (`MOCK=1`: fake arm data), `web-stop` |
| Arm (Jetson) | `zero`, `park`, `rest`, `resume`, `temps`, `bench`, `fault` |
| Development | `shell`, `run CMD='...'`, `build` (`COLCON_ARGS=...`), `test`, `sim-gui`, `gaze-gui`, `rviz-gui`, `camera-gui` (`SIM=1`), `camera-calibrate` (`SIZE=`, `SQUARE=`), `urdf` (regenerates the web page's `braco.urdf`), `moveit` (refuses: says where MoveIt runs), `clean` |
| Setup | `setup` (on the PC also your ROS domain, [section 6](#ros-domain-per-teammate)), `role`, `doctor`, `image` (`IMAGE_ARGS='--no-cache --pull'`), `boot-on`, `boot-off`, `jetson-image` (`NANO=user@host`), `re`, `fclean` |
| Network | `net-test`, `net-talk`, `net-listen`, `domain-check` (before MoveIt; `TARGET=sim`, `WAIT=<s>`) |
| CI | `ci`, `web-test`, `timing-test`, `ci-image`, `ci-ros`, `cppcheck`, `tidy`, `coverage`, `lint`, `format`, `format-check` ([CI guide](../docs/guides/ci.md)) |

**Options**

| Option | What it does |
|---|---|
| `ROLE=pc` / `ROLE=jetson` / `ROLE=rasp` | Forces the machine (normally read from `.env`, or detected) |
| `GPU=dri` | Intel/AMD graphics on the PC (default: NVIDIA, `compose/nvidia.yml`) |
| `GPU=none` | No GPU on the PC. `COMPOSE_FILE` in `.env` sets the GPU permanently |
| `FORCE=1` | Skips the "are you sure?" of `re` and `fclean` |

**Build and clean**

- `make build` always runs colcon. `make up` builds only if something in `ros2_ws/src` changed.
- After `make build`, run `make restart` (or `make up`) to use the new build.
- `make clean`: deletes `build/ install/ log/` and the ROS logs.
- `make re`: also removes this machine's containers, volumes and image, then rebuilds everything. Never touches the
  other machine's image.
- `make fclean`: removes **every** Docker container, image, volume and network on the machine, **other projects'
  too**, and `docker/.env`. Rebuilds nothing: the next `make setup` or `make up` creates `docker/.env` again and asks
  dev, jetson or rasp.
**The Jetson**

- **It never simulates:** no Gazebo, MoveIt or RViz in its image.
- **It builds only what the real arm needs:** `braco_bringup` and its dependencies (driver, teleop, camera,
  interfaces, `mycobot_cpp`, `braco_hardware`, `braco_description`, ros2_control).
  - A new package the real arm needs: add it to `braco_bringup/package.xml` as `exec_depend`.
  - Never make `braco_bringup` depend on a simulation package, or the Jetson builds it too.
- **It builds slowly on purpose** (4 GB of RAM): one package at a time, 2 compiler jobs, `Release`, no tests (they run
  on the PC and in CI), ccache max 1 GB (`CCACHE_MAXSIZE`).

**The Raspberry Pi**

- **It plans and runs the mission, the Jetson drives the arm.** `make up` starts `mission`: `move_group` (no RViz)
  and `move_to_pose` on the real arm (`braco_mission`'s `mission.launch.py`). `make web` adds the page to it.
- **Start it before or after the Jetson:** `mission` waits for `/joint_states` from the Jetson, with a log line every
  10 s and no time limit, then runs the domain check. `make up` waits for `move_group` (`UP_TIMEOUT`), and if it
  times out asks whether the Jetson is up. If `move_group` or `move_to_pose` exits, `mission` stops.
- **At boot:** `make boot-on` installs `braco.service` for `mission`, with `compose/rasp.yml`. It never parks: the
  arm commands stay on the Jetson. As on the Jetson, it first waits for the clock, 60 s at most
  ([boot order](../docs/hardware/network.md#boot-order)).
- **The only MoveIt on the real arm:** `make moveit` refuses on every machine, so no second `move_group` sends goals
  to `arm_controller`.
- **It is detected:** arm64 and "Raspberry Pi" in `/proc/device-tree/model` give `ROLE=rasp`, so `make setup` offers
  it by itself. `make doctor` also checks that `eth0`, the cable to the Jetson, has an address.
- **ROS 2 goes only over the cable:** `make` always adds `compose/rasp.yml`, and `make setup` writes the same
  `COMPOSE_FILE` in its `docker/.env` for a `docker compose` run by hand.
- **It builds only what it runs:** `braco_mission` and its dependencies (`braco_moveit_config`, `braco_workcell`,
  `braco_description`, `braco_interfaces`), `Release`, no tests.
- **The arm commands stay on the Jetson:** `make zero`, `park`, `rest`, `resume`, `temps` refuse to run on the Pi.

## 5. The `real` container (Jetson)

- **Runs** `arm_routine.sh` → `ros2 launch braco_bringup braco.launch.py sim:=false`. The nodes:
  [architecture §3 and §4](../docs/architecture/architecture.md#3-nodes-and-devices).
- **Never moves the arm by itself** when it starts or stops. Stopped, `arm_driver` only stops the arm: the servos
  (own supply) stay on, holding the pose, and the temperature watch stops too. So `make down`, `restart`, `re`,
  `fclean`, `make up` after a rebuild and `braco.service` (`systemctl stop braco`, shutdown) **park the arm first**.
  `PARK=0` skips it. A failed park (STOP latched: `make resume`) stops the `make` command and leaves the system
  running; `braco.service` stops anyway. A plain `docker stop` or a crash of `arm_driver` does not park.
- **Stops when the launch ends** (for example if `arm_driver` loses the port). `arm_driver` is not restarted on
  purpose: a driver fault must be seen.
- **Settings from `.env`:**

  | Variable | What it sets |
  |---|---|
  | `MYCOBOT_PORT`, `MYCOBOT_BAUD` | Serial port of the arm (`/dev/ttyTHS1`, `1000000`) |
  | `LCD_I2C_BUS` | I2C bus of the LCD |
  | `JOYSTICK_DEVICE` | The joystick |
  | `CAMERA_DEVICE` | The camera, a name under `/dev` (`video0`, or `v4l/by-id/...` to survive renumbering) |
  | `I2C_GID`, `INPUT_GID`, `VIDEO_GID` | Device groups, filled by `make setup`. Missing: no LCD or joystick (`make doctor` warns) |
- **Plug in later:** the joystick and the camera can be plugged in after the container started (the host's `/dev` is
  mounted at `/run/hostdev`).
- **One owner of the serial port:** `arm_driver`. A second program gets `Device or resource busy`. Use `make park`,
  `make zero`, `make temps`; for a script of your own, `make down` first.
- **Emergency stop:** software, not wired. STOP from the page or the terminal stops the arm and keeps it stopped
  until `make resume` ([ADR-0005](../docs/decisions/ADR-0005-stop-latch.md), [safety.md §6](../docs/guides/safety.md#6-stopping-the-arm)).
- **No web page here:** it runs on the Raspberry Pi (`mission`), so `make web` refuses on the Jetson.
  See [web/README.md](../web/README.md).
- **Inspect:** `make run CMD='ros2 node list'`, `make logs S=arm_driver`.

## 6. The `sim` container (PC)

- **Starts only with** `make up SIM=1` (`make restart SIM=1` recreates it; `make down` stops it).
- **Runs** the same launch with `sim:=true`: Gazebo (no window), the model, the controllers, `move_group`. Stops when
  Gazebo ends.
- **ROS domain `PC_ROS_DOMAIN_ID`** (the PC; yours, from [ROS domain per teammate](#ros-domain-per-teammate)), never
  22 (the real arm): both publish `/joint_states`, and on one domain they would mix. To reach the real arm from
  `dev`: `ROS_DOMAIN_ID=22 ros2 ...`
- **Its own Gazebo** (`GZ_PARTITION=braco-sim`). A second Gazebo in `dev` on the same domain fights it: stop `sim`,
  or `export ROS_DOMAIN_ID=78` in that shell (outside 20–29, so no teammate's).
- **Windows, in the background:** `make sim-gui` opens Gazebo and RViz (only one: `make gaze-gui`, `make rviz-gui`). Or
  `SIM_GUI=true` in `.env` + `make restart SIM=1`: `sim` opens Gazebo itself.
- **MoveIt:** `SIM_MOVEIT=true` (the default) also runs `move_group` in `sim`; `make rviz-gui` needs it. It starts
  only after the domain check (`--target sim`) passes. On the real arm it runs on the Raspberry Pi (`mission`).
- **Web page:** `make web` (runs in `dev`), http://localhost:8000.
- Step by step: [Run it](../ros2_ws/src/braco_simulation/README.md#run-it).

### ROS domain per teammate

Each teammate's PC (`sim` and `dev`) has its own domain, so two simulations on the lab network never mix. Who has
which domain: [config/team-domains.tsv](config/team-domains.tsv), the only list. These domains are kept for other
uses:

| Domain | Used by |
|---|---|
| 22 | The real arm (`ROS_DOMAIN_ID`) |
| 27 | A PC whose login is not in the list |
| 28 | The braco_hardware test ([CI guide](../docs/guides/ci.md#braco_hardware-test)) |
| 29 | The MoveIt launch test ([CI guide](../docs/guides/ci.md#moveit-test)) |

- **Set by `make setup`** (on the PC): it reads your GitHub login with `gh api user` and writes your domain to
  `docker/.env`. Then `make restart` (`SIM=1` if `sim` runs). Without `gh`: `TEAM_LOGIN=<login> make setup`.
- **Not found** (`gh` missing or not logged in, login not listed): a warning, and `PC_ROS_DOMAIN_ID` stays as it was.
- **A new teammate:** add a line to [config/team-domains.tsv](config/team-domains.tsv). `make lint` (and CI) checks
  it: 20–29, never 22, 27, 28 or 29, each domain once.
- **Why 20–29:** inside 0–101, the range that is safe on Linux
  ([ROS 2 docs, *The ROS_DOMAIN_ID*](https://github.com/ros2/ros2_documentation/blob/rolling/source/ROS-Framework/nodes/About-Domain-ID.rst)).

## 7. Tools

### PlotJuggler 4 (PC)

```bash
make shell
plotjuggler4
```

- **Live topics:** data source *ROS 2 Topic Subscriber* (same domain and RMW, so the Jetson's topics show up too).
- **Recordings:** `ros2 bag record -s mcap -o /ws/bags/run1 <topics>`, then open the bag. The easiest way to compare
  the simulation with the real arm.
- `Update check failed ... 403` at start: harmless.

### ROS 2 network test

| Command | Where | A PASS proves |
|---|---|---|
| `make net-test` | Each machine | ROS 2 works in the container (C++ talker + Python listener) |
| `make net-talk` + `make net-listen` | One on each machine, then swap | The two machines see each other (same domain and RMW, multicast, firewall) |

- Options: `make net-listen COUNT=20 TIMEOUT=60 TOPIC=/arm_test` (defaults 5 / 30 / `/chatter`; `COUNT=0` runs until
  Ctrl-C).
- A FAIL prints what to check, in order.
- `docker/tests/` is mounted read-only: edit the script on the host, no rebuild.
- A talker started without a terminal keeps running: `make restart` or `make down` stops it.

## 8. How the machines stay the same

| Piece | How |
|---|---|
| OS | Every image starts from `ubuntu:26.04` |
| ROS | One `base` stage: the same ROS 2 Lyrical, ros2_control and pymycobot for every machine |
| ROS apt source | `ros2-apt-source` pinned to 1.3.0 (`ROS_APT_SOURCE_VERSION=latest` to resolve it at build time) |
| Gazebo | Only through `ros-lyrical-ros-gz` (Gazebo Jetty). Never `apt install gz-*` by hand |
| RMW / DDS | `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` from `.env`, the same on every machine. Default Fast DDS; Cyclone installed too |
| Network | `network_mode: host` + `ipc: host`. With a firewall, allow UDP between the machines |
| Images | Built locally, never pulled (`pull_policy: never`). `make up` builds a missing one; `make image` rebuilds it |
| Build flags | Same `colcon-defaults.yaml` (symlink-install, RelWithDebInfo, ccache); the Jetson adds its limits |
| User | User `dev` with your `USER_UID`/`USER_GID`, so `ros2_ws` stays writable |
| Real-time | `rtprio`/`memlock` ulimits in `compose.yml`. Rootless Docker refuses them? Delete that block |
| Python | Ubuntu's Python 3.14; `pymycobot` installed into it. `ruff`/`pre-commit` in their own venv |

## 9. Not verified yet

- **Live ROS 2 topics in PlotJuggler** (recordings work).

## 10. If the build fails

| Error | Fix |
|---|---|
| `curl: (60) SSL certificate ... self-signed` | A network proxy re-signs HTTPS: add its CA certificate to the image |
| `could not determine the ros-apt-source version` / 403 | Use the pinned version (not `latest`) |
| `pull access denied ... braco-image/pc` | Your `compose.yml` is old: update it (`pull_policy: never`) |
| `toomanyrequests` pulling `ubuntu:26.04` | Docker Hub limit: `docker login`, or wait |
| "optional packages that could NOT be installed" | Not an error; `make run CMD=seame-smoke-test` lists them |
| `PlotJuggler 4: not installed` | Download failed; the image still works. Rebuild with network, or use `rqt_plot` |
| `Unable to locate package ros-lyrical-...` | ROS repo not reachable, or the package does not exist for your CPU |
| `Cannot uninstall ... installed by debian` | A pip/apt conflict: pin `PYMYCOBOT_VERSION` |

## 11. Jetson host

The Jetson's host is old (JetPack 4.6, Ubuntu 20.04, kernel 4.9), and the containers share its kernel. **Verified:**
the `jetson` image (Ubuntu 26.04 + ROS 2 Lyrical) runs the whole `real` system on it: the arm, the temperatures, the
joystick, the camera and the LCD.

- **After reflashing or updating the host,** check that the userland still runs:

  ```bash
  docker run --rm ubuntu:26.04 bash -c 'uname -r && echo userland-ok'
  ```

  - `Operation not permitted` errors: Docker (or `libseccomp2`) is too old. Update it.
- **Building on the Jetson needs** Docker 24+ and Compose 2.20+. Otherwise build on the PC and copy it:
  `make jetson-image NANO=user@<jetson-ip>`.
- **`RemoveIPC` must be off.** By default `systemd-logind` deletes a user's files in `/dev/shm` when that user's last
  session ends. `real` runs with the same uid and shares `/dev/shm` (`ipc: host`), so after the last SSH session closed
  its nodes stopped receiving each other's topics: the park failed with `arm_driver not available after 10 s` and
  `temperature_monitor` got no readings, until `real` was restarted (seen on the Jetson on 2026-12-17).
  - `make setup` installs [logind-braco.conf](systemd/logind-braco.conf) (needs `sudo`); `make doctor` warns while it
    is on.
  - A Jetson set up before this: run `make setup` once. If the nodes already lost each other, also
    `PARK=0 make restart` (the park cannot run: watch the arm).

## 12. Module 2 (TensorRT)

- Not covered here: the Jetson's CUDA/TensorRT (JetPack 4.6) cannot be used from this Ubuntu 26.04 container.
- Options when Module 2 starts:
  - a separate inference container (dusty-nv `jetson-containers`) talking to ROS 2 over DDS;
  - or inference on the PC (measure the trade-off).

## 13. Handy commands

From inside `docker/`:

```bash
docker compose build --no-cache dev                     # rebuild this machine's image from zero
docker compose down                                     # stop (the cache volumes are kept)
docker compose run --rm dev bash -c 'colcon build && colcon test && colcon test-result --verbose'
docker build --target pc -t braco-image/pc:lyrical docker     # without compose
```
