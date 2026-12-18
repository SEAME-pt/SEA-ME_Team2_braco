---
status: accepted
date: 2026-12-07
deciders: all
---

# The Jetson and the Raspberry Pi talk Fast DDS over the cable, with the Pi limited to the cable

## Context

The arm now has two computers joined by an Ethernet cable: the Jetson Nano, which owns the serial port, the LCD and
the joystick, and the Raspberry Pi 5, which has the CPU for MoveIt. Both are also on the school Wi-Fi, and so are the
team PCs. With Fast DDS's default profile, the two boards sent each other every packet twice, once over the cable and
once over the Wi-Fi ([network.md](../hardware/network.md#ros-2-across-the-machines)). The cable runs at 100 Mb/s, not
the gigabit both boards support.

**Question:** how do the Jetson and the Pi exchange ROS 2 traffic, and which nodes run on each?

## Drivers

- One owner per device: the serial port, the LCD and the joystick are wired to the Jetson
- Safety next to the hardware: STOP and the latch stay in `arm_driver` ([ADR-0005](ADR-0005-stop-latch.md))
- `/joint_states` reaches the Pi at the rate the Jetson publishes it, with no loss
- MoveIt's CPU load runs on the Pi, not on the Jetson Nano
- No traffic sent twice over two interfaces
- A teammate's PC can still see the arm (RViz, the web page)
- No extra process that must be running for the link to work

## Options

Measured 2026-12-03 and 2026-12-04: Jetson Nano with the `real` container running and the arm not moving, Raspberry
Pi 5 (16 GB, Debian 13), cable at 100 Mb/s, Fast DDS 3.6.2 (`rmw_fastrtps_cpp`), domain 22, reliable QoS. Round trip
Pi → Jetson → Pi, timed on the Pi's clock. p99 − p50 is the spread of the slow tail.

| Path | 200 B at 50 Hz, 1000 messages: p50 / p99 / max | 100 KB at 10 Hz, 300 messages: p50 / p99 | Lost |
|---|---|---|---|
| Cable only (Pi profile) | **3.11** / 6.11 / 8.26 ms | **20.66** / 26.31 ms | 0 |
| Wi-Fi only | 5.49 / 10.56 / 20.67 ms | 31.35 / 44.54 ms | 0 |
| Both interfaces (Fast DDS default) | 2.71 / 6.64 / 9.10 ms | not measured | 0 |

Most of the 100 KB round trip is the wire: 2 × 100 KB at 100 Mb/s is about 16 ms. `/joint_states` from the real arm
arrived at 18.8 Hz on the Pi while the Jetson saw 18.7 Hz.

Each option was also measured on 2026-12-07: Raspberry Pi 5 ↔ Jetson Nano over the cable, idle, 64 B and 1024 B at
50 Hz, 3000 messages (60 s) per run, 3 runs per payload and QoS (reliable and best effort), so 12 runs per option.
Round trip timed on the Pi's clock. Each value is the median over the runs; max and lost are over all runs.
A raw UDP echo with no ROS 2 is the baseline.

| Option | Median (p50) | p99 | Std dev (σ) | Max | Lost | First reply |
|---|---|---|---|---|---|---|
| Raw UDP (baseline, 6 runs) | 1.23 ms | 2.97 ms | 0.35 ms | 13.15 ms | 0 | < 0.01 s |
| **Fast DDS** | **3.62 ms** | **6.81 ms** | **0.78 ms** | 14.73 ms | 0 | 0.01–0.05 s |
| Cyclone DDS | 3.44 ms | 6.53 ms | 0.64 ms | 13.46 ms | 0 | < 0.01 s |
| Fast DDS discovery server | 3.59 ms | 6.70 ms | 0.74 ms | 19.47 ms | 0 | 0.50–0.93 s |
| `ROS_STATIC_PEERS` | 3.76 ms | 6.87 ms | 0.76 ms | 326.06 ms | 21 of 36000 | 0.01–0.71 s |
| `rmw_zenoh_cpp` | 4.66 ms | 8.28 ms | 0.83 ms | 17.59 ms | 0 | 0.01 s |

ROS 2 adds about 2.4 ms to the round trip whatever the RMW. Payload size and QoS made no difference at these sizes.
With static peers, 6 of 12 runs had a stall of 300 ms or more, and all 21 lost messages were best effort.

| Option | Config | Pros | Cons |
|---|---|---|---|
| **Fast DDS, Pi on the cable only** | `FASTDDS_DEFAULT_PROFILES_FILE` → [fastdds-pi-cable.xml](../../docker/config/fastdds-pi-cable.xml) on the Pi: UDPv4 on `eth0` with the netmask filter, plus SHM. Jetson and PCs on the default | Already the RMW on every machine and shipped with ROS 2; no extra process; one copy of each packet; smallest p99 − p50 spread measured | No DDS between a PC and the Pi; the profile must be passed to every container on the Pi |
| Fast DDS default on both interfaces | Nothing to set | Zero config; p50 slightly lower | Every packet sent twice (2759 from the Pi's cable address, 2755 from its Wi-Fi address in 40 s); doubles the load on the Wi-Fi |
| Fast DDS over the Wi-Fi only | Profile with `wlan0` in the allowlist | The PCs see the Pi | About 2× the latency and 3× the worst case of the cable; shares the school network |
| `rmw_zenoh_cpp` | `RMW_IMPLEMENTATION=rmw_zenoh_cpp` on every machine, `zenohd` running | Routes across networks, bridges PC ↔ Pi | Every machine changes RMW; `zenohd` must be running or nothing is discovered; p50 about 1 ms higher than Fast DDS |
| Fast DDS discovery server | `ROS_DISCOVERY_SERVER=JETSON_CABLE_ADDR:11811`, server on the Jetson | No multicast | A server process that must be running; the Wi-Fi duplicate stays unless also profiled; first reply up to 0.93 s |
| `ROS_STATIC_PEERS` | `ROS_STATIC_PEERS=JETSON_CABLE_ADDR` / `PI_CABLE_ADDR` | No multicast | Only adds peers: does not stop the Wi-Fi copy; stalls of 300 ms or more and lost messages |
| Cyclone DDS | `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` on every machine | Same latency as Fast DDS | Every machine changes RMW for no measured gain |
| Custom socket bridge | Own TCP/UDP node on each board | Full control | Code to write and test; re-does what DDS gives. Not measured |

## Decision

**Fast DDS with the Pi limited to the cable by its profile**, because it is already the RMW on every machine, it
needs no extra process, and it sends each packet once with the smallest p99 − p50 spread measured.

### Node placement

| Machine | Nodes | Why |
|---|---|---|
| Jetson Nano | `arm_driver`, `ros2_control_node` + `arm_controller`, `robot_state_publisher`, `temperature_monitor`, `joystick_teleop`, `camera` | The serial port, the LCD, the joystick and the USB camera are wired to it; safety stays next to the hardware |
| Raspberry Pi 5 | `move_group`, mission, `braco_web` | The operator machine: planning CPU and the web page |

The 100 Hz `/arm/command` stays inside the Jetson. What crosses the cable:

| Interface | Kind | Direction |
|---|---|---|
| `/arm_controller/follow_joint_trajectory` | action | Pi → Jetson |
| `/joint_states`, `/tf`, `/tf_static` | topics | Jetson → Pi |
| `/arm/stopped`, `/arm/control_owner` | topics | Jetson → Pi |
| `/arm/command` STOP and HALT from `braco_web` | topic | Pi → Jetson |
| `/camera/image_raw/compressed` | topic | Jetson → Pi |
| `/arm/take_control`, `/arm/release_stop`, `/arm/power_on`, `/arm/release_servos`, `/arm/set_gripper`, `/arm/set_read_only` | services | Pi → Jetson |

### PC ↔ Pi

The Pi's profile leaves a PC with no DDS path to the Pi. Options:

| Option | Pros | Cons |
|---|---|---|
| Web only: a browser on the PC opens `braco_web` on the Pi over the Wi-Fi | No DDS change; already how the arm is operated | No RViz on the PC for MoveIt on the Pi |
| The Jetson routes between the Wi-Fi and the cable | PCs reach the Pi over DDS | IP forwarding and a firewall rule on the Jetson, a route on each PC; multicast discovery does not cross a router, so static peers too |
| `zenohd` bridges both networks | Discovery across networks | A router process that must be running; every machine moves to Zenoh |
| A switch puts the PC on the cable | Plain DDS, no routing | Extra hardware; the PC must be next to the arm |

**Chosen (2026-12-10): web only.** MoveIt on the real arm runs only on the Pi, in its `mission` container, so no PC
needs DDS to the Pi; `make moveit` refuses on every machine. A PC opens the page on the Pi in a browser and runs
MoveIt only on its own simulation.

### Safety when the cable drops

Not built here; input for the link-loss work.

- `arm_controller` on the Jetson finishes the trajectory it has, with no one watching from the Pi.
- A STOP from `braco_web` on the Pi cannot reach `arm_driver`. The joystick on the Jetson still can.
- `move_group` sees stale `/joint_states` and may plan from a wrong start.
- Proposal: a guard on the Jetson that latches STOP ([ADR-0005](ADR-0005-stop-latch.md)) when the Pi is lost
  for longer than a set time, released only by a person.

## Consequences

- ✅ One copy of each packet; the Wi-Fi carries none of the Jetson ↔ Pi traffic
- ✅ The 100 Hz command loop and STOP stay on the Jetson, next to the serial port
- ✅ No new process and no new RMW
- ❌ No DDS between a PC and the Pi: no RViz on a PC for the real arm's MoveIt
- ❌ Every container on the Pi needs `FASTDDS_DEFAULT_PROFILES_FILE`
- ⚠️ A cable drop leaves the arm without the Pi's STOP until a link-loss guard exists
- ⚠️ 100 Mb/s: a 100 KB message already costs about 16 ms of wire time per round trip

### Notes for the Pi image

- Built for arm64 without Gazebo: the Pi runs `move_group`, the mission and `braco_web`, never the simulation
- Every container on the Pi sets `FASTDDS_DEFAULT_PROFILES_FILE` to
  [fastdds-pi-cable.xml](../../docker/config/fastdds-pi-cable.xml) and runs with `ipc: host` for shared memory
- Same environment as the Jetson: `ROS_DOMAIN_ID=22`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`

### Camera

`camera` runs on the Jetson (team, 2026-12-07): the USB camera stays wired to the board that owns the arm's other
devices, and the node and its launch do not change. `braco_web` on the Pi reads its frames, so
`/camera/image_raw/compressed` crosses the cable. Only compressed frames cross: a node that needs raw images decodes
them on its own machine.

Measured, the compressed stream uses about 7% of the 100 Mb/s cable
([network.md](../hardware/network.md#camera-over-the-cable)). Raw `rgb8` at 640×480 and 15 fps would be about
110 Mb/s, more than the cable.

## Confirmation

- Round trip on the cable, 200 B at 50 Hz: p50 3.11 ms, p99 − p50 3.00 ms, 0 lost; over the Wi-Fi p99 − p50
  is 5.07 ms (setup and full table in [Options](#options))
- RMW comparison on the cable, 2026-12-07: Fast DDS median 3.62 ms, std dev 0.78 ms, 0 lost in 36000; no other RMW
  does better by more than noise (full table in [Options](#options))
- `/joint_states` from the real arm: 18.7 Hz on the Jetson, 18.8 Hz on the Pi, so the cable loses nothing
- Follow-up, not measured yet: `/joint_states` rate on the Pi during a MoveIt goal and with the Pi's CPU under
  `stress-ng`
- Follow-up, not measured yet: unplug and replug the cable, what the arm and the nodes do, and the time until
  `/joint_states` is back on the Pi
- Camera on the Pi, 2026-12-09: no frame lost, about 7.3 Mb/s, and `/joint_states` on the Pi unchanged while it
  streams ([network.md](../hardware/network.md#camera-over-the-cable))
- Follow-up, not checked yet: a browser on a PC drives `braco_web` on the Pi over the Wi-Fi
- `braco.service` (`make boot-on`) at boot on both boards, 2026-12-16: it starts with the right date, and without
  internet time after a 60 s wait ([network.md](../hardware/network.md#boot-order))
- First MoveIt goal from the Raspberry Pi's `mission` on the real arm, 2026-12-17: `/move_to_pose` from the zero pose,
  velocity scaling 0.1, position error 3.9 mm
- Follow-up, not checked yet: `make up` on both boards in either order

## Links

- [ADR-0001](ADR-0001-ros2-in-docker-on-jetson-nano.md), [ADR-0002](ADR-0002-unique-control.md),
  [ADR-0004](ADR-0004-trajectories-through-arm-driver.md), [ADR-0005](ADR-0005-stop-latch.md)
- [network.md](../hardware/network.md), [timing-budget.md](../architecture/timing-budget.md),
  [resources.md](../architecture/resources.md)
- Revisit if: a gigabit cable is fitted (re-measure), raw camera images must cross the cable, or the camera stream
  slows `/joint_states` on the Pi
