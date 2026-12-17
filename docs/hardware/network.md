# Network: Jetson, Raspberry Pi and PC

How the three machines are connected, how their clocks agree, and how to check that ROS 2 topics cross between them.

The Jetson Nano and the Raspberry Pi 5 sit on the arm and are joined by an Ethernet cable. Each teammate's PC reaches
both of them over the school Wi-Fi. `arm_driver` and the arm's serial port stay on the Jetson; the Pi talks to the arm
only through ROS 2 topics, over the cable.

Measured on 2026-12-03: Jetson Nano (Ubuntu 20.04 host, `real` container running, arm not moving), Raspberry Pi 5
(16 GB, Debian 13), one team PC (Ubuntu 26.04), all on the school Wi-Fi; Jetson ↔ Pi cable at 100 Mb/s. The Pi's cable-only DDS profile was tested on 2026-12-04, same
setup. The boot order and the clock at boot were measured on 2026-12-16 ([Boot order](#boot-order)).

**Contents:** [Layout](#layout) · [Cable link](#cable-link) · [Time sync](#time-sync) · [Boot order](#boot-order) ·
[ROS 2 across the machines](#ros-2-across-the-machines) · [Known gaps](#known-gaps)

## Layout

```
                     school Wi-Fi (DHCP)
        ┌──────────────────────────────┬──────────────────────────────┐
        │ wlan0                        │ wlan0                        │
 ┌──────┴──────┐  eth0          eth0 ┌─┴──────────────┐        ┌──────┴──────┐
 │ Jetson Nano │──────── cable ──────│ Raspberry Pi 5 │        │  team PC    │
 │ host braco  │ JETSON_CABLE_IP     │ host BracoPi5  │        │             │
 │ arm_driver  │     PI_CABLE_IP     │ MoveIt, planned│        │ RViz, web   │
 └──────┬──────┘                     └────────────────┘        └─────────────┘
        │ /dev/ttyTHS1
      Atom (arm)
```

| Machine | Host name | User | Cable (`eth0`) | Wi-Fi (`wlan0`) | SSH port |
|---|---|---|---|---|---|
| Jetson Nano | `braco` (`braco.local`) | `er` | `JETSON_CABLE_IP`, fixed | DHCP | 4242 |
| Raspberry Pi 5 | `BracoPi5` | `bracopi` | `PI_CABLE_IP`, fixed | DHCP | 22 |
| Team PC | own | own | none | DHCP | n/a |

- The cable network `CABLE_SUBNET` has no gateway and no DNS: internet traffic on both boards goes through the Wi-Fi.
- The cable addresses are kept out of the repository for security; ask the team for them. Below,
  `JETSON_CABLE_IP` and `PI_CABLE_IP` are the two boards' cable addresses with their `/24` prefix, `CABLE_SUBNET` is
  their `/24` network, and an address without `/24` is written `JETSON_CABLE_ADDR` or `PI_CABLE_ADDR`.
- The Wi-Fi addresses can change. To reach the Pi when its Wi-Fi address is unknown, go through the Jetson and the
  cable, for example with an SSH client entry:

  ```
  Host pijet
    HostName PI_CABLE_ADDR
    User bracopi
    ProxyJump braco
  ```

## Cable link

Both boards use NetworkManager. One profile on each side, bound to `eth0`, static IPv4, IPv6 off, connected at boot:

| Board | Profile | Address |
|---|---|---|
| Jetson | `pi-link` | `JETSON_CABLE_IP` |
| Pi | `jetson-link` | `PI_CABLE_IP` |

To create them again (the Pi's `sudo` asks for the password):

```bash
# on the Jetson
sudo nmcli con add type ethernet ifname eth0 con-name pi-link \
  ipv4.method manual ipv4.addresses JETSON_CABLE_IP ipv6.method disabled connection.autoconnect yes
# on the Pi
sudo nmcli con add type ethernet ifname eth0 con-name jetson-link \
  ipv4.method manual ipv4.addresses PI_CABLE_IP ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
```

Keep only one profile per board for `eth0`. Raspberry Pi OS ships a `netplan-eth0` profile (DHCP); if it is left in
place it can take `eth0` at boot and the fixed address is gone. List with `nmcli con show`, delete with
`sudo nmcli con delete netplan-eth0`.

Check: `ping -c 100 -i 0.2 PI_CABLE_ADDR` from the Jetson.

| Path, Jetson → Pi (100 pings, 0.2 s apart) | min | mean | max | loss |
|---|---|---|---|---|
| Cable | 0.21 ms | **0.44 ms** | 2.66 ms | 0 % |
| Wi-Fi | 2.96 ms | **6.59 ms** | 10.28 ms | 0 % |

## Time sync

The Pi follows the Jetson's clock over the cable, so the time stamps of the two boards agree. chrony on both:

- **Jetson** (chrony 3.5, server): follows the internet NTP pool over the Wi-Fi and serves the cable network. Added at
  the end of `/etc/chrony/chrony.conf`:

  ```
  allow CABLE_SUBNET
  local stratum 10
  ```

  `allow` answers only the cable network. `local stratum 10` keeps serving when the internet is unreachable: the Pi then
  stays aligned with the Jetson, even if both drift from the real time.
- **Pi** (chrony 4.6, client): `/etc/chrony/sources.d/jetson.sources`:

  ```
  server JETSON_CABLE_ADDR iburst prefer minpoll 4 maxpoll 6
  ```

  The Debian pool stays in `chrony.conf` as a fallback if the cable is out. The Pi does not serve time.

  In `/etc/chrony/chrony.conf`, `makestep 1 3` is changed to:

  ```
  makestep 1 -1
  ```

  The Pi then steps its clock at any time, not only in chrony's first 3 updates. Without it, when the Jetson gets the
  right time only after the boot, the Pi would correct the difference by at most 1 s every 12 s: months or years.

Installing chrony replaces `systemd-timesyncd` on both boards.

Check on the Pi: `chronyc sources` marks `JETSON_CABLE_ADDR` with `^*` (selected); `chronyc tracking` shows the offset.

| Pi ↔ Jetson clock offset (chrony's estimate, 20 samples 30 s apart, 10 min) | typical | worst sample | RMS |
|---|---|---|---|
| Pi following the Jetson over the cable | ~10 µs | 57 µs | 11–21 µs |

Well under 1 ms. This is chrony's own estimate, not an independent measurement.

## Boot order

Neither board keeps the time while it is off: each starts with an old date until chrony corrects it. So `braco.service`
(`make boot-on`) starts the system container only after the clock is set:

1. chrony, Docker and the network start.
2. `braco.service` runs [wait-clock.sh](../../docker/systemd/wait-clock.sh), which waits until chrony is synced, with
   less than 0.1 s left to correct and a stratum below 10.
3. The container starts: `real` on the Jetson, `mission` on the Pi.

**With no time source** the wait ends after 60 s. The container starts anyway, and the journal has a warning that the
date may be wrong: `journalctl -b -u braco -p warning`.

**Why the stratum:** because of `local stratum 10` the Jetson serves its own clock when it has no internet, and also in
the seconds before its first sync. The Pi follows it and counts as synced, even to a wrong date. The Pi is then at
stratum 11; with time from the internet it is at about 4. The Pi still follows the Jetson, so the two boards agree.

Measured on 2026-12-16 on the Jetson Nano with the real arm and the Raspberry Pi 5: both boards powered off, unplugged
and powered on together, cable connected. One boot per case; seconds since each board's own boot.

| Case | Board | `braco.service` starts | Clock | Container started |
|---|---|---|---|---|
| Internet on both | Jetson | 23.7 s | right at 29.7 s (was 2.5 years behind) | 36.4 s, right date |
| | Pi | 15.6 s | right at 15.4 s (was 13 days behind) | 17.2 s, right date |
| No internet time on either | Jetson | 23.2 s | never set, warning at 83.3 s | 87.8 s, wrong date |
| | Pi | 16.2 s | the Jetson's wrong date at 19.2 s, warning at 76.3 s | 77.7 s, same wrong date |

"No internet time" was made by commenting out the `pool` lines of `chrony.conf` on both boards.

**When the internet comes back after the boot**, both clocks jump to the right date. Same day and boards, with
`braco.service` stopped and an NTP server added to the Jetson: the Pi followed the Jetson's jump 99 s later. In between,
the two dates were 2.5 years apart. The jump was not tested with the system running: stop `braco` before the internet
comes back, or restart it on both boards after.

## ROS 2 across the machines

All three use the real arm's domain, 22, with Fast DDS (`rmw_fastrtps_cpp`) and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`,
the defaults in [compose.yml](../../docker/compose.yml). No static peers: discovery is by multicast.

The Pi talks DDS **only over the cable**, through the Fast DDS profile
[fastdds-pi-cable.xml](../../docker/config/fastdds-pi-cable.xml): UDP only through `eth0` with the netmask filter on,
plus shared memory for containers on the Pi itself. The Pi then announces only its cable address and ignores the Jetson's
Wi-Fi address, so the Jetson reaches it only over the cable. A container uses the profile when
`FASTDDS_DEFAULT_PROFILES_FILE` points to the file. The Jetson and the PCs keep Fast DDS's default (every interface).

| Pair | Path |
|---|---|
| Jetson ↔ Pi | cable only |
| PC ↔ Jetson | Wi-Fi |
| PC ↔ Pi | **none**: the PCs are not on the cable, and the Pi does not use the Wi-Fi for DDS |

Without the profile, Fast DDS announces every interface, and the Jetson and the Pi sent each other everything twice:
captured on the Jetson for 40 s on 2026-12-03 (Pi talking, Jetson listening), 2759 UDP packets came from the Pi's cable
address and 2755 from its Wi-Fi address.

### Check

[talker-listener.sh](../../docker/tests/talker-listener.sh): the C++ talker on one machine, the checked Python listener
on the other.

- PC, Jetson and Pi: `make net-talk` on one, `make net-listen` on the other. On the Pi, `dev` uses the cable-only
  profile (`docker/compose/rasp.yml`). Jetson talking, Pi listening, 2026-12-10 (Jetson's `real` running, arm not
  moving): PASS, 5 messages in sequence, the first after 1.9 s.
- Before the Pi had its own image, the test below was run from the Jetson stage built by hand on the Pi (it has the
  demo nodes and runs on arm64), from a copy of the `docker/` folder in `~/braco-test`:

  ```bash
  docker build --target jetson -t braco-test/jetson:lyrical docker     # 9 min 32 s on the Pi 5, 2026-12-03
  docker run --rm --network host --ipc host --init \
    -e ROS_DOMAIN_ID=22 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    -e FASTDDS_DEFAULT_PROFILES_FILE=/opt/seame/config/fastdds-pi-cable.xml \
    -e SEAME_ROLE=pi-test \
    -v ~/braco-test/docker/tests:/opt/seame/tests:ro -v ~/braco-test/docker/config:/opt/seame/config:ro \
    braco-test/jetson:lyrical bash /opt/seame/tests/talker-listener.sh listener    # or: talker
  ```

To see which path the traffic takes, capture on the Jetson while the test runs (its `sudo` needs no password):
`sudo tcpdump -i any -nn -q udp and \( host PI_CABLE_ADDR or host PI_WIFI_ADDR \)`.

Results with the cable-only profile on the Pi (2026-12-04; Jetson's `real` container running, arm not moving):

| Talker → listener | Result | First message after | Packets seen on the Jetson (≈45 s capture) |
|---|---|---|---|
| Pi → Jetson (20 messages) | PASS, no gaps | 4.4 s | all on the cable; none from or to the Pi's Wi-Fi address |
| Jetson → Pi (20 messages) | PASS, no gaps | 2.1 s | all on the cable; none from or to the Pi's Wi-Fi address |
| Jetson → PC (10 messages) | PASS, no gaps | 1.7 s | n/a (Wi-Fi, unchanged) |
| PC → Pi (5 messages, 25 s) | FAIL, as expected | none | n/a |
| Pi → PC (5 messages, 25 s) | FAIL, as expected | none | n/a |

Before the profile (2026-12-03, every machine on the default), all six directions between the three machines passed.
"First message after" includes DDS discovery, so it varies from run to run.

### Camera over the cable

`/camera/image_raw/compressed` crosses the cable to the Pi. Measured 2026-12-09: Jetson Nano with the `real` container
running and the arm idle; Pi 5 in the test image above with the cable profile, idle; cable at 100 Mb/s; camera asked
for 640×480 MJPG at 15 fps, looking at the lit lab. One subscriber on each board at the same time, 60 s per run,
3 runs; `/joint_states` without a camera subscriber on the Pi as the baseline.

| | Jetson | Pi |
|---|---|---|
| Frames per 60 s | 791–795 | 790–796 |
| Frame gap p50 / max | 79.9 / 84.3 ms | 80.0 / 101.7 ms |
| Frame size (mean) | 68–69 kB | 68–69 kB |
| Bandwidth | 7.2–7.4 Mb/s | 7.3 Mb/s |
| `/joint_states` | 19.0 Hz | 19.0–19.1 Hz (18.96 Hz without the camera) |

- No frame lost on the cable, and the stream does not slow `/joint_states` on the Pi.
- The camera uses about 7% of the cable. Each subscribing process on the Pi gets its own copy.
- The camera gives about 13 fps of the 15 asked, on the Jetson too: the camera's limit, not the cable's.

## Known gaps

- **Only the Jetson without internet at boot: the two dates differ.** The Pi takes the time from the internet and
  rejects the Jetson's (`^x` in `chronyc sources`). Seen on 2026-12-16, 2.5 years apart. The warning is in the Jetson's
  journal only. No arm motion was tried in this state.
- **No DDS between a PC and the Pi.** Nothing on the Pi needs it today. When nodes on the Pi (MoveIt) must be seen from a
  PC (RViz), one of these is needed: a switch that puts the PC on the cable, or the Jetson routing between the Wi-Fi
  and the cable (IP forwarding, a firewall rule, and a route on each PC). Not decided yet: the options are compared in
  [ADR-0007](../decisions/ADR-0007-jetson-raspberry-pi-link.md#pc--pi).
- **The cable runs at 100 Mb/s.** The Jetson advertises 1000baseT/Full and the Pi 5 has gigabit Ethernet, so the cable
  is the likely limit (only two pairs wired, or a damaged pair). Enough for `/joint_states`, trajectories and the
  camera ([Camera over the cable](#camera-over-the-cable)); to check with another cable.
