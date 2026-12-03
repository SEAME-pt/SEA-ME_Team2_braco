# Network: Jetson, Raspberry Pi and PC

How the three machines are connected, how their clocks agree, and how to check that ROS 2 topics cross between them.

The Jetson Nano and the Raspberry Pi 5 sit on the arm and are joined by an Ethernet cable. Each teammate's PC reaches
both of them over the school Wi-Fi. `arm_driver` and the arm's serial port stay on the Jetson; the Pi talks to the arm
only through ROS 2 topics.

Measured on 2026-12-03: Jetson Nano (Ubuntu 20.04 host, `real` container running, arm not moving), Raspberry Pi 5
(16 GB, Debian 13), one team PC (Ubuntu 26.04), all on the school Wi-Fi; Jetson ↔ Pi cable at 100 Mb/s.

**Contents:** [Layout](#layout) · [Cable link](#cable-link) · [Time sync](#time-sync) ·
[ROS 2 across the machines](#ros-2-across-the-machines) · [Which interface DDS uses](#which-interface-dds-uses) ·
[Known gaps](#known-gaps)

## Layout

```
                     school Wi-Fi 10.20.0.0/16 (DHCP, gateway and DNS 10.20.0.1)
        ┌──────────────────────────────┬──────────────────────────────┐
        │ wlan0                        │ wlan0                        │
 ┌──────┴──────┐  eth0          eth0 ┌─┴──────────────┐        ┌──────┴──────┐
 │ Jetson Nano │──────── cable ──────│ Raspberry Pi 5 │        │  team PC    │
 │ host braco  │ 192.168.50.1/24     │ host BracoPi5  │        │             │
 │ arm_driver  │     192.168.50.2/24 │ MoveIt, planned│        │ RViz, web   │
 └──────┬──────┘                     └────────────────┘        └─────────────┘
        │ /dev/ttyTHS1
      Atom (arm)
```

| Machine | Host name | User | Cable (`eth0`) | Wi-Fi (`wlan0`) | SSH port |
|---|---|---|---|---|---|
| Jetson Nano | `braco` (`braco.local`) | `er` | `192.168.50.1/24`, fixed | DHCP | 4242 |
| Raspberry Pi 5 | `BracoPi5` | `bracopi` | `192.168.50.2/24`, fixed | DHCP | 22 |
| Team PC | own | own | none | DHCP | n/a |

- The cable network `192.168.50.0/24` has no gateway and no DNS: internet traffic on both boards goes through the Wi-Fi.
- The Wi-Fi addresses can change. To reach the Pi when its Wi-Fi address is unknown, go through the Jetson and the
  cable, for example with an SSH client entry:

  ```
  Host pijet
    HostName 192.168.50.2
    User bracopi
    ProxyJump braco
  ```

## Cable link

Both boards use NetworkManager. One profile on each side, bound to `eth0`, static IPv4, IPv6 off, connected at boot:

| Board | Profile | Address |
|---|---|---|
| Jetson | `pi-link` | `192.168.50.1/24` |
| Pi | `jetson-link` | `192.168.50.2/24` |

To create them again (the Pi's `sudo` asks for the password):

```bash
# on the Jetson
sudo nmcli con add type ethernet ifname eth0 con-name pi-link \
  ipv4.method manual ipv4.addresses 192.168.50.1/24 ipv6.method disabled connection.autoconnect yes
# on the Pi
sudo nmcli con add type ethernet ifname eth0 con-name jetson-link \
  ipv4.method manual ipv4.addresses 192.168.50.2/24 ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
```

Keep only one profile per board for `eth0`. Raspberry Pi OS ships a `netplan-eth0` profile (DHCP); if it is left in
place it can take `eth0` at boot and the fixed address is gone. List with `nmcli con show`, delete with
`sudo nmcli con delete netplan-eth0`.

Check: `ping -c 100 -i 0.2 192.168.50.2` from the Jetson.

| Path, Jetson → Pi (100 pings, 0.2 s apart) | min | mean | max | loss |
|---|---|---|---|---|
| Cable | 0.21 ms | **0.44 ms** | 2.66 ms | 0 % |
| Wi-Fi | 2.96 ms | **6.59 ms** | 10.28 ms | 0 % |

## Time sync

The Pi follows the Jetson's clock over the cable, so the time stamps of the two boards agree. chrony on both:

- **Jetson** (chrony 3.5, server): follows the internet NTP pool over the Wi-Fi and serves the cable network. Added at
  the end of `/etc/chrony/chrony.conf`:

  ```
  allow 192.168.50.0/24
  local stratum 10
  ```

  `allow` answers only the cable network. `local stratum 10` keeps serving when the internet is unreachable: the Pi then
  stays aligned with the Jetson, even if both drift from the real time.
- **Pi** (chrony 4.6, client): `/etc/chrony/sources.d/jetson.sources`:

  ```
  server 192.168.50.1 iburst prefer minpoll 4 maxpoll 6
  ```

  The Debian pool stays in `chrony.conf` as a fallback if the cable is out. The Pi does not serve time.

Installing chrony replaces `systemd-timesyncd` on both boards.

Check on the Pi: `chronyc sources` marks `192.168.50.1` with `^*` (selected); `chronyc tracking` shows the offset.

| Pi ↔ Jetson clock offset (chrony's estimate, 20 samples 30 s apart, 10 min) | typical | worst sample | RMS |
|---|---|---|---|
| Pi following the Jetson over the cable | ~10 µs | 57 µs | 11–21 µs |

Well under 1 ms. This is chrony's own estimate, not an independent measurement.

## ROS 2 across the machines

All three use the real arm's domain, 22, with Fast DDS (`rmw_fastrtps_cpp`) and `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`,
the defaults in [compose.yml](../../docker/compose.yml). No static peers: discovery is by multicast on both networks.

Test with [talker-listener.sh](../../docker/tests/talker-listener.sh): the C++ talker on one machine, the checked
Python listener on the other.

- PC and Jetson: `make net-talk` on one, `make net-listen` on the other.
- Pi: it has no image of its own in the repo yet. Built by hand from the Jetson stage, which has the demo nodes and
  runs on arm64, from a copy of the `docker/` folder in `~/braco-test`:

  ```bash
  docker build --target jetson -t braco-test/jetson:lyrical docker     # 9 min 32 s on the Pi 5, 2026-12-03
  docker run --rm --network host --ipc host --init \
    -e ROS_DOMAIN_ID=22 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
    -e SEAME_ROLE=pi-test -v ~/braco-test/docker/tests:/opt/seame/tests:ro \
    braco-test/jetson:lyrical bash /opt/seame/tests/talker-listener.sh listener    # or: talker
  ```

| Talker → listener (10 messages each) | Result | First message after |
|---|---|---|
| Jetson → Pi | PASS, no gaps | 1.9 s |
| Pi → Jetson | PASS, no gaps | 3.9 s |
| PC → Pi | PASS, no gaps | 1.5 s |
| Pi → PC | PASS, no gaps | 1.3 s |
| PC → Jetson | PASS, no gaps | 5.0 s |
| Jetson → PC | PASS, no gaps | 1.3 s |

"First message after" includes DDS discovery, so it varies from run to run.

## Which interface DDS uses

**Both.** Fast DDS announces every interface of a board, so the Jetson and the Pi send each other the same traffic over
the cable and over the Wi-Fi. Captured on the Jetson for 40 s, Pi talking, Jetson listening: 2759 UDP packets came from
the Pi's cable address and 2755 from its Wi-Fi address.

The messages arrive, but the school Wi-Fi is in the path between two boards that are 0.5 m apart. Restricting DDS to
`eth0` on the boards would cut off the PCs, which reach them only over the Wi-Fi. The choice (a switch that puts the
PC on the cable, a discovery server, static peers, or another RMW) is open and belongs to the decision on how the
Jetson and the Pi talk, which is not written yet.

## Known gaps

- **The cable runs at 100 Mb/s.** The Jetson advertises 1000baseT/Full and the Pi 5 has gigabit Ethernet, so the cable
  is the likely limit (only two pairs wired, or a damaged pair). Enough for `/joint_states` and trajectories; to check
  with another cable before camera images cross the link.
- DDS is not restricted to the cable yet (see [Which interface DDS uses](#which-interface-dds-uses)).
- The Pi has no image or compose profile in the repo yet; the test image above is built by hand.
