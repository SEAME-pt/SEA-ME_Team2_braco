# Raspberry Pi on the arm

The Raspberry Pi 5 that sits on the arm next to the Jetson Nano: the board, where it is mounted, how it is powered and
what is plugged into it.

What it runs (MoveIt 2, `braco_mission`, the web page) is in [architecture.md](../architecture/architecture.md); its
memory and CPU in [resources.md](../architecture/resources.md); the cable to the Jetson, its addresses and time sync in
[network.md](network.md).

**Contents:** [Board](#board) · [Mounting](#mounting) · [Power](#power) · [Cooling](#cooling) · [Cabling](#cabling) ·
[Check](#check) · [Known gaps](#known-gaps)

## Board

| | |
|---|---|
| Board | Raspberry Pi 5 Model B Rev 1.1 |
| CPU / RAM | 4 cores (Cortex-A76), 16 GB |
| Storage | microSD card, 117 GB usable on `/` |
| System | Raspberry Pi OS with desktop, Debian 13 (trixie) |
| Header (GPIO) | Not used: I2C and SPI on the header are off |
| USB, camera, HDMI | Nothing plugged in |

Checked on 2026-12-14 with `cat /proc/device-tree/model`, `free -m`, `df -h /` and `lsusb`.

## Mounting

The board sits in a 3D-printed case made to fit the Raspberry Pi 5. That case replaced the old support case.

Photos: not added yet.

## Power

The Raspberry Pi 5 asks for **5 V / 5 A (27 W) over USB-C with USB Power Delivery**. With a supply that does not offer
5 A, the firmware limits the four USB ports to 600 mA in total; braco uses no USB device on the board, so that limit
does not matter here. When the 5 V input sags, the board reports under-voltage and can lower its CPU clock.

Since 2026-12-14 the board runs from the official Raspberry Pi 27 W USB-C power supply (5.1 V / 5 A), plugged into the
wall, on its own: it does not share the arm's supply. Before that it ran from a supply that offered 900 mA.

### Measured

All on 2026-12-14, on the board itself, arm not moving, nothing on the USB ports.

| What | Old supply (up since 2026-12-02, `mission` and `dev` running, idle) | 5 A supply (booted 12:18, no container running) | Command |
|---|---|---|---|
| Current the supply offered at boot | **900 mA** | **5000 mA** | `od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current` |
| USB current limit lifted | No (`0`) | Yes (`1`) | `od -An -tu4 --endian=big /proc/device-tree/chosen/power/usb_max_current_enable` |
| 5 V input, idle | 4.99 V | 5.08 V | `vcgencmd pmic_read_adc` (`EXT5V_V`) |
| 5 V input, 4 cores at 100 % for 60 s | not measured | **5.07–5.09 V** | same, every 5 s |
| Under-voltage events in the kernel log | **3 on 2026-12-10, 12 on 2026-12-11** | none, also after the 60 s load | `journalctl -k -b \| grep "Undervoltage detected"` |
| Flags since boot | `0xf0000`: under-voltage, clock capped, throttled and soft temperature limit had happened | `0x0` before the load; `0xe0008` after it (temperature only, see [Cooling](#cooling)) | `vcgencmd get_throttled` |

The old supply was not enough under load: idle the 5 V input held, but it sagged on 2026-12-10 and 2026-12-11, the
days the Raspberry Pi planned for the real arm (the measurements in [resources.md](../architecture/resources.md) and
the Sprint 4 demo). The flags do not say when the clock was capped, so the planning load measured on 2026-12-10 may
include slowed periods. With the 5 A supply the input stays above 5.06 V with every core busy.

The board's rails do not include the input current, so the total current it draws is not measured yet.

## Cooling

No fan and no heatsink are fitted: the board shows no fan device (`pwmfan`) and no cooling device.

Measured on 2026-12-14, 5 A supply, no container running, arm not moving: the 4 cores at 100 % for 60 s (one busy
shell loop per core), temperature, clock and flags read every 5 s.

| Time | SoC temperature | CPU clock | Flags now |
|---|---|---|---|
| 0 s | 49.4 °C | 2.4 GHz | none |
| 25 s | 78.5 °C | 2.4 GHz | none |
| 35 s | 81.8 °C | 2.31 GHz | soft temperature limit |
| 55 s | 84.5 °C | 2.15 GHz | throttled, soft temperature limit |

Without a fan the board passes the 80 °C soft limit after about 30 s of full load and lowers its clock. `move_group`
plans on one core for at most its 5 s planning time ([resources.md](../architecture/resources.md)), so one plan stays
far from it; many plans in a row, or a planning run at the same time as a build, can reach it. The Raspberry Pi 5
Active Cooler fits the board's fan header and is the usual fix.

## Cabling

| Cable | From → to | Notes |
|---|---|---|
| Ethernet | Raspberry Pi `eth0` → Jetson `eth0` | 100 Mb/s; addresses and checks in [network.md](network.md#cable-link) |
| Power | Supply → Raspberry Pi USB-C | See [Power](#power) |

Nothing else is wired: the arm's serial port, the camera and the joystick are on the Jetson.

## Check

On the Raspberry Pi (`ssh` details in [network.md](network.md#layout)), the commands behind the
[Measured](#measured) and [Cooling](#cooling) tables:

```bash
vcgencmd get_throttled          # 0x0: no under-voltage or throttling since boot
od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current   # 5000 with a 5 A supply
journalctl -k -b | grep -i undervoltage                               # empty: never under-voltage since boot
vcgencmd measure_temp           # under 80 C, or the clock is lowered
```

## Known gaps

- Photos of the case, the mounting and the cables: not added yet.
- No cooling: the board throttles after about 30 s of full load (see [Cooling](#cooling)); no cooler planned yet.
- Total input current under planning load: not measured yet (needs a USB-C power meter).
