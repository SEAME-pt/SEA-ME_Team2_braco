---
status: accepted
date: 2026-10-21
deciders: all
---

# An overheating servo puts the arm to rest by itself

## Context

`temperature_monitor` reads the six servo temperatures (`/arm/servo_temperatures`, every 2 s). It shows them on the LCD and publishes `/diagnostics`: warm from 55 °C, hot from 65 °C, just below the servos' own protection (~70 °C). A hot servo only showed a warning, so clients could keep loading it until its protection dropped the joint. `arm_driver` already has a rest mode (`/arm/set_read_only`) that refuses motion but keeps publishing temperatures.

**Question:** who decides that a hot arm must rest, and how does it come back?

## Drivers

- Stop a hot servo before its own protection drops a joint
- Nobody needs to be watching
- Resuming is a person's decision, and is not overruled
- A temperature hovering at the limit must not trigger again on every crossing
- One corrupted reading must not move the arm: the reply to `GET_SERVO_TEMPS` has no checksum
- Keep `arm_driver` simple

## Options

| Option | Pros | Cons |
|---|---|---|
| **`temperature_monitor` parks the arm, once per hot episode** | Levels already computed there; driver stays simple; a person can resume | A safety action depends on a second node |
| `arm_driver` rests by itself | No other node needed | Temperature policy in the serial loop; duplicates the monitor |
| Only warn | No change | The arm works until a joint drops |

## Decision

**`temperature_monitor` parks the arm, once per hot episode**, because it already computes the level and the driver already has rest mode.

- **Plausible readings only:** `arm_driver` publishes a reading as `valid: false` unless every joint is 1–99 °C (`TEMP_PLAUSIBLE_MIN_C` / `TEMP_PLAUSIBLE_MAX_C`; 0 is a servo that did not answer), and logs its raw bytes. Such a reply does not mark the serial link as lost.
- **Trigger:** hot is confirmed per joint: two plausible readings in a row ≥ 65 °C (`TEMP_HOT_C`) on the same joint (`AutoRest::CONFIRM_READINGS`, about 2 s). An invalid reading in between starts the count again. The first confirmed hot joint starts an episode and acts **once**. The episode ends when every joint is < 60 °C (`AutoRest::REARM_BELOW_C`). The 5 °C hysteresis stops jitter around the limit from re-parking the arm.
- **Unconfirmed spike:** shown with its real value at the warm level (LCD, `/diagnostics`), and logged as discarded when the next reading does not confirm it.
- **Action:** runs `park` (fold, release the joints, rest mode on). The joints must be released, because a servo that keeps holding its pose does not cool down. Falls back to `/arm/set_read_only true` if `park` fails. Retries on the next hot reading if the request fails.
- **During a STOP latch** ([ADR-0005](ADR-0005-stop-latch.md)): `arm_driver` refuses the park and `release_servos`, so only rest mode is entered and the joints stay powered. A person runs `make resume`, then `make park`.
- **Shown:** log (joint and temperature), LCD `REST: SERVO HOT`, the page shows "resting".
- **Resume:** never automatic. `make resume` or *Wake up* on the page. Allowed during the episode (to park a hot arm on purpose).
- **Parameters** (`braco_bringup/config/braco.yaml`): `auto_rest_on_hot`, `park_on_hot`, `park_command`.
- One definition of "hot" (`mycobot.hpp`). The page reads it from `/diagnostics`.

Implemented in `AutoRest` ([auto_rest.hpp](../../ros2_ws/src/braco_driver/include/braco_driver/auto_rest.hpp), no ROS).

## Consequences

- ✅ A hot servo stops being loaded with nobody watching
- ✅ Temperatures keep being published in rest mode, so cooling is visible
- ✅ The released servos actually cool
- ✅ The person decides when to resume
- ✅ One wrong byte in a temperature reply neither parks the arm nor shows HOT
- ❌ A really hot servo parks one reading later (about 2 s)
- ❌ A wrong byte that still reads 65–99 °C twice in a row on the same joint would park the arm (the arm then only rests: safe, but an interruption)
- ❌ A move in progress is replaced by the park move (the hot servo moves once more)
- ❌ During a STOP latch a hot servo keeps holding its pose and does not cool until a person releases the STOP and parks
- ❌ Depends on `temperature_monitor` running (respawned by the launch). The servos' own protection stays the last line

## Confirmation

- `braco_driver/test/test_control.cpp`: once per episode, 64/65 °C jitter is one episode, new episode only below 60 °C, retry after failure; an isolated spike is only warm, spike → normal → spike never confirms, confirmation is per joint, an invalid reading restarts it
- `braco_driver/test/test_temperature_monitor.cpp`: a spike neither rests nor reports HOT, a sustained hot reading does; `test_arm_driver.cpp`: an implausible reading is published invalid and the link stays up; `mycobot_cpp/test/test_serial.cpp`: 6- and 12-byte replies outside 1–99 °C or with 0 are implausible
- Bench (`make bench`, step 6): simulated hot servo → arm parks, joints released, rest on, LCD warns; `make resume` → motion accepted
- Bench with the hot confirmation, 2026-12-07, myCobot 280 Jetson Nano: 29 pass, 0 fail, 1 skip (step 3, release inside the hold: the CLI took 11.8 s). Step 6 (66 °C on J4 at 10 readings/s): the second reading, 0.1 s after the first, confirmed hot; the arm parked, released the joints and rested. While the fake ran, each real reading (about 48 °C) ended the episode, so the arm parked 4 times. The LCD was not connected.
- Serial capture, 2026-12-04 18:38–19:38 UTC, same arm, idle, with `scripts/timing/serial_capture.py` between `arm_driver` and `/dev/ttyTHS1`: 1787 temperature replies, all well-formed and in range. 9 single-reading spikes of +3 to +9 °C (6 on J1) came inside intact frames, so the wrong value comes from the Atom, not from the Jetson's serial link. The same line carries the servo bus (532,336 status packets): 0.2 % of J1's and 27 % of J6's have a valid checksum, the other servos ≥ 99 %. Two J1 spikes (49 and 50 °C) appear on the bus at the same moment in packets with a bad checksum.

## Links

- History: hysteresis added after review (2026-10-23); STOP-latch exception added with [ADR-0005](ADR-0005-stop-latch.md) (2026-11-13); plausible range and per-joint confirmation added after a single corrupted reading could park the arm (2026-12-04)
- [ADR-0002](ADR-0002-unique-control.md), [overheating guide](../guides/overheating.md), [safety.md](../guides/safety.md)
