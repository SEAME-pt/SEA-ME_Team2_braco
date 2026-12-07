# Decisions

Architecture Decision Records (ADRs). Each one covers a single decision: its context, the options considered and the outcome.

| ADR | Decision |
|---|---|
| [ADR-0001](ADR-0001-ros2-in-docker-on-jetson-nano.md) | Run ROS 2 in Docker on the Jetson Nano |
| [ADR-0002](ADR-0002-unique-control.md) | One control owner for the arm, decided by `arm_driver` |
| [ADR-0003](ADR-0003-rest-per-temp.md) | An overheating servo puts the arm to rest by itself |
| [ADR-0004](ADR-0004-trajectories-through-arm-driver.md) | MoveIt trajectories reach the real arm through `arm_driver` |
| [ADR-0005](ADR-0005-stop-latch.md) | A STOP latches in `arm_driver` until a person releases it |
| [ADR-0006](ADR-0006-servo-speed-from-planned-velocity.md) | The servo speed on the real arm comes from the planned velocity |
| [ADR-0007](ADR-0007-jetson-raspberry-pi-link.md) | The Jetson and the Raspberry Pi talk Fast DDS over the cable, with the Pi limited to the cable |

New ADR: copy [ADR-TEMPLATE.md](ADR-TEMPLATE.md), use the next number, `ADR-NNNN-short-title.md`.
