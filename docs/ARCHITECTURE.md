
# Architecture

## Control ownership

The laptop decides **where the mower should go**.

The MCU decides **whether it is allowed to move and what pulse each steering servo receives**.

A future hardwired safety relay decides **whether the engine/PTO are allowed to remain energized**.

## ROS boundary

`/cmd_vel` is the only high-level motion input.

```text
linear.x, angular.z
        |
        v
differential kinematics
        |
        +--> left wheel target  [-1, +1]
        +--> right wheel target [-1, +1]
        |
        v
serial command packet
```

## Firmware boundary

The Nucleo receives a fixed-size CRC-protected packet.

It will only drive away from neutral when:
- physical E-stop input is healthy,
- a valid packet was received recently,
- the packet is armed,
- the MCU previously completed the neutral arming handshake.

Motion away from neutral is slew limited; every path back to neutral is
immediate. The decision logic lives in `firmware/src/control.cpp` with no
Arduino dependencies, so it is unit tested on the host rather than only on the
mower: `main.cpp` owns the serial port, the servos and the clock, and owns no
decisions.

An independent MCU watchdog (IWDG) covers the firmware itself. Servo pulses come
from a hardware timer, so a hang would otherwise hold the last commanded pulse
width rather than releasing it.

## Why not control the ZT-3100 directly?

The alpha intentionally attaches at the operator hand position so the entire robot-driver assembly is:
- visible,
- removable,
- serviceable,
- mechanically reversible,
- independent of the buried hydro linkage.

The mechanical penalty (more travel) is acceptable because steering force at the bars is extremely low.
