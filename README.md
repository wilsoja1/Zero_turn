
# FasTrak Robot Driver Alpha

Removable ROS 2 "robot driver" for a Hustler FasTrak 60" zero-turn mower.

**Target mower:** Hustler FasTrak model 938720, dual Hydro-Gear ZT-3100 drives.

The alpha deliberately leaves the mower's hydraulic system and buried transmission linkages alone. Two seat-mounted servo/linkage assemblies operate the steering bars near the same points a human operator would hold them.

## Status

**ALPHA / BENCH ONLY.** The software starts disarmed. The default configuration limits rolling tests to very low speed. The PTO/blades are out of scope for this alpha.

Do not use this code for unattended mowing. Before any powered rolling test, independently verify the OEM interlocks, a physical E-stop, neutral-return behavior, and an engine/PTO shutdown path.

## Architecture

![The FasTrak alpha stack, from the mower up to the autonomy planner](docs/stack.svg)

<sub>Source: [`docs/stack.svg`](docs/stack.svg) — edit the SVG directly.</sub>

MowgliNext's autonomy stack can remain the high-level planner. This repo owns only the FasTrak-specific drive-by-wire boundary.

## Alpha hardware

See [`docs/BOM.md`](docs/BOM.md).

The current steering choice is the goBILDA 2000 Series 25-2 Torque servo. Although the servo itself has much more torque than the steering bars require, a long 4–5 inch crank arm turns that into only a few pounds of push/pull at the hand position while preserving fast motion.

## Software layout

```text
ros2_ws/src/fastrak_control/
    fastrak_control/
        driver_node.py       ROS 2 -> serial bridge
        mixer.py             differential-drive kinematics
        protocol.py          fixed binary packet + CRC16
    config/fastrak.yaml
    launch/fastrak_driver.launch.py
    test/

firmware/
    platformio.ini
    include/config.h         pins, endpoints, calibration, limits
    include/protocol.h       wire format (mirrors protocol.py)
    include/control.h        arming/watchdog/slew state machine
    src/control.cpp          ... its implementation, no Arduino deps
    src/main.cpp             I/O only: serial, servos, pins, IWDG
    test/                    native unit tests, no board required

tools/
    protocol_smoke_test.py
```

## Host setup

Ubuntu + ROS 2 Kilted:

```bash
sudo apt install python3-serial
cd ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

Tests run without a mower or a board attached:

```bash
# From the repository root; first setup requires internet access.
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
export PLATFORMIO_CORE_DIR="$PWD/.venv/platformio-core"

(cd ros2_ws/src/fastrak_control && python -m pytest)  # host: mixer + protocol
pio test -d firmware -e native                       # firmware control logic
pio run -d firmware -e nucleo_g474re                  # compile only; does not flash
```

The driver integration tests run when ROS 2 is available and otherwise skip.
They use a real ROS node and pyserial with a pseudo-terminal peer, including
the arm service and velocity topic. They cover refusing to arm before MCU
telemetry arrives and rejecting NaN velocity input. See [testing notes](docs/TESTING.md)
for the isolated ROS environment, rerun commands, and outstanding findings.
No automated test here validates physical servo motion or mower stopping.

## Bench bring-up — engine OFF

1. Leave both pushrods disconnected from the mower handles.
2. Wire servos to the dedicated 7.5 V supply, never the Nucleo 5 V rail.
3. Wire the E-stop loop as normally closed. Opening the loop must report E-stop.
4. Flash the Nucleo firmware.
5. Launch:

```bash
ros2 launch fastrak_control fastrak_driver.launch.py
```

6. Arm with zero command:

```bash
ros2 service call /fastrak/arm std_srvs/srv/SetBool "{data: true}"
```

7. Send a tiny command:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

Watch the bridge state while you do it:

```bash
ros2 topic echo /fastrak/status
```

8. Confirm both servo directions and endpoints **before attaching either pushrod**.
9. Connect one side only and validate geometry with the engine off.
10. Only after neutral and E-stop tests pass should both sides be connected.

## Safety behavior

The alpha has several independent software/MCU brakes:

- Host starts **disarmed**.
- `/cmd_vel` older than `cmd_timeout_s` becomes zero.
- Serial loss stops host output and resets the arming state.
- Loss of MCU telemetry for `telemetry_timeout_s` also disarms the host, so the
  supervision runs both ways rather than host-to-MCU only.
- Firmware rejects frames with a bad CRC.
- Firmware watchdog neutralizes both servos after 250 ms without a valid frame.
- An independent MCU watchdog (IWDG) resets the board within 100 ms if the
  firmware itself hangs — otherwise the servo timer would keep emitting the
  last commanded pulse width.
- Firmware E-stop input is normally closed; an open wire is treated as E-stop.
- After a watchdog/E-stop event, the firmware is disarmed.
- Re-arming requires an explicit arm flag **while both commands are zero**.
- The armed drive command is slew limited in firmware, so an arm-then-go
  sequence ramps instead of lurching. Fault paths bypass the ramp.
- `attach()` bounds clamp servo pulses to the calibrated mechanical envelope.

These are not substitutes for a hardwired mower shutdown path.

## MowgliNext integration

The seam is intentionally simple: MowgliNext/Nav2 produces `geometry_msgs/Twist`; this package consumes `/cmd_vel` and reports bridge state on `/fastrak/status` as `diagnostic_msgs/DiagnosticArray`, so an E-stop or link loss is machine-readable rather than only human-readable.

Topic and service names are relative, so the whole bridge can be pushed into a namespace without editing the node.

For alpha testing, run **one** hardware command bridge. Do not let MowgliNext's stock motor bridge and this bridge both control hardware.

The first integration milestone is:
1. simulation,
2. bench servos,
3. engine-off linked handles,
4. wheels-off-ground / restrained validation,
5. very-low-speed rolling test,
6. wheel feedback + calibration,
7. RTK/Nav2.

PTO control comes later.

## License

MIT for the original code in this repository. MowgliNext is a separate project and retains its own license.
