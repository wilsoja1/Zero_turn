# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Drive-by-wire alpha for a Hustler FasTrak 60" zero-turn mower. A ROS 2 node on a laptop converts
`/cmd_vel` into normalized wheel commands, ships them over USB serial to a NUCLEO-G474RE, and the
firmware drives two servos that push/pull the OEM steering bars at the operator hand position.

**ALPHA / BENCH ONLY.** The system starts disarmed, config values are deliberately slow, and the
PTO/blades are out of scope. Read `docs/SAFETY.md` before changing anything in the arm/watchdog/
E-stop paths.

## Commands

ROS 2 package (Ubuntu + ROS 2 Kilted):

```bash
cd ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
ros2 launch fastrak_control fastrak_driver.launch.py
```

Unit tests — the tests import `fastrak_control` from the source tree, so run pytest **from the
package directory**, not from the repo root or `ros2_ws`:

```bash
pip install -r requirements-dev.txt        # pytest, pyserial
cd ros2_ws/src/fastrak_control
python3 -m pytest                          # all
python3 -m pytest test/test_mixer.py::test_spin   # one test
```

Firmware (PlatformIO, `nucleo_g474re` env):

```bash
cd firmware
pio run                 # build
pio run -t upload       # flash
pio device monitor      # note: USB CDC is disabled; this is the ST-LINK VCP
```

Serial bench test without ROS (defaults to neutral; sends the neutral arming handshake first,
then neutralizes and disarms on Ctrl-C):

```bash
python3 tools/protocol_smoke_test.py --port /dev/ttyACM0 --left 0 --right 0
```

Runtime control:

```bash
ros2 service call /fastrak/arm std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /fastrak/status
```

## Architecture

Responsibility split, and the reason the code is shaped this way: **the host decides where the
mower should go; the MCU decides whether it is allowed to move at all.** Never move a safety
decision from the firmware up into the ROS node.

```
/cmd_vel -> driver_node.py -> mixer.py -> protocol.py -> serial -> firmware/src/main.cpp -> servos
                                                       <- telemetry frames <-
```

### The wire protocol is duplicated by hand

`ros2_ws/src/fastrak_control/fastrak_control/protocol.py` and `firmware/include/protocol.h` are
two independent implementations of the same 14-byte little-endian frame
(`magic "FT"`, version, type, u16 seq, i16 left, i16 right, u8 flags, u8 aux, u16 crc) with
CRC-16/CCITT-FALSE over the first 12 bytes. **Any protocol change must be made in both files**, plus
`_BODY`/`_FRAME` struct formats on the Python side and the `static_assert(sizeof(Frame) == 14)` on
the C++ side. `test/test_protocol.py` only covers the Python half.

Frame types: `TYPE_DRIVE 0x01` host→MCU, `TYPE_TELEMETRY 0x81` MCU→host (every 100 ms). Command
flag `FLAG_ARM 0x01`; telemetry status bits `STATUS_ARMED/ESTOP/WATCHDOG` reuse the `flags` byte,
and `aux` carries the MCU watchdog trip count.

### Units change at each layer

- `/cmd_vel`: m/s and rad/s, clamped in `driver_node._on_twist` to `max_linear_mps` / `max_angular_rps`.
- `mixer.mix_twist`: differential kinematics, saturates while **preserving the left/right ratio**,
  then normalizes by `max_wheel_mps` into integer ±1000.
- Firmware `command_to_us`: maps ±1000 onto per-side `REVERSE/NEUTRAL/FORWARD` microseconds in
  `firmware/include/config.h`. The right side is intentionally mirrored (forward < neutral).

### Arming is a two-party state machine

Split across `driver_node.py` and `main.cpp`; changing one side alone breaks it.

- Host boots disarmed. `/fastrak/arm` sets `_arm_requested` and starts a 0.75 s neutral handshake
  window during which commands are forced to zero.
- Every tick (`command_rate_hz`, 20 Hz) the host sends a frame; it only sends non-zero wheel values
  when armed, past the handshake window, and the last `/cmd_vel` is newer than `cmd_timeout_s`.
- The MCU latches `armed` only on an ARM frame with `left == right == 0`, and only when the E-stop
  input is healthy. Any of: no ARM flag, unhealthy E-stop, or 250 ms without a valid frame →
  `disarm()` + neutral pulses.
- Telemetry `STATUS_ARMED` dropping clears the host's arm request, so a firmware disarm propagates
  up and re-arming requires an explicit new service call.
- Serial open/close resets `_arm_requested` and `_mcu_armed` — arming never survives a reconnect.

`FrameScanner` resyncs on the "FT" magic and drops one byte at a time on a bad frame, so line noise
cannot desynchronize the stream permanently.

### Safety invariants to preserve

Disarmed-by-default, the zero-command neutral handshake, CRC rejection, the 250 ms firmware
watchdog, and the normally-closed E-stop (open wire = E-stop, `ESTOP_HEALTHY_LEVEL LOW` with
`INPUT_PULLUP`) are the substance of this project rather than incidental detail. Do not relax a
timeout, add an auto-rearm path, or default a limit upward without the user explicitly asking.

## Configuration values are unmeasured placeholders

`config/fastrak.yaml` (`track_width_m: 1.20`) and the servo endpoints in `firmware/include/config.h`
are conservative guesses pending physical measurement — the comments in those files say so. Treat
them as calibration inputs, not as constants to be trusted or propagated into code.

## Docs

`docs/ARCHITECTURE.md` (control ownership and why the alpha attaches at the hand position),
`docs/SAFETY.md` (failure modes handled vs. still needing mechanical mitigation), `docs/WIRING.md`
(servo power is a separate 7.5 V rail, never the Nucleo 5 V), `docs/MECHANICAL.md`, `docs/BOM.md`.

## MowgliNext integration

MowgliNext/Nav2 stays the high-level planner and publishes `geometry_msgs/Twist`; this repo owns
only the FasTrak drive-by-wire boundary. Exactly one hardware bridge may run at a time — do not let
MowgliNext's stock motor bridge and this driver both talk to hardware.
