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

Firmware (PlatformIO):

```bash
cd firmware
pio run                 # build for nucleo_g474re
pio run -t upload       # flash
pio device monitor      # note: USB CDC is disabled; this is the ST-LINK VCP
pio test -e native      # host-side tests, no board required
```

`pio test -e native` compiles `src/control.cpp` and `include/protocol.h` against
Unity on the host. Both are deliberately Arduino-free so the arming, watchdog,
E-stop and slew logic can be tested without hardware — keep them that way, and
put anything needing `Arduino.h` in `src/main.cpp`.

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

`docs/stack.svg` is the full ground-up picture (embedded in the README). It is hand-authored SVG,
not generated — if you change a layer, a rate, or a safety mechanism, update the diagram too.

### The wire protocol is duplicated by hand

`ros2_ws/src/fastrak_control/fastrak_control/protocol.py` and `firmware/include/protocol.h` are
two independent implementations of the same 14-byte little-endian frame
(`magic "FT"`, version, type, u16 seq, i16 left, i16 right, u8 flags, u8 aux, u16 crc) with
CRC-16/CCITT-FALSE over the first 12 bytes. **Any protocol change must be made in both files**, plus
`_BODY`/`_FRAME` struct formats on the Python side and the `static_assert(sizeof(Frame) == 14)` on
the C++ side.

Both sides assert the same golden byte vectors (`GOLDEN_DRIVE` / `GOLDEN_TELEMETRY` in
`test/test_protocol.py` and `firmware/test/test_protocol/test_protocol.cpp`). Changing one
implementation alone fails a test rather than silently breaking the link — when you change the
format deliberately, regenerate both fixtures together.

Frame types: `TYPE_DRIVE 0x01` host→MCU, `TYPE_TELEMETRY 0x81` MCU→host (every 100 ms). Command
flag `FLAG_ARM 0x01`; telemetry status bits `STATUS_ARMED/ESTOP/WATCHDOG` reuse the `flags` byte,
and `aux` carries the MCU watchdog trip count.

### Units change at each layer

- `/cmd_vel`: m/s and rad/s, clamped in `driver_node._on_twist` to `max_linear_mps` / `max_angular_rps`.
- `mixer.mix_twist`: differential kinematics, saturates while **preserving the left/right ratio**,
  then normalizes by `max_wheel_mps` into integer ±1000.
- Firmware `command_to_us` (`src/control.cpp`): maps ±1000 onto per-side `REVERSE/NEUTRAL/FORWARD`
  microseconds in `firmware/include/config.h`, adds the per-side dead zone offset to any non-zero
  command, then clamps to `*_MIN_US`/`*_MAX_US`. The right side is intentionally mirrored
  (forward < neutral), and the mapping is written to handle either polarity.
- The armed command is slew limited before it reaches that mapping — see below.

### Arming is a two-party state machine

Split across `driver_node.py` and `firmware/src/control.cpp`; changing one side alone breaks it.
The firmware half is pure and unit tested — add a case to `firmware/test/test_control/` for any
change to it.

- Host boots disarmed. `/fastrak/arm` sets `_arm_requested` and starts a 0.75 s neutral handshake
  window during which commands are forced to zero.
- Every tick (`command_rate_hz`, 20 Hz) the host sends a frame; it only sends non-zero wheel values
  when armed, past the handshake window, and the last `/cmd_vel` is newer than `cmd_timeout_s`.
- The MCU latches `armed` only on an ARM frame with `left == right == 0`, and only when the E-stop
  input is healthy. Any of: no ARM flag, unhealthy E-stop, or 250 ms without a valid frame →
  `disarm()` + neutral pulses.
- Armed motion ramps at `MAX_SLEW_COUNTS_PER_S`; fault paths deliberately **snap** to neutral
  rather than ramping, and a late tick is capped at `MAX_SLEW_ELAPSED_MS` of ramp so a stalled
  loop cannot cash in its backlog as one large step.
- Telemetry `STATUS_ARMED` dropping clears the host's arm request, so a firmware disarm propagates
  up and re-arming requires an explicit new service call.
- Serial open/close resets `_arm_requested` and `_mcu_armed` — arming never survives a reconnect.
- Supervision runs both ways: the MCU watchdog covers a dead host, `telemetry_timeout_s` on the
  host covers a dead MCU, and the MCU's IWDG covers a hung MCU. A firmware hang would otherwise
  leave the Servo hardware timer emitting the last commanded pulse width indefinitely.
- `/fastrak/arm` refuses (returns `success: false`) when the link is down, telemetry is stale, or
  E-stop is open, so a caller can never read "armed" off a dead link.

`FrameScanner` resyncs on the "FT" magic and drops one byte at a time on a bad frame, so line noise
cannot desynchronize the stream permanently.

### Safety invariants to preserve

Disarmed-by-default, the zero-command neutral handshake, CRC rejection, the 250 ms firmware
watchdog, the IWDG, the slew limit, the `attach()` envelope clamp, and the normally-closed E-stop
(open wire = E-stop, `ESTOP_HEALTHY_LEVEL LOW` with `INPUT_PULLUP`) are the substance of this
project rather than incidental detail. Do not relax a timeout, add an auto-rearm path, widen the
servo envelope, or default a limit upward without the user explicitly asking.

`docs/SAFETY.md` has a "Not yet handled" section — no servo position feedback, no wheel odometry,
uncalibrated hydro dead zone. Keep it honest: if you close one of those gaps, move it up into the
handled list; if you add a new open one, write it down.

## Configuration values are unmeasured placeholders

`config/fastrak.yaml` (`track_width_m: 1.20`) and the servo endpoints in `firmware/include/config.h`
are conservative guesses pending physical measurement — the comments in those files say so. Treat
them as calibration inputs, not as constants to be trusted or propagated into code.

The `*_DEADBAND_US` constants are all `0`, which means uncompensated. Hydro pumps have a real dead
zone either side of neutral, and until it is measured per side, equal left/right commands do not
produce equal wheel speeds — a straight-line command will curve. `max_wheel_mps` is likewise a
scale factor, not a measured velocity: there is no odometry, so `/cmd_vel` is a velocity interface
implemented open-loop.

## Docs

`docs/ARCHITECTURE.md` (control ownership and why the alpha attaches at the hand position),
`docs/SAFETY.md` (failure modes handled vs. still needing mechanical mitigation), `docs/WIRING.md`
(servo power is a separate 7.5 V rail, never the Nucleo 5 V), `docs/MECHANICAL.md`, `docs/BOM.md`.

## MowgliNext integration

MowgliNext/Nav2 stays the high-level planner and publishes `geometry_msgs/Twist`; this repo owns
only the FasTrak drive-by-wire boundary. Exactly one hardware bridge may run at a time — do not let
MowgliNext's stock motor bridge and this driver both talk to hardware.
