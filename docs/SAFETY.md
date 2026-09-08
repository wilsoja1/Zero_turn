
# Safety notes

This project controls a full-size zero-turn mower. Treat the alpha as machinery-control research, not a finished autonomous mower.

## Non-negotiable alpha constraints

- PTO/blades disabled for all steering development.
- No unattended operation.
- Do not bypass OEM seat, park, PTO, or start interlocks.
- Start with the engine off and pushrods disconnected.
- Validate neutral repeatedly before any rolling test.
- Use wheel chocks / restraint as appropriate during bench work.
- Keep a person at the physical E-stop during powered tests.

## E-stop

Use a **normally closed** loop. A broken wire must look like an E-stop.

The MCU input is only one layer. Before unattended operation is ever considered, the second NC contact should operate an independent safety circuit that can remove propulsion energy / kill the engine and force the PTO off without depending on ROS, USB, or the MCU.

The exact hardwired engine/PTO shutdown integration is intentionally not specified in alpha until the mower's OEM electrical diagram is reviewed.

## Failures we explicitly handle

- ROS process dies -> command age timeout -> neutral.
- Laptop USB disconnects -> MCU watchdog -> neutral.
- Corrupted serial packet -> CRC rejection.
- MCU receives no packet for 250 ms -> neutral + disarm.
- E-stop wire opens -> neutral + disarm.
- Host restarts -> starts disarmed.
- **Firmware hangs or hard-faults -> independent watchdog (IWDG) resets the
  MCU within 100 ms -> reset path re-applies neutral.** Servo PWM is generated
  by a hardware timer, so without the IWDG a firmware hang would hold the last
  commanded pulse width indefinitely: a crash would freeze the throttle rather
  than release it. Note the servo signal pins float for the few milliseconds
  between reset and `setup()`.
- **MCU stops sending telemetry -> host disarms.** The firmware watches the
  host link; `telemetry_timeout_s` makes the host watch the firmware, so the
  supervision is mutual rather than one-directional.
- **A large step in commanded velocity -> firmware slew limit.** The armed
  drive command ramps at `MAX_SLEW_COUNTS_PER_S` (alpha default 800/s, about
  2.5 s for a full reverse-to-forward sweep) instead of stepping. Fault paths
  deliberately bypass the ramp and snap to neutral.
- Commanded pulse widths outside the calibrated envelope -> the Servo library
  clamps to the `attach()` bounds in `config.h`, so no software fault above
  that line can drive a bar past its mechanical travel.

## Not yet handled

- **No position feedback from the servos.** Neither the MCU nor the host can
  confirm a steering bar actually moved. A stripped spline, a failed pushrod or
  a jammed linkage is currently undetectable in software. Closing this needs an
  encoder or potentiometer on the crank shaft and a commanded-vs-actual
  divergence check in firmware.
- **No wheel odometry.** The `/cmd_vel` interface is a velocity interface
  implemented open-loop; `max_wheel_mps` is a scale factor, not a measured
  speed.
- **Uncalibrated hydro dead zone.** `config.h` carries per-side deadband
  offsets, currently all zero. Until they are measured, equal left/right
  commands do not produce equal wheel speeds, so a straight-line command will
  curve. Measure before any rolling test.

## Failure still needing mechanical mitigation

Removing power from a hobby servo does not guarantee a steering bar moves to neutral. The final system therefore needs either:
- verified OEM neutral-return force through the linked bar,
- a spring-return / clutch mechanism,
- or an independent propulsion shutdown that makes bar position irrelevant.

Do not call the system unattended-safe until this is physically proven.
