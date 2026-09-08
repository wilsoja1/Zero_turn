#pragma once

// Nucleo Arduino pin aliases. Confirm against the board pinout before wiring.
#define LEFT_SERVO_PIN D9
#define RIGHT_SERVO_PIN D10
#define ESTOP_NC_PIN D7

// Normally-closed E-stop contact to GND.
// LOW = healthy loop, HIGH/open = E-stop or broken wire.
#define ESTOP_HEALTHY_LEVEL LOW

static constexpr unsigned long COMMAND_TIMEOUT_MS = 250;

// Conservative bench endpoints. Calibrate with pushrods disconnected first.
static constexpr int LEFT_REVERSE_US = 1300;
static constexpr int LEFT_NEUTRAL_US = 1500;
static constexpr int LEFT_FORWARD_US = 1700;

static constexpr int RIGHT_REVERSE_US = 1700;  // likely mirrored
static constexpr int RIGHT_NEUTRAL_US = 1500;
static constexpr int RIGHT_FORWARD_US = 1300;

// Hydro pumps have a dead zone either side of neutral where bar movement
// produces no wheel motion. These offsets are added to the first non-zero
// command so command 1 already sits at the edge of motion.
//
// UNCALIBRATED: both default to 0, which keeps behavior identical to the
// uncompensated mapping. Measure per side, engine running, wheels off the
// ground, before any rolling test -- asymmetric dead zones are what make a
// straight-line command curve.
static constexpr int LEFT_FORWARD_DEADBAND_US = 0;
static constexpr int LEFT_REVERSE_DEADBAND_US = 0;
static constexpr int RIGHT_FORWARD_DEADBAND_US = 0;
static constexpr int RIGHT_REVERSE_DEADBAND_US = 0;

// Servo pulse envelope enforced by the Servo library itself. Bounding attach()
// to the calibrated endpoints means no software fault anywhere above this line
// can drive a steering bar past its mechanical travel.
static constexpr int LEFT_MIN_US = 1250;
static constexpr int LEFT_MAX_US = 1750;
static constexpr int RIGHT_MIN_US = 1250;
static constexpr int RIGHT_MAX_US = 1750;

// Slew limit on the armed drive command, in command counts per second
// (full scale is 1000). 800 => ~2.5 s for a full reverse-to-forward sweep.
// Fault paths (E-stop, watchdog, disarm) bypass this and snap to neutral.
static constexpr int MAX_SLEW_COUNTS_PER_S = 800;

// Fixed control cadence. Slew steps are computed against this period.
static constexpr unsigned long CONTROL_PERIOD_MS = 10;

// A late tick is ramped as if only this much time had passed, so a stalled
// loop cannot cash in its backlog as a single large step.
static constexpr unsigned long MAX_SLEW_ELAPSED_MS = 4 * CONTROL_PERIOD_MS;

// Independent watchdog. The Servo peripheral keeps emitting the last pulse
// width if the firmware hangs, so the MCU needs a watchdog on itself, not just
// on the host link.
static constexpr uint32_t IWDG_TIMEOUT_US = 100000;  // 100 ms

static constexpr unsigned long TELEMETRY_MS = 100;
