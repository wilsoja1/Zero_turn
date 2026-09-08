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

static constexpr unsigned long TELEMETRY_MS = 100;
