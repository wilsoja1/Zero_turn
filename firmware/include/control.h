#pragma once

// Pure drive/arming state machine. No Arduino, no I/O, no globals -- main.cpp
// owns the serial port, the servos and the clock, and this owns every decision
// about whether the mower is allowed to move. Kept dependency-free so the
// native test environment can drive it directly.

#include <stdint.h>

#include "protocol.h"

struct ServoCalibration {
  int reverse_us;
  int neutral_us;
  int forward_us;
  int forward_deadband_us;
  int reverse_deadband_us;
  int min_us;
  int max_us;
};

struct ControlLimits {
  uint32_t command_timeout_ms;
  int max_slew_counts_per_s;
  // Upper bound on the interval a single slew step may be computed against, so
  // a scheduling hiccup or a delayed first tick cannot turn into one large jump.
  uint32_t max_slew_elapsed_ms;
};

struct ControlState {
  bool armed;
  bool watchdog_fault;
  uint8_t watchdog_count;

  // Where the host wants the bars, and where we have actually ramped to.
  int16_t target_left;
  int16_t target_right;
  int16_t applied_left;
  int16_t applied_right;

  uint32_t last_valid_command_ms;
  uint32_t last_control_ms;
};

int clamp_command(int value);

// Maps a [-1000, 1000] command onto a servo pulse width, applying the dead
// zone offset to non-zero commands and clamping to the mechanical envelope.
int command_to_us(int command, const ServoCalibration& cal);

void control_init(ControlState& state, uint32_t now_ms);

// Called for every CRC-valid TYPE_DRIVE frame.
void control_on_drive_frame(ControlState& state, const Frame& frame,
                            bool estop_healthy, uint32_t now_ms);

// Called on a fixed cadence. Handles E-stop, the host-link watchdog, and slew
// limiting. Fault paths snap to neutral; only armed driving is ramped.
void control_tick(ControlState& state, bool estop_healthy, uint32_t now_ms,
                  const ControlLimits& limits);

uint8_t control_status_flags(const ControlState& state, bool estop_healthy);
