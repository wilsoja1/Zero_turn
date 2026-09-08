#include "control.h"

namespace {

int clamp_int(int value, int low, int high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

// Move `current` toward `target` by at most `step`.
int16_t slew_toward(int16_t current, int16_t target, int step) {
  if (step <= 0) return current;
  const int delta = static_cast<int>(target) - static_cast<int>(current);
  if (delta > step) return static_cast<int16_t>(current + step);
  if (delta < -step) return static_cast<int16_t>(current - step);
  return target;
}

void snap_neutral(ControlState& state) {
  state.target_left = 0;
  state.target_right = 0;
  state.applied_left = 0;
  state.applied_right = 0;
}

void disarm(ControlState& state, bool watchdog) {
  if (watchdog && !state.watchdog_fault) {
    state.watchdog_count++;
  }
  state.watchdog_fault = watchdog;
  state.armed = false;
  snap_neutral(state);
}

}  // namespace

int clamp_command(int value) { return clamp_int(value, -1000, 1000); }

int command_to_us(int command, const ServoCalibration& cal) {
  command = clamp_command(command);
  if (command == 0) return clamp_int(cal.neutral_us, cal.min_us, cal.max_us);

  // Deadband compensation *compresses* the remaining span rather than shifting
  // it, so command 1 lands at the edge of motion and command 1000 still lands
  // exactly on the calibrated endpoint. Written to handle either polarity,
  // because the right side is mirrored.
  int span;
  int deadband;
  if (command > 0) {
    span = cal.forward_us - cal.neutral_us;
    deadband = cal.forward_deadband_us;
  } else {
    span = cal.neutral_us - cal.reverse_us;
    deadband = cal.reverse_deadband_us;
  }

  const int magnitude = (span >= 0) ? span : -span;
  if (deadband < 0) deadband = 0;
  if (deadband > magnitude) deadband = magnitude;
  const int sign = (span >= 0) ? 1 : -1;

  const int base = cal.neutral_us + sign * deadband * ((command > 0) ? 1 : -1);
  const int remaining = span - sign * deadband;
  const int us = base + remaining * command / 1000;
  return clamp_int(us, cal.min_us, cal.max_us);
}

void control_init(ControlState& state, uint32_t now_ms) {
  state.armed = false;
  state.watchdog_fault = false;
  state.watchdog_count = 0;
  snap_neutral(state);
  state.last_valid_command_ms = now_ms;
  state.last_control_ms = now_ms;
}

void control_on_drive_frame(ControlState& state, const Frame& frame,
                            bool estop_healthy, uint32_t now_ms) {
  state.last_valid_command_ms = now_ms;
  state.watchdog_fault = false;

  if (!estop_healthy) {
    disarm(state, false);
    return;
  }

  if ((frame.flags & FLAG_ARM) == 0) {
    disarm(state, false);
    return;
  }

  // Re-arming requires an ARM frame with both sides exactly neutral.
  if (!state.armed) {
    if (frame.left == 0 && frame.right == 0) {
      state.armed = true;
    }
    snap_neutral(state);
    return;
  }

  state.target_left = static_cast<int16_t>(clamp_command(frame.left));
  state.target_right = static_cast<int16_t>(clamp_command(frame.right));
}

void control_tick(ControlState& state, bool estop_healthy, uint32_t now_ms,
                  const ControlLimits& limits) {
  // Unsigned subtraction here is deliberate: it stays correct across millis()
  // rollover.
  const uint32_t since_command = now_ms - state.last_valid_command_ms;

  if (!estop_healthy) {
    disarm(state, false);
  } else if (since_command > limits.command_timeout_ms) {
    disarm(state, true);
  }

  uint32_t elapsed = now_ms - state.last_control_ms;
  if (limits.max_slew_elapsed_ms > 0 && elapsed > limits.max_slew_elapsed_ms) {
    elapsed = limits.max_slew_elapsed_ms;
  }
  state.last_control_ms = now_ms;

  if (!state.armed) {
    snap_neutral(state);
    return;
  }

  // Integer step per elapsed period. Guaranteed to make progress as long as the
  // caller ticks slowly enough that slew_per_s * elapsed_ms >= 1000.
  const int step = static_cast<int>(
      (static_cast<uint64_t>(limits.max_slew_counts_per_s) * elapsed) / 1000u);
  state.applied_left = slew_toward(state.applied_left, state.target_left, step);
  state.applied_right = slew_toward(state.applied_right, state.target_right, step);
}

uint8_t control_status_flags(const ControlState& state, bool estop_healthy) {
  uint8_t flags = 0;
  if (state.armed) flags |= STATUS_ARMED;
  if (!estop_healthy) flags |= STATUS_ESTOP;
  if (state.watchdog_fault) flags |= STATUS_WATCHDOG;
  return flags;
}
