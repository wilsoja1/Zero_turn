#include <unity.h>

#include "control.h"

static const ControlLimits LIMITS = {250, 800, 40};

static const ServoCalibration LEFT_CAL = {1300, 1500, 1700, 0, 0, 1250, 1750};
// Right side is mirrored: forward is below neutral.
static const ServoCalibration RIGHT_CAL = {1700, 1500, 1300, 0, 0, 1250, 1750};

static Frame drive_frame(int16_t left, int16_t right, uint8_t flags) {
  return make_frame(TYPE_DRIVE, 1, left, right, flags, 0);
}

// Arm the state machine the way the host does: a neutral ARM frame.
static void arm(ControlState& state, uint32_t now) {
  control_on_drive_frame(state, drive_frame(0, 0, FLAG_ARM), true, now);
}

void setUp(void) {}
void tearDown(void) {}

static void test_pulse_mapping_left(void) {
  TEST_ASSERT_EQUAL_INT(1500, command_to_us(0, LEFT_CAL));
  TEST_ASSERT_EQUAL_INT(1700, command_to_us(1000, LEFT_CAL));
  TEST_ASSERT_EQUAL_INT(1300, command_to_us(-1000, LEFT_CAL));
  TEST_ASSERT_EQUAL_INT(1600, command_to_us(500, LEFT_CAL));
}

static void test_pulse_mapping_right_is_mirrored(void) {
  TEST_ASSERT_EQUAL_INT(1500, command_to_us(0, RIGHT_CAL));
  TEST_ASSERT_EQUAL_INT(1300, command_to_us(1000, RIGHT_CAL));
  TEST_ASSERT_EQUAL_INT(1700, command_to_us(-1000, RIGHT_CAL));
}

static void test_pulse_clamped_to_envelope(void) {
  // Out-of-range commands cannot escape the mechanical envelope.
  TEST_ASSERT_EQUAL_INT(1700, command_to_us(30000, LEFT_CAL));
  TEST_ASSERT_EQUAL_INT(1300, command_to_us(-30000, LEFT_CAL));

  // Nor can a miscalibrated endpoint.
  const ServoCalibration bad = {900, 1500, 2400, 0, 0, 1250, 1750};
  TEST_ASSERT_EQUAL_INT(1750, command_to_us(1000, bad));
  TEST_ASSERT_EQUAL_INT(1250, command_to_us(-1000, bad));
}

static void test_deadband_offsets_first_nonzero_command(void) {
  const ServoCalibration cal = {1300, 1500, 1700, 60, 40, 1250, 1750};
  // Zero stays exactly neutral...
  TEST_ASSERT_EQUAL_INT(1500, command_to_us(0, cal));
  // ...while the smallest command already sits at the edge of motion.
  TEST_ASSERT_EQUAL_INT(1560, command_to_us(1, cal));
  TEST_ASSERT_EQUAL_INT(1460, command_to_us(-1, cal));

  // Full scale still lands exactly on the calibrated endpoint: the dead zone
  // eats into the span, it does not push the endpoint past it.
  TEST_ASSERT_EQUAL_INT(1700, command_to_us(1000, cal));
  TEST_ASSERT_EQUAL_INT(1300, command_to_us(-1000, cal));

  const ServoCalibration mirrored = {1700, 1500, 1300, 60, 40, 1250, 1750};
  TEST_ASSERT_EQUAL_INT(1440, command_to_us(1, mirrored));
  TEST_ASSERT_EQUAL_INT(1540, command_to_us(-1, mirrored));
  TEST_ASSERT_EQUAL_INT(1300, command_to_us(1000, mirrored));
  TEST_ASSERT_EQUAL_INT(1700, command_to_us(-1000, mirrored));
}

static void test_deadband_larger_than_span_cannot_invert_travel(void) {
  // A miscalibrated dead zone must degrade to "no travel", never to reversed
  // travel: a sign flip here would drive the mower the wrong way.
  const ServoCalibration cal = {1300, 1500, 1700, 900, 900, 1250, 1750};
  TEST_ASSERT_EQUAL_INT(1500, command_to_us(0, cal));
  TEST_ASSERT_TRUE(command_to_us(1000, cal) >= 1500);
  TEST_ASSERT_TRUE(command_to_us(-1000, cal) <= 1500);
}

static void test_starts_disarmed_and_neutral(void) {
  ControlState state;
  control_init(state, 0);
  TEST_ASSERT_FALSE(state.armed);
  TEST_ASSERT_EQUAL_INT(0, state.applied_left);
  TEST_ASSERT_EQUAL_INT(0, state.applied_right);
}

static void test_arm_requires_neutral_command(void) {
  ControlState state;
  control_init(state, 0);

  // A non-neutral ARM frame must not arm.
  control_on_drive_frame(state, drive_frame(500, 500, FLAG_ARM), true, 10);
  TEST_ASSERT_FALSE(state.armed);
  TEST_ASSERT_EQUAL_INT(0, state.applied_left);

  arm(state, 20);
  TEST_ASSERT_TRUE(state.armed);
  // Arming itself never commands motion.
  TEST_ASSERT_EQUAL_INT(0, state.target_left);
}

static void test_arm_refused_while_estop_open(void) {
  ControlState state;
  control_init(state, 0);
  control_on_drive_frame(state, drive_frame(0, 0, FLAG_ARM), false, 10);
  TEST_ASSERT_FALSE(state.armed);
}

static void test_dropped_arm_flag_disarms(void) {
  ControlState state;
  control_init(state, 0);
  arm(state, 10);
  control_on_drive_frame(state, drive_frame(0, 0, 0), true, 20);
  TEST_ASSERT_FALSE(state.armed);
}

static void test_estop_disarms_and_snaps_neutral(void) {
  ControlState state;
  control_init(state, 0);
  arm(state, 10);
  control_on_drive_frame(state, drive_frame(1000, 1000, FLAG_ARM), true, 20);

  uint32_t now = 20;
  for (int i = 0; i < 20; ++i) {
    now += 10;
    control_on_drive_frame(state, drive_frame(1000, 1000, FLAG_ARM), true, now);
    control_tick(state, true, now, LIMITS);
  }
  TEST_ASSERT_TRUE(state.applied_left > 0);

  // E-stop opens: neutral immediately, no ramp down.
  now += 10;
  control_tick(state, false, now, LIMITS);
  TEST_ASSERT_FALSE(state.armed);
  TEST_ASSERT_EQUAL_INT(0, state.applied_left);
  TEST_ASSERT_EQUAL_INT(0, state.applied_right);
  TEST_ASSERT_TRUE((control_status_flags(state, false) & STATUS_ESTOP) != 0);
}

static void test_watchdog_trips_once_after_timeout(void) {
  ControlState state;
  control_init(state, 1000);
  arm(state, 1000);
  TEST_ASSERT_TRUE(state.armed);

  control_tick(state, true, 1200, LIMITS);  // 200 ms: still inside timeout
  TEST_ASSERT_TRUE(state.armed);
  TEST_ASSERT_EQUAL_UINT8(0, state.watchdog_count);

  control_tick(state, true, 1300, LIMITS);  // 300 ms: tripped
  TEST_ASSERT_FALSE(state.armed);
  TEST_ASSERT_TRUE(state.watchdog_fault);
  TEST_ASSERT_EQUAL_UINT8(1, state.watchdog_count);

  // Staying timed out must not inflate the counter.
  control_tick(state, true, 1400, LIMITS);
  control_tick(state, true, 1500, LIMITS);
  TEST_ASSERT_EQUAL_UINT8(1, state.watchdog_count);
}

static void test_rearm_required_after_watchdog(void) {
  ControlState state;
  control_init(state, 1000);
  arm(state, 1000);
  control_tick(state, true, 1300, LIMITS);
  TEST_ASSERT_FALSE(state.armed);

  // Comms return with a non-neutral armed command: must stay disarmed.
  control_on_drive_frame(state, drive_frame(800, 800, FLAG_ARM), true, 1310);
  TEST_ASSERT_FALSE(state.armed);
  TEST_ASSERT_EQUAL_INT(0, state.target_left);

  arm(state, 1320);
  TEST_ASSERT_TRUE(state.armed);
}

static void test_watchdog_timeout_survives_millis_rollover(void) {
  ControlState state;
  const uint32_t near_max = 0xFFFFFF00u;
  control_init(state, near_max);
  arm(state, near_max);

  // 100 ms later, having wrapped through zero.
  const uint32_t after = near_max + 100u;
  control_tick(state, true, after, LIMITS);
  TEST_ASSERT_TRUE(state.armed);

  control_tick(state, true, near_max + 300u, LIMITS);
  TEST_ASSERT_FALSE(state.armed);
}

static void test_slew_limits_step_change(void) {
  ControlState state;
  control_init(state, 0);
  arm(state, 10);
  control_tick(state, true, 20, LIMITS);  // settle the control clock
  control_on_drive_frame(state, drive_frame(1000, -1000, FLAG_ARM), true, 20);

  // One 10 ms period at 800 counts/s == 8 counts, not a jump to full scale.
  control_tick(state, true, 30, LIMITS);
  TEST_ASSERT_EQUAL_INT(8, state.applied_left);
  TEST_ASSERT_EQUAL_INT(-8, state.applied_right);

  // Full scale takes roughly 1000/800 seconds; refresh the link as we go.
  uint32_t now = 30;
  for (int i = 0; i < 200; ++i) {
    now += 10;
    control_on_drive_frame(state, drive_frame(1000, -1000, FLAG_ARM), true, now);
    control_tick(state, true, now, LIMITS);
  }
  TEST_ASSERT_EQUAL_INT(1000, state.applied_left);
  TEST_ASSERT_EQUAL_INT(-1000, state.applied_right);
}

static void test_slew_never_overshoots_target(void) {
  ControlState state;
  control_init(state, 0);
  arm(state, 10);
  control_tick(state, true, 20, LIMITS);
  control_on_drive_frame(state, drive_frame(3, 0, FLAG_ARM), true, 20);
  control_tick(state, true, 30, LIMITS);
  TEST_ASSERT_EQUAL_INT(3, state.applied_left);
}

static void test_late_tick_cannot_cash_in_its_backlog(void) {
  ControlState state;
  control_init(state, 0);
  arm(state, 10);
  control_tick(state, true, 20, LIMITS);
  control_on_drive_frame(state, drive_frame(1000, 1000, FLAG_ARM), true, 20);

  // A 500 ms stall must still only advance by the capped 40 ms of ramp, not
  // by half a second of it. (The host-link watchdog trips too, which is what
  // pulls it back to neutral -- but the ramp itself must not jump either.)
  control_on_drive_frame(state, drive_frame(1000, 1000, FLAG_ARM), true, 520);
  control_tick(state, true, 520, LIMITS);
  TEST_ASSERT_EQUAL_INT(32, state.applied_left);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_pulse_mapping_left);
  RUN_TEST(test_pulse_mapping_right_is_mirrored);
  RUN_TEST(test_pulse_clamped_to_envelope);
  RUN_TEST(test_deadband_offsets_first_nonzero_command);
  RUN_TEST(test_deadband_larger_than_span_cannot_invert_travel);
  RUN_TEST(test_starts_disarmed_and_neutral);
  RUN_TEST(test_arm_requires_neutral_command);
  RUN_TEST(test_arm_refused_while_estop_open);
  RUN_TEST(test_dropped_arm_flag_disarms);
  RUN_TEST(test_estop_disarms_and_snaps_neutral);
  RUN_TEST(test_watchdog_trips_once_after_timeout);
  RUN_TEST(test_rearm_required_after_watchdog);
  RUN_TEST(test_watchdog_timeout_survives_millis_rollover);
  RUN_TEST(test_slew_limits_step_change);
  RUN_TEST(test_slew_never_overshoots_target);
  RUN_TEST(test_late_tick_cannot_cash_in_its_backlog);
  return UNITY_END();
}
