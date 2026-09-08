#include <Arduino.h>
#include <IWatchdog.h>
#include <Servo.h>

#include "config.h"
#include "control.h"
#include "protocol.h"

// This file owns I/O only. Every decision about whether the mower may move
// lives in control.cpp, which is unit tested natively (`pio test -e native`).

Servo left_servo;
Servo right_servo;

static const ServoCalibration LEFT_CAL = {
    LEFT_REVERSE_US, LEFT_NEUTRAL_US, LEFT_FORWARD_US,
    LEFT_FORWARD_DEADBAND_US, LEFT_REVERSE_DEADBAND_US,
    LEFT_MIN_US, LEFT_MAX_US};

static const ServoCalibration RIGHT_CAL = {
    RIGHT_REVERSE_US, RIGHT_NEUTRAL_US, RIGHT_FORWARD_US,
    RIGHT_FORWARD_DEADBAND_US, RIGHT_REVERSE_DEADBAND_US,
    RIGHT_MIN_US, RIGHT_MAX_US};

static const ControlLimits LIMITS = {COMMAND_TIMEOUT_MS, MAX_SLEW_COUNTS_PER_S,
                                    MAX_SLEW_ELAPSED_MS};

static ControlState state;

static unsigned long last_telemetry_ms = 0;
static uint16_t telemetry_seq = 0;

static uint8_t rx_buf[sizeof(Frame)];
static size_t rx_count = 0;

static bool estop_healthy() {
  return digitalRead(ESTOP_NC_PIN) == ESTOP_HEALTHY_LEVEL;
}

static void write_servos() {
  left_servo.writeMicroseconds(command_to_us(state.applied_left, LEFT_CAL));
  right_servo.writeMicroseconds(command_to_us(state.applied_right, RIGHT_CAL));
}

static void drop_front() {
  if (rx_count > 0) {
    memmove(rx_buf, rx_buf + 1, --rx_count);
  }
}

// Keep the buffer aligned to the "FT" magic, discarding a byte at a time.
static void resync() {
  for (;;) {
    if (rx_count >= 1 && rx_buf[0] != 'F') {
      drop_front();
      continue;
    }
    if (rx_count >= 2 && rx_buf[1] != 'T') {
      drop_front();
      continue;
    }
    break;
  }
}

static void process_rx_byte(uint8_t byte) {
  if (rx_count >= sizeof(Frame)) rx_count = 0;  // defensive; should not happen
  rx_buf[rx_count++] = byte;
  resync();

  if (rx_count < sizeof(Frame)) return;

  Frame frame{};
  memcpy(&frame, rx_buf, sizeof(Frame));

  if (!frame_valid(frame)) {
    // Byte-at-a-time recovery, matching the host-side FrameScanner: a corrupt
    // or misaligned frame must not cost us the real frame behind it.
    drop_front();
    resync();
    return;
  }

  rx_count = 0;
  if (frame.type == TYPE_DRIVE) {
    control_on_drive_frame(state, frame, estop_healthy(), millis());
  }
}

static void send_telemetry() {
  const Frame frame = make_frame(
      TYPE_TELEMETRY,
      telemetry_seq++,
      state.applied_left,
      state.applied_right,
      control_status_flags(state, estop_healthy()),
      state.watchdog_count);

  Serial.write(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
}

void setup() {
  pinMode(ESTOP_NC_PIN, INPUT_PULLUP);

  // attach() bounds are the last line of defense: the Servo library clamps
  // writeMicroseconds to this range, so no software fault can command a pulse
  // outside the calibrated mechanical envelope.
  left_servo.attach(LEFT_SERVO_PIN, LEFT_MIN_US, LEFT_MAX_US);
  right_servo.attach(RIGHT_SERVO_PIN, RIGHT_MIN_US, RIGHT_MAX_US);

  control_init(state, millis());
  write_servos();

  Serial.begin(115200);

  // Started last, so a hang anywhere above resets rather than latching a live
  // pulse width into the Servo timer.
  IWatchdog.begin(IWDG_TIMEOUT_US);
}

void loop() {
  IWatchdog.reload();

  while (Serial.available() > 0) {
    process_rx_byte(static_cast<uint8_t>(Serial.read()));
  }

  const unsigned long now = millis();

  if ((now - state.last_control_ms) >= CONTROL_PERIOD_MS) {
    control_tick(state, estop_healthy(), now, LIMITS);
    write_servos();
  }

  if ((now - last_telemetry_ms) >= TELEMETRY_MS) {
    last_telemetry_ms = now;
    send_telemetry();
  }
}
