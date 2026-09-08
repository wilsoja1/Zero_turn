#include <Arduino.h>
#include <Servo.h>

#include "config.h"
#include "protocol.h"

Servo left_servo;
Servo right_servo;

static unsigned long last_valid_command_ms = 0;
static unsigned long last_telemetry_ms = 0;
static uint16_t telemetry_seq = 0;
static uint8_t watchdog_count = 0;
static bool armed = false;
static bool watchdog_fault = false;

static int16_t applied_left = 0;
static int16_t applied_right = 0;

static uint8_t rx_buf[sizeof(Frame)];
static size_t rx_count = 0;

static bool estop_healthy() {
  return digitalRead(ESTOP_NC_PIN) == ESTOP_HEALTHY_LEVEL;
}

static int clamp_command(int value) {
  if (value < -1000) return -1000;
  if (value > 1000) return 1000;
  return value;
}

static int command_to_us(int command, int reverse_us, int neutral_us, int forward_us) {
  command = clamp_command(command);
  if (command >= 0) {
    return neutral_us + (forward_us - neutral_us) * command / 1000;
  }
  return neutral_us + (neutral_us - reverse_us) * command / 1000;
}

static void apply_neutral() {
  applied_left = 0;
  applied_right = 0;
  left_servo.writeMicroseconds(LEFT_NEUTRAL_US);
  right_servo.writeMicroseconds(RIGHT_NEUTRAL_US);
}

static void apply_drive(int16_t left, int16_t right) {
  applied_left = clamp_command(left);
  applied_right = clamp_command(right);

  left_servo.writeMicroseconds(command_to_us(
      applied_left, LEFT_REVERSE_US, LEFT_NEUTRAL_US, LEFT_FORWARD_US));
  right_servo.writeMicroseconds(command_to_us(
      applied_right, RIGHT_REVERSE_US, RIGHT_NEUTRAL_US, RIGHT_FORWARD_US));
}

static void disarm(bool watchdog) {
  if (watchdog && !watchdog_fault) {
    watchdog_count++;
  }
  watchdog_fault = watchdog;
  armed = false;
  apply_neutral();
}

static void handle_drive(const Frame& frame) {
  last_valid_command_ms = millis();
  watchdog_fault = false;

  if (!estop_healthy()) {
    disarm(false);
    return;
  }

  const bool arm_flag = (frame.flags & FLAG_ARM) != 0;

  if (!arm_flag) {
    disarm(false);
    return;
  }

  // Re-arming requires an ARM frame with both sides exactly neutral.
  if (!armed) {
    if (frame.left == 0 && frame.right == 0) {
      armed = true;
      apply_neutral();
    } else {
      apply_neutral();
    }
    return;
  }

  apply_drive(frame.left, frame.right);
}

static void process_rx_byte(uint8_t byte) {
  if (rx_count == 0) {
    if (byte == 'F') rx_buf[rx_count++] = byte;
    return;
  }

  if (rx_count == 1) {
    if (byte == 'T') {
      rx_buf[rx_count++] = byte;
    } else {
      rx_count = (byte == 'F') ? 1 : 0;
      if (rx_count == 1) rx_buf[0] = 'F';
    }
    return;
  }

  rx_buf[rx_count++] = byte;
  if (rx_count < sizeof(Frame)) return;

  Frame frame{};
  memcpy(&frame, rx_buf, sizeof(Frame));
  rx_count = 0;

  if (!frame_valid(frame)) return;
  if (frame.type == TYPE_DRIVE) handle_drive(frame);
}

static void send_telemetry() {
  uint8_t flags = 0;
  if (armed) flags |= STATUS_ARMED;
  if (!estop_healthy()) flags |= STATUS_ESTOP;
  if (watchdog_fault) flags |= STATUS_WATCHDOG;

  const Frame frame = make_frame(
      TYPE_TELEMETRY,
      telemetry_seq++,
      applied_left,
      applied_right,
      flags,
      watchdog_count);

  Serial.write(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
}

void setup() {
  pinMode(ESTOP_NC_PIN, INPUT_PULLUP);

  left_servo.attach(LEFT_SERVO_PIN, 500, 2500);
  right_servo.attach(RIGHT_SERVO_PIN, 500, 2500);
  apply_neutral();

  Serial.begin(115200);
  last_valid_command_ms = millis();
}

void loop() {
  while (Serial.available() > 0) {
    process_rx_byte(static_cast<uint8_t>(Serial.read()));
  }

  const unsigned long now = millis();

  if (!estop_healthy()) {
    disarm(false);
  } else if ((now - last_valid_command_ms) > COMMAND_TIMEOUT_MS) {
    disarm(true);
  }

  if ((now - last_telemetry_ms) >= TELEMETRY_MS) {
    last_telemetry_ms = now;
    send_telemetry();
  }
}
