#include <unity.h>

#include "protocol.h"

// The wire format has two independent implementations: this header and
// ros2_ws/src/fastrak_control/fastrak_control/protocol.py. These byte vectors
// are asserted verbatim on both sides, so a change to either implementation
// alone fails a test instead of silently breaking the link.
//
// The matching Python assertions live in test/test_protocol.py
// (test_golden_drive_frame / test_golden_telemetry_frame).

static const uint8_t GOLDEN_DRIVE[] = {0x46, 0x54, 0x01, 0x01, 0x34, 0x12, 0xBF,
                                       0xFE, 0x8E, 0x02, 0x01, 0x07, 0xE2, 0x14};

static const uint8_t GOLDEN_TELEMETRY[] = {0x46, 0x54, 0x01, 0x81, 0xEF, 0xBE, 0xE8,
                                           0x03, 0x18, 0xFC, 0x05, 0x2A, 0xD9, 0x5A};

void setUp(void) {}
void tearDown(void) {}

static void test_frame_is_fourteen_bytes(void) {
  TEST_ASSERT_EQUAL_UINT32(14, sizeof(Frame));
  TEST_ASSERT_EQUAL_UINT32(sizeof(GOLDEN_DRIVE), sizeof(Frame));
}

static void test_encodes_golden_drive_frame(void) {
  const Frame frame = make_frame(TYPE_DRIVE, 0x1234, -321, 654, 0x01, 0x07);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(GOLDEN_DRIVE,
                                reinterpret_cast<const uint8_t*>(&frame),
                                sizeof(Frame));
}

static void test_encodes_golden_telemetry_frame(void) {
  const Frame frame = make_frame(TYPE_TELEMETRY, 0xBEEF, 1000, -1000, 0x05, 0x2A);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(GOLDEN_TELEMETRY,
                                reinterpret_cast<const uint8_t*>(&frame),
                                sizeof(Frame));
}

static void test_accepts_golden_frame_from_host(void) {
  Frame frame{};
  memcpy(&frame, GOLDEN_DRIVE, sizeof(Frame));
  TEST_ASSERT_TRUE(frame_valid(frame));
  TEST_ASSERT_EQUAL_INT16(-321, frame.left);
  TEST_ASSERT_EQUAL_INT16(654, frame.right);
  TEST_ASSERT_TRUE((frame.flags & FLAG_ARM) != 0);
}

static void test_rejects_corrupted_frame(void) {
  Frame frame{};
  memcpy(&frame, GOLDEN_DRIVE, sizeof(Frame));
  frame.left ^= 0x0001;
  TEST_ASSERT_FALSE(frame_valid(frame));
}

static void test_rejects_bad_magic_and_version(void) {
  Frame bad_magic = make_frame(TYPE_DRIVE, 1, 0, 0, 0, 0);
  bad_magic.magic[1] = 'X';
  TEST_ASSERT_FALSE(frame_valid(bad_magic));

  Frame bad_version = make_frame(TYPE_DRIVE, 1, 0, 0, 0, 0);
  bad_version.version = PROTOCOL_VERSION + 1;
  TEST_ASSERT_FALSE(frame_valid(bad_version));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_frame_is_fourteen_bytes);
  RUN_TEST(test_encodes_golden_drive_frame);
  RUN_TEST(test_encodes_golden_telemetry_frame);
  RUN_TEST(test_accepts_golden_frame_from_host);
  RUN_TEST(test_rejects_corrupted_frame);
  RUN_TEST(test_rejects_bad_magic_and_version);
  UNITY_END();
  return 0;
}
