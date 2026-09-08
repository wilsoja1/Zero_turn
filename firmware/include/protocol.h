#pragma once

// Deliberately free of Arduino dependencies so the host-side native test
// environment can compile and exercise this header directly.
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static constexpr uint8_t PROTOCOL_VERSION = 1;
static constexpr uint8_t TYPE_DRIVE = 0x01;
static constexpr uint8_t TYPE_TELEMETRY = 0x81;
static constexpr uint8_t FLAG_ARM = 0x01;

static constexpr uint8_t STATUS_ARMED = 0x01;
static constexpr uint8_t STATUS_ESTOP = 0x02;
static constexpr uint8_t STATUS_WATCHDOG = 0x04;

#pragma pack(push, 1)
struct Frame {
  char magic[2];
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
  int16_t left;
  int16_t right;
  uint8_t flags;
  uint8_t aux;
  uint16_t crc;
};
#pragma pack(pop)

static_assert(sizeof(Frame) == 14, "protocol frame must be 14 bytes");

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline bool frame_valid(const Frame& frame) {
  if (frame.magic[0] != 'F' || frame.magic[1] != 'T') return false;
  if (frame.version != PROTOCOL_VERSION) return false;
  const uint16_t expected =
      crc16_ccitt(reinterpret_cast<const uint8_t*>(&frame), sizeof(Frame) - sizeof(frame.crc));
  return expected == frame.crc;
}

inline Frame make_frame(uint8_t type, uint16_t seq, int16_t left, int16_t right,
                        uint8_t flags, uint8_t aux) {
  Frame frame{};
  frame.magic[0] = 'F';
  frame.magic[1] = 'T';
  frame.version = PROTOCOL_VERSION;
  frame.type = type;
  frame.sequence = seq;
  frame.left = left;
  frame.right = right;
  frame.flags = flags;
  frame.aux = aux;
  frame.crc =
      crc16_ccitt(reinterpret_cast<const uint8_t*>(&frame), sizeof(Frame) - sizeof(frame.crc));
  return frame;
}
