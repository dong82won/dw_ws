#ifndef TB3_HARDWARE__TB3_MINI_PROTOCOL_HPP_
#define TB3_HARDWARE__TB3_MINI_PROTOCOL_HPP_

#include <stdint.h>
#include <stddef.h>

namespace tb3_hardware {

constexpr uint8_t HEADER_1     = 0xFF;
constexpr uint8_t HEADER_2     = 0xFE;
constexpr uint8_t VERSION      = 0x03;
constexpr uint8_t TYPE_COMMAND = 0x01;
constexpr uint8_t TYPE_STATE   = 0x02;

constexpr size_t COMMAND_PACKET_SIZE = 16;
constexpr size_t STATE_PACKET_SIZE   = 28;

#pragma pack(push, 1)

struct CommandPacket {
  uint8_t  header[2];
  uint8_t  version;
  uint8_t  type;
  uint16_t sequence;
  float    left_vel_cmd;
  float    right_vel_cmd;
  uint16_t crc16;
};

struct StatePacket {
  uint8_t  header[2];
  uint8_t  version;
  uint8_t  type;
  uint16_t sequence;
  uint32_t stamp_ms;
  float    left_pos;
  float    right_pos;
  float    left_vel;
  float    right_vel;
  uint16_t crc16;
};

#pragma pack(pop)

static_assert(sizeof(CommandPacket) == COMMAND_PACKET_SIZE, "CommandPacket Size Mismatch");
static_assert(sizeof(StatePacket) == STATE_PACKET_SIZE, "StatePacket Size Mismatch");

inline uint16_t crc16_ccitt(const uint8_t* data, size_t length){
  uint16_t crc = 0xFFFF;
  while (length--) {
    crc ^= static_cast<uint16_t>(*data++) << 8;
    for (uint8_t i = 0; i < 8; ++i) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline bool verify_state(const StatePacket& p){
  if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 || p.version != VERSION || p.type != TYPE_STATE) return false;
  uint16_t crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(StatePacket) - 4);
  return crc == p.crc16;
}

inline void finalize_command(CommandPacket& p){
  p.crc16 = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(CommandPacket) - 4);
}

} // namespace tb3_hardware
#endif
