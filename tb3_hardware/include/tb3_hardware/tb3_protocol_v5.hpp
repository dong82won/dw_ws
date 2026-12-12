#ifndef TB3_PROTOCOL_V5_HPP
#define TB3_PROTOCOL_V5_HPP

#include <stdint.h>
#include <stddef.h> // offsetof 매크로 사용을 위함

namespace OpenCRProtocol {

// --- [ 1. 공통 헤더 및 버전 ] ---
constexpr uint8_t HEADER_1     = 0xFF;
constexpr uint8_t HEADER_2     = 0xFE;
constexpr uint8_t VERSION      = 0x03;
constexpr uint8_t TYPE_COMMAND = 0x01;
constexpr uint8_t TYPE_STATE   = 0x02;

// --- [ 2. 제어 명령 플래그 ] ---
constexpr uint8_t CMD_FLAG_NONE          = 0x00;
constexpr uint8_t CMD_FLAG_ENABLE_MOTION = 1 << 0;
constexpr uint8_t CMD_FLAG_EMERGENCY_STOP= 1 << 1;
constexpr uint8_t CMD_FLAG_CLEAR_FAULT   = 1 << 2;
constexpr uint8_t CMD_FLAG_CALIB_IMU     = 1 << 3;

// --- [ 3. 시스템 상태 플래그 ] ---
constexpr uint32_t STATE_FLAG_INIT           = 1UL << 0;
constexpr uint32_t STATE_FLAG_NORMAL         = 1UL << 1;
constexpr uint32_t STATE_FLAG_WARNING        = 1UL << 2;
constexpr uint32_t STATE_FLAG_EMERGENCY      = 1UL << 3;
constexpr uint32_t STATE_FLAG_RECOVERY       = 1UL << 4;
constexpr uint32_t STATE_FLAG_COMM_TIMEOUT   = 1UL << 5;
constexpr uint32_t STATE_FLAG_IMU_FAULT      = 1UL << 6;
constexpr uint32_t STATE_FLAG_POWER_FAULT    = 1UL << 7;
constexpr uint32_t STATE_FLAG_MOTOR_FAULT    = 1UL << 8;
constexpr uint32_t STATE_FLAG_ESTOP          = 1UL << 9;
constexpr uint32_t STATE_FLAG_DXL_READY      = 1UL << 10;
constexpr uint32_t STATE_FLAG_IMU_VALID      = 1UL << 11;
constexpr uint32_t STATE_FLAG_MOTION_ENABLED = 1UL << 12;
constexpr uint32_t STATE_FLAG_IDLE           = 1UL << 13;
constexpr uint32_t STATE_FLAG_CALIBRATING    = 1UL << 14;
constexpr uint32_t STATE_FLAG_POWER_WARN     = 1UL << 15;
constexpr uint32_t STATE_FLAG_OVERHEAT       = 1UL << 16;
// SBC와 OpenCR간의 통신 타임아웃(STATE_FLAG_COMM_TIMEOUT)과 구분되는 DXL 전용 통신 에러
constexpr uint32_t STATE_FLAG_DXL_COMM_FAULT = 1UL << 17;
constexpr uint32_t STATE_FLAG_FAULT          = 1UL << 18; // 👈 이 줄을 추가하세요!

#pragma pack(push, 1)

struct CommandPacket {
  uint8_t  header[2];
  uint8_t  version;
  uint8_t  type;
  uint16_t sequence;
  float    left_vel_cmd;
  float    right_vel_cmd;
  uint8_t  flags;
  uint16_t buzzer_freq;
  uint16_t buzzer_ms;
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
  float    imu_quat[4];
  float    imu_gyro[3];
  float    imu_accel[3];
  uint8_t  imu_valid;
  float    battery_voltage;
  uint32_t state_flags;
  uint8_t  left_temp;
  uint8_t  right_temp;
  uint8_t  left_error;
  uint8_t  right_error;
  uint16_t loop_time_us;
  uint16_t crc16;
};

#pragma pack(pop)

// --- [ 4. 패킷 바이트 크기 (컴파일 타임 산출) ] ---
constexpr size_t COMMAND_PACKET_SIZE = sizeof(CommandPacket);
constexpr size_t STATE_PACKET_SIZE   = sizeof(StatePacket);

// --- [ 5. 안전한 메모리 구간 계산 헬퍼 ] ---
// 구조체의 내부 변수가 변경되어도 자동으로 바이트 수를 계산합니다.
constexpr size_t CMD_PAYLOAD_OFFSET = offsetof(CommandPacket, version);
constexpr size_t CMD_PAYLOAD_SIZE   = offsetof(CommandPacket, crc16) - offsetof(CommandPacket, version);

constexpr size_t STATE_PAYLOAD_OFFSET = offsetof(StatePacket, version);
constexpr size_t STATE_PAYLOAD_SIZE   = offsetof(StatePacket, crc16) - offsetof(StatePacket, version);

// --- [ 6. CRC16 유틸리티 함수 (Nibble LUT 최적화) ] ---
inline uint16_t crc16_ccitt(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  static const uint16_t nibble_lut[16] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF
  };

  while (length--) {
    crc ^= static_cast<uint16_t>(*data++) << 8;
    crc = (crc << 4) ^ nibble_lut[crc >> 12];
    crc = (crc << 4) ^ nibble_lut[crc >> 12];
  }
  return crc;
}

inline bool verify_command(const CommandPacket& p) {
  if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 ||
      p.version != VERSION || p.type != TYPE_COMMAND) {
    return false;
  }

  // 매직 넘버 없이 정확한 페이로드 메모리 구간 추출
  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + CMD_PAYLOAD_OFFSET;
  return crc16_ccitt(payload_start, CMD_PAYLOAD_SIZE) == p.crc16;
}

// ★ [추가됨] 수신 상태 패킷 유효성 검증 함수
inline bool verify_state(const StatePacket& p) {
  if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 ||
      p.version != VERSION || p.type != TYPE_STATE) {
    return false;
  }
  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + STATE_PAYLOAD_OFFSET;
  return crc16_ccitt(payload_start, STATE_PAYLOAD_SIZE) == p.crc16;
}


inline void finalize_command(CommandPacket& p) {
  p.header[0] = HEADER_1;
  p.header[1] = HEADER_2;
  p.version   = VERSION;
  p.type      = TYPE_COMMAND;

  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + CMD_PAYLOAD_OFFSET;
  p.crc16 = crc16_ccitt(payload_start, CMD_PAYLOAD_SIZE);
}

inline void finalize_state(StatePacket& p) {
  p.header[0] = HEADER_1;
  p.header[1] = HEADER_2;
  p.version   = VERSION;
  p.type      = TYPE_STATE;

  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + STATE_PAYLOAD_OFFSET;
  p.crc16 = crc16_ccitt(payload_start, STATE_PAYLOAD_SIZE);
}

} // namespace OpenCRProtocol

#endif // TB3_PROTOCOL_V3_HPP
