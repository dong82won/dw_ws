#ifndef OPENCR_CORE_PROTOCOL_H
#define OPENCR_CORE_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

namespace OpenCRProtocol {

  // --- [ 1. 공통 헤더 및 버전 상계 ] ---
  constexpr uint8_t HEADER_1     = 0xFF; //
  constexpr uint8_t HEADER_2     = 0xFE; //
  constexpr uint8_t VERSION      = 0x03; //[cite: 7, 8]
  constexpr uint8_t TYPE_COMMAND = 0x01; //[cite: 7, 8]
  constexpr uint8_t TYPE_STATE   = 0x02; //[cite: 7, 8]

  // --- [ 2. 제어 명령 플래그 (CommandPacket.flags) ] ---
  constexpr uint8_t CMD_FLAG_NONE          = 0x00;
  constexpr uint8_t CMD_FLAG_ENABLE_MOTION = 1 << 0; // 주행 허용
  constexpr uint8_t CMD_FLAG_EMERGENCY_STOP= 1 << 1; // 비상 정지 (E-Stop)
  constexpr uint8_t CMD_FLAG_CLEAR_FAULT   = 1 << 2; // 결함 해제 요청
  constexpr uint8_t CMD_FLAG_DXL_PWR_RESET = 1 << 3; // 모터 전원 리셋 요청

  // --- [ 3. 시스템 상태 플래그 (StatePacket.state_flags) ] ---
  constexpr uint32_t STATE_FLAG_INIT           = 1UL << 0;  //
  constexpr uint32_t STATE_FLAG_NORMAL         = 1UL << 1;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_WARNING        = 1UL << 2;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_EMERGENCY      = 1UL << 3;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_RECOVERY       = 1UL << 4;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_COMM_TIMEOUT   = 1UL << 5;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_IMU_FAULT      = 1UL << 6;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_POWER_FAULT    = 1UL << 7;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_MOTOR_FAULT    = 1UL << 8;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_ESTOP          = 1UL << 9;  //[cite: 7]
  constexpr uint32_t STATE_FLAG_DXL_READY      = 1UL << 10; //[cite: 7]
  constexpr uint32_t STATE_FLAG_IMU_VALID      = 1UL << 11; //[cite: 7]
  constexpr uint32_t STATE_FLAG_MOTION_ENABLED = 1UL << 12; //[cite: 7]

  // --- [ 4. 패킷 바이트 크기 정의 ] ---
  constexpr size_t COMMAND_PACKET_SIZE = 22;
  constexpr size_t STATE_PACKET_SIZE   = 83;

  #pragma pack(push, 1)

  // --- PC -> OpenCR 명령 패킷 (22 Bytes) ---
  struct CommandPacket {
    uint8_t  header[2];      // HEADER_1, HEADER_2[cite: 7, 8]
    uint8_t  version;        // VERSION[cite: 7, 8]
    uint8_t  type;           // TYPE_COMMAND[cite: 7, 8]
    uint16_t sequence;       // 패킷 시퀀스 번호[cite: 7, 8]
    float    left_vel_cmd;   // 좌측 목표 속도 (rad/s)[cite: 7, 8]
    float    right_vel_cmd;  // 우측 목표 속도 (rad/s)[cite: 7, 8]
    uint8_t  flags;          // 제어 명령 플래그 (E-Stop, Fault Clear 등)[cite: 7]
    uint8_t  aux_cmd;        // LED 모드 / 주행 프로파일[cite: 7]
    uint16_t buzzer_freq;    // 부저 주파수 (Hz)[cite: 7]
    uint16_t buzzer_ms;      // 부저 작동 시간 (ms)[cite: 7]
    uint16_t crc16;          // CCITT-16 CRC[cite: 7, 8]
  };

  // --- OpenCR -> PC 상태 패킷 (83 Bytes) ---
  struct StatePacket {
    uint8_t  header[2];      // HEADER_1, HEADER_2[cite: 7, 8]
    uint8_t  version;        // VERSION[cite: 7, 8]
    uint8_t  type;           // TYPE_STATE[cite: 7, 8]
    uint16_t sequence;       // 패킷 시퀀스 번호[cite: 7, 8]
    uint32_t stamp_ms;       // 부팅 후 타임스탬프 (ms)[cite: 7, 8]

    // 1. 엔코더 피드백
    float    left_pos;       // 좌측 바퀴 누적 위치 (rad)[cite: 7, 8]
    float    right_pos;      // 우측 바퀴 누적 위치 (rad)[cite: 7, 8]
    float    left_vel;       // 좌측 바퀴 현재 속도 (rad/s)[cite: 7, 8]
    float    right_vel;      // 우측 바퀴 현재 속도 (rad/s)[cite: 7, 8]

    // 2. IMU 9축 데이터
    float    imu_quat[4];    // 쿼터니언 [qx, qy, qz, qw][cite: 7]
    float    imu_gyro[3];    // 각속도 [gx, gy, gz] (rad/s)[cite: 7]
    float    imu_accel[3];   // 선가속도 [ax, ay, az] (m/s^2)[cite: 7]
    uint8_t  imu_valid;      // IMU 유효성 (1: 정상, 0: 오류)[cite: 7]

    // 3. 하드웨어 진단 및 상태
    float    battery_voltage;// 입력 배터리 전압 (V)[cite: 7]
    uint32_t state_flags;    // FSM 상태 및 비상 상태 플래그[cite: 7]
    uint8_t  left_temp;      // 좌측 모터 온도 (°C)[cite: 7]
    uint8_t  right_temp;     // 우측 모터 온도 (°C)[cite: 7]
    uint8_t  left_error;     // 좌측 모터 에러 코드[cite: 7]
    uint8_t  right_error;    // 우측 모터 에러 코드[cite: 7]
    uint16_t loop_time_us;   // OpenCR 메인 제어 루프 소요 시간 (us)[cite: 7]

    uint16_t crc16;          // CCITT-16 CRC[cite: 7, 8]
  };

  #pragma pack(pop)

  static_assert(sizeof(CommandPacket) == COMMAND_PACKET_SIZE, "CommandPacket Size Mismatch"); //[cite: 8]
  static_assert(sizeof(StatePacket) == STATE_PACKET_SIZE, "StatePacket Size Mismatch");     //[cite: 8]

  // --- [ 5. CRC16 검증 및 유틸리티 함수 ] ---
  inline uint16_t crc16_ccitt(const uint8_t* data, size_t length){ //[cite: 8]
    uint16_t crc = 0xFFFF; //[cite: 8]
    while (length--) { //[cite: 8]
      crc ^= static_cast<uint16_t>(*data++) << 8; //[cite: 8]
      for (uint8_t i = 0; i < 8; ++i) { //[cite: 8]
        crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) //[cite: 8]
                            : static_cast<uint16_t>(crc << 1); //[cite: 8]
      }
    }
    return crc; //[cite: 8]
  }

  inline bool verify_command(const CommandPacket& p){ //[cite: 8]
    if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 || p.version != VERSION || p.type != TYPE_COMMAND) return false; //[cite: 8]
    uint16_t crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(CommandPacket) - 4); //[cite: 8]
    return crc == p.crc16; //[cite: 8]
  }

  inline bool verify_state(const StatePacket& p){
    if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 || p.version != VERSION || p.type != TYPE_STATE) return false;
    uint16_t crc = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(StatePacket) - 4);
    return crc == p.crc16;
  }

  inline void finalize_command(CommandPacket& p){
    p.crc16 = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(CommandPacket) - 4);
  }

  inline void finalize_state(StatePacket& p){ //[cite: 8]
    p.crc16 = crc16_ccitt(reinterpret_cast<const uint8_t*>(&p) + 2, sizeof(StatePacket) - 4); //[cite: 8]
  }

} // namespace OpenCRProtocol
#endif // TB3_HARDWARE__TB3_CORE_PROTOCOL_HPP_
