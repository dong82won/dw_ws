/**
 * @file tb3_protocol_v6.hpp
 * @brief SBC(ROS 2)와 OpenCR 마이크로컨트롤러 간 1Mbps 시리얼 패킷 프로토콜 규격 정의 헤더
 * @details 헤더 동기화 바이트, 5단계 FSM 상태 비트, 바이너리 송수신 구조체 및 CRC16-CCITT 검증 함수 포함
 */

#ifndef OPENCR_HARDWARE__TB3_PROTOCOL_V6_HPP_
#define OPENCR_HARDWARE__TB3_PROTOCOL_V6_HPP_

#include <stdint.h>
#include <stddef.h> // 구조체 내부 멤버 변수의 메모리 바이트 오프셋 계산을 위한 offsetof 매크로

namespace OpenCRProtocol {

// ==========================================================
// [ 1. 공통 헤더 및 프로토콜 식별자 ]
// ==========================================================
constexpr uint8_t HEADER_1     = 0xFF; // 패킷 시작을 알리는 동기화 첫 번째 바이트 (255)
constexpr uint8_t HEADER_2     = 0xFE; // 패킷 시작을 알리는 동기화 두 번째 바이트 (254)
constexpr uint8_t VERSION      = 0x05; // OpenCR 5단계 FSM 전용 프로토콜 버전을 나타내는 버전 코드 (v5.0)
constexpr uint8_t TYPE_COMMAND = 0x01; // SBC -> OpenCR 방향의 제어 명령 패킷 패킷 식별자
constexpr uint8_t TYPE_STATE   = 0x02; // OpenCR -> SBC 방향의 상태 보고 텔레메트리 패킷 식별자

// ==========================================================
// [ 2. 제어 명령 비트 플래그 (Command Flags) ]
// ==========================================================
// SBC(ROS 2)에서 OpenCR로 전송하는 1바이트 제어 명령 비트 마스크
constexpr uint8_t CMD_FLAG_NONE          = 0x00;   // 기본 상태 (특별한 명령 플래그 없음)
constexpr uint8_t CMD_FLAG_ENABLE_MOTION = 1 << 0; // Bit 0: 주행 승인 (STATE_RUN 상태 진입 허가)
constexpr uint8_t CMD_FLAG_EMERGENCY_STOP= 1 << 1; // Bit 1: 비상 정지 요청 (STATE_STOP 상태로 즉시 전환)
constexpr uint8_t CMD_FLAG_CLEAR_FAULT   = 1 << 2; // Bit 2: 에러 복구 요청 (STATE_FAULT 장애 상태 해제)
constexpr uint8_t CMD_FLAG_CALIB_IMU     = 1 << 3; // Bit 3: IMU 영점 재보정 요청 (STATE_BOOT 진입 후 2초 수집)

// ==========================================================
// [ 3. 핵심 5단계 FSM 상태 비트 플래그 (Core State Flags) ]
// ==========================================================
// OpenCR 펌웨어 내 5대 핵심 State Machine의 현재 상태와 1:1로 대응되는 비트 플래그 (32비트)
constexpr uint32_t STATE_FLAG_BOOT  = 1UL << 0; // Bit 0: STATE_BOOT (시스템 초기화 및 IMU 영점 보정)
constexpr uint32_t STATE_FLAG_IDLE  = 1UL << 1; // Bit 1: STATE_IDLE (주행 대기, 다이나믹셀 모터 토크 OFF)
constexpr uint32_t STATE_FLAG_RUN   = 1UL << 2; // Bit 2: STATE_RUN  (정상 주행 동작, 모터 토크 ON)
constexpr uint32_t STATE_FLAG_STOP  = 1UL << 3; // Bit 3: STATE_STOP (안전 제동, 0.3초 감속 완충 구동)
constexpr uint32_t STATE_FLAG_FAULT = 1UL << 4; // Bit 4: STATE_FAULT(통합 장애 발생 및 자가 치유 수행)

// ==========================================================
// [ 4. 진단 및 하드웨어 상태 보조 플래그 (Diagnostic Flags) ]
// ==========================================================
// 로봇의 상태 및 장애 세부 원인을 ROS 2 진단 체계(/diagnostics)에 전달하는 보조 비트
constexpr uint32_t STATE_FLAG_CALIBRATING    = 1UL << 5;  // Bit 5: IMU 자이로 영점 보정 진행 중 상태
constexpr uint32_t STATE_FLAG_COMM_TIMEOUT   = 1UL << 6;  // Bit 6: SBC 시리얼 통신 두절 타임아웃 발생 (> 500ms)
constexpr uint32_t STATE_FLAG_IMU_FAULT      = 1UL << 7;  // Bit 7: IMU 센서 통신 에러 또는 센서 미연결
constexpr uint32_t STATE_FLAG_POWER_FAULT    = 1UL << 8;  // Bit 8: 배터리 전압 저하 위험 차단 발생 (< 11.0V)
constexpr uint32_t STATE_FLAG_POWER_WARN     = 1UL << 9;  // Bit 9: 배터리 전압 경고 수치 감지 (< 11.5V)
constexpr uint32_t STATE_FLAG_MOTOR_FAULT    = 1UL << 10; // Bit 10: 다이나믹셀 모터 레지스터 에러 트리거
constexpr uint32_t STATE_FLAG_DXL_COMM_FAULT = 1UL << 11; // Bit 11: 다이나믹셀 RS-485 버스 통신 에러
constexpr uint32_t STATE_FLAG_DXL_READY      = 1UL << 12; // Bit 12: 다이나믹셀 모터 초기화 및 구동 준비 완료
constexpr uint32_t STATE_FLAG_IMU_VALID      = 1UL << 13; // Bit 13: EEPROM에 저장된 IMU 자이로 오프셋 유효함
constexpr uint32_t STATE_FLAG_MOTION_ENABLED = 1UL << 14; // Bit 14: 모터 토크가 ON되고 실제 이동 명령 처리 중
constexpr uint32_t STATE_FLAG_OVERHEAT       = 1UL << 15; // Bit 15: 다이나믹셀 모터 내부 과열 경고

// ==========================================================
// [ 5. 송수신 바이너리 패킷 구조체 정의 ]
// ==========================================================
// 컴파일러의 자동 바이트 패딩(Structure Padding)을 끄고 메모리를 1바이트 단위로 조밀하게 정렬
#pragma pack(push, 1)

/**
 * @brief SBC -> OpenCR 방향 제어 명령 패킷 구조체 (총 21 바이트)
 */
struct CommandPacket {
  uint8_t  header[2];      // 동기화 헤더 바이트 {0xFF, 0xFE}
  uint8_t  version;        // 프로토콜 버전 (0x05)
  uint8_t  type;           // 패킷 명령어 유형 (0x01: TYPE_COMMAND)
  uint16_t sequence;       // 패킷 카운트 시퀀스 번호 (누락 및 역전 감지용)
  float    left_vel_cmd;   // 좌측 바퀴 목표 속도 [rad/s]
  float    right_vel_cmd;  // 우측 바퀴 목표 속도 [rad/s]
  uint8_t  flags;          // 제어 명령 비트 플래그 (CMD_FLAG_*)
  uint16_t buzzer_freq;    // 부저 울림 주파수 [Hz] (0일 경우 무음)
  uint16_t buzzer_ms;      // 부저 지속 시간 [ms]
  uint16_t crc16;          // 패킷 데이터 검증용 CCITT-CRC16 체크섬
};

/**
 * @brief OpenCR -> SBC 방향 로봇 텔레메트리 상태 보고 패킷 구조체 (총 95 바이트, #pragma pack(1) 기준)
 */
struct StatePacket {
  uint8_t  header[2];       // 동기화 헤더 바이트 {0xFF, 0xFE}
  uint8_t  version;         // 프로토콜 버전 (0x05)
  uint8_t  type;            // 패킷 유형 (0x02: TYPE_STATE)
  uint16_t sequence;        // 패킷 카운트 시퀀스 번호
  uint32_t stamp_ms;        // OpenCR 부팅 후 경과된 시간 [ms]
  float    left_pos;        // 좌측 바퀴 누적 회전 각도 [rad]
  float    right_pos;       // 우측 바퀴 누적 회전 각도 [rad]
  float    left_vel;        // 좌측 바퀴 현재 회전 속도 [rad/s]
  float    right_vel;       // 우측 바퀴 현재 회전 속도 [rad/s]
  float    imu_quat[4];     // IMU 쿼터니언 자세 데이터 {x, y, z, w}
  float    imu_gyro[3];     // IMU 각속도 데이터 {x, y, z} [rad/s]
  float    imu_accel[3];    // IMU 선가속도 데이터 {x, y, z} [m/s^2]
  float    imu_gyro_bias[3];// IMU 자이로 영점 오프셋 측정값 {x, y, z} [rad/s]
  uint8_t  imu_valid;       // IMU 센서 데이터 유효성 (1: 정상, 0: 통신오류)
  float    battery_voltage; // 입력 배터리 측정 전압 [V]
  uint32_t state_flags;     // 시스템 5대 Core FSM 및 진단 비트 플래그 (STATE_FLAG_*)
  uint8_t  left_temp;       // 좌측 다이나믹셀 모터 온도 [°C]
  uint8_t  right_temp;      // 우측 다이나믹셀 모터 온도 [°C]
  uint8_t  left_error;      // 좌측 모터 HW 레지스터 에러 코드
  uint8_t  right_error;     // 우측 모터 HW 레지스터 에러 코드
  uint16_t loop_time_us;    // OpenCR 펌웨어 메인 제어 루프 소요 시간 [us]
  uint16_t crc16;           // 패킷 데이터 검증용 CCITT-CRC16 체크섬
};

// 정렬 상태 복원
#pragma pack(pop)

// ==========================================================
// [ 6. 패킷 크기 및 메모리 오프셋 상수 계산 ]
// ==========================================================
constexpr size_t COMMAND_PACKET_SIZE = sizeof(CommandPacket); // CommandPacket 구조체 크기 (21바이트)
constexpr size_t STATE_PACKET_SIZE   = sizeof(StatePacket);   // StatePacket 구조체 크기 (95바이트)

// CRC16 계산 시 헤더(2바이트)를 제외하고 페이로드 영역만 시작 위치와 크기를 산출
constexpr size_t CMD_PAYLOAD_OFFSET = offsetof(CommandPacket, version);
constexpr size_t CMD_PAYLOAD_SIZE   = offsetof(CommandPacket, crc16) - offsetof(CommandPacket, version);

constexpr size_t STATE_PAYLOAD_OFFSET = offsetof(StatePacket, version);
constexpr size_t STATE_PAYLOAD_SIZE   = offsetof(StatePacket, crc16) - offsetof(StatePacket, version);

// ==========================================================
// [ 7. CRC16 검증 및 무결성 관리 함수 ]
// ==========================================================

/**
 * @brief Nibble(4비트) Look-Up Table 기반 고속 CCITT CRC-16 연산 함수
 * @param data 계산할 데이터의 시작 메모리 주소 포인터
 * @param length 계산할 데이터 길이 (바이트 단위)
 * @return 16비트 검증용 CRC 코드
 */
inline uint16_t crc16_ccitt(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF; // 초기 값 세팅
  // 비트 이동 연산을 단순화하여 연산 속도를 높이는 LUT(Look-Up Table)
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

/**
 * @brief 수신된 CommandPacket의 헤더 동기 바이트 및 CRC16 무결성 검증 함수
 * @param p 검증 대상 명령 패킷
 * @return true(유효함), false(깨진 패킷)
 */
inline bool verify_command(const CommandPacket& p) {
  // 헤더, 버전 및 유형 식별자 일치 여부 확인
  if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 ||
      p.version != VERSION || p.type != TYPE_COMMAND) {
    return false;
  }

  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + CMD_PAYLOAD_OFFSET;
  return crc16_ccitt(payload_start, CMD_PAYLOAD_SIZE) == p.crc16;
}

/**
 * @brief 수신된 StatePacket의 헤더 동기 바이트 및 CRC16 무결성 검증 함수
 * @param p 검증 대상 상태 패킷
 * @return true(유효함), false(깨진 패킷)
 */
inline bool verify_state(const StatePacket& p) {
  if (p.header[0] != HEADER_1 || p.header[1] != HEADER_2 ||
      p.version != VERSION || p.type != TYPE_STATE) {
    return false;
  }
  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + STATE_PAYLOAD_OFFSET;
  return crc16_ccitt(payload_start, STATE_PAYLOAD_SIZE) == p.crc16;
}

/**
 * @brief 송신할 CommandPacket의 헤더 설정 및 CRC16 산출 연산 완료 처리 함수
 * @param p 송신할 명령 패킷 참조체
 */
inline void finalize_command(CommandPacket& p) {
  p.header[0] = HEADER_1;
  p.header[1] = HEADER_2;
  p.version   = VERSION;
  p.type      = TYPE_COMMAND;

  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + CMD_PAYLOAD_OFFSET;
  p.crc16 = crc16_ccitt(payload_start, CMD_PAYLOAD_SIZE);
}

/**
 * @brief 송신할 StatePacket의 헤더 설정 및 CRC16 산출 연산 완료 처리 함수
 * @param p 송신할 상태 패킷 참조체
 */
inline void finalize_state(StatePacket& p) {
  p.header[0] = HEADER_1;
  p.header[1] = HEADER_2;
  p.version   = VERSION;
  p.type      = TYPE_STATE;

  const uint8_t* payload_start = reinterpret_cast<const uint8_t*>(&p) + STATE_PAYLOAD_OFFSET;
  p.crc16 = crc16_ccitt(payload_start, STATE_PAYLOAD_SIZE);
}

} // namespace OpenCRProtocol

#endif // OPENCR_HARDWARE__TB3_PROTOCOL_V6_HPP_
