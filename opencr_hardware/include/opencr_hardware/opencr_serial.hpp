/**
 * @file opencr_serial.hpp
 * @brief Boost.Asio 기반 시리얼 포트 입출력 클래스 선언 헤더
 * @details 1Mbps 속도의 시리얼 통신 오픈, 수신 버퍼 슬라이딩 윈도우 처리 기능 제공
 */

#ifndef OPENCR_HARDWARE__OPENCR_SERIAL_HPP_
#define OPENCR_HARDWARE__OPENCR_SERIAL_HPP_

#include <string>
#include <vector>
#include <boost/asio.hpp> // C++ 대표 비동기 입출력 라이브러리 Boost.Asio 헤더

#include "opencr_hardware/tb3_protocol_v6.hpp"

namespace opencr_hardware {

class OpenCRSerial {
public:
  OpenCRSerial();  // 생성자
  ~OpenCRSerial(); // 소멸자 (포트 자동 해제)

  /**
   * @brief 지정된 Udev 포트 경로로 시리얼 통신을 오픈하고 1Mbps로 옵션 설정
   * @param port_name 시리얼 디바이스 포트 경로 (예: "/dev/ttyOpenCR")
   * @return true(성공), false(오픈 실패)
   */
  bool open_port(const std::string& port_name);

  void close_port();    // 시리얼 포트 닫기
  bool is_open() const; // 포트 오픈 상태 반환

  /**
   * @brief OpenCR로 제어 명령 패킷(CommandPacket) 전송
   * @param left_vel 좌측 바퀴 속도 [rad/s]
   * @param right_vel 우측 바퀴 속도 [rad/s]
   * @param buzzer_freq 부저 주파수 [Hz]
   * @param buzzer_ms 부저 울림 시간 [ms]
   * @param flags 제어 비트 플래그 (CMD_FLAG_*)
   */
  void send_command(float left_vel, float right_vel,
                    uint16_t buzzer_freq = 0,
                    uint16_t buzzer_ms = 0,
                    uint8_t flags = OpenCRProtocol::CMD_FLAG_NONE);

  /**
   * @brief 수신 버퍼에서 유효한 StatePacket 구조체를 추출하여 파싱
   * @param state 파싱 결과를 담을 StatePacket 참조체
   * @return true(유효 패킷 파싱 성공), false(데이터 부족 또는 CRC 에러)
   */
  bool read_state(OpenCRProtocol::StatePacket& state);

private:
  boost::asio::io_service io_service_;   // Boost.Asio I/O 서비스 서비스 객체
  boost::asio::serial_port serial_;      // Boost.Asio 시리얼 포트 핸들 객체
  std::vector<uint8_t> rx_buffer_;        // 조각나서 들어오는 시리얼 바이트를 모아두는 바이트 수신 버퍼
  uint16_t cmd_sequence_{0};             // 송신 시퀀스 증가 카운터 변수
};

} // namespace opencr_hardware

#endif // OPENCR_HARDWARE__OPENCR_SERIAL_HPP_
