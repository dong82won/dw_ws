#ifndef TB3_HARDWARE__TB3_CORE_SERIAL_HPP_
#define TB3_HARDWARE__TB3_CORE_SERIAL_HPP_

#include <string>
#include <vector>
#include <boost/asio.hpp>
#include "tb3_core_protocol.hpp" // 22/83 Bytes 확장 프로토콜 헤더

namespace tb3_hardware {

  class TB3Serial {
    public:
      TB3Serial();
      ~TB3Serial();

      bool open_port(const std::string& port_name);
      void close_port();
      bool is_open() const; // ★ 추가: 포트 연결 상태 확인

      // 22 Bytes 명령 전송 (부저 주파수 및 시간 매개변수 추가)
      // ★ 부저 제어 및 E-STOP 플래그 기본값이 반영된 명령 전송 메서드
      void send_command(float left_vel, float right_vel,
                      uint16_t buzzer_freq = 0,
                      uint16_t buzzer_ms = 0,
                      uint8_t flags = OpenCRProtocol::CMD_FLAG_NONE);

      // 83 Bytes 상태 수신 (논블로킹 링버퍼 파싱)
      bool read_state(OpenCRProtocol::StatePacket& state);

    private:
      boost::asio::io_service io_service_;
      boost::asio::serial_port serial_;
      std::vector<uint8_t> rx_buffer_;
      uint16_t cmd_sequence_;
    };
  } // namespace tb3_hardware

#endif // TB3_HARDWARE__TB3_SERIAL_HPP_
