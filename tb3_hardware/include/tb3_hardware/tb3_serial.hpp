#ifndef TB3_HARDWARE__TB3_SERIAL_HPP_
#define TB3_HARDWARE__TB3_SERIAL_HPP_

#include <string>
#include <vector>
#include <boost/asio.hpp>

// ★ 최신 v5 프로토콜 헤더 참조
#include "tb3_hardware/tb3_protocol_v5.hpp"

namespace tb3_hardware {

class TB3Serial {
public:
  TB3Serial();
  ~TB3Serial();

  bool open_port(const std::string& port_name);
  void close_port();
  bool is_open() const;

  void send_command(float left_vel, float right_vel,
                    uint16_t buzzer_freq = 0,
                    uint16_t buzzer_ms = 0,
                    uint8_t flags = OpenCRProtocol::CMD_FLAG_NONE);

  bool read_state(OpenCRProtocol::StatePacket& state);

private:
  boost::asio::io_service io_service_;
  boost::asio::serial_port serial_;
  std::vector<uint8_t> rx_buffer_;
  uint16_t cmd_sequence_{0};
};

} // namespace tb3_hardware

#endif // TB3_HARDWARE__TB3_SERIAL_HPP_
