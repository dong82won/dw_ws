#ifndef TB3_HARDWARE__TB3_SERIAL_HPP_
#define TB3_HARDWARE__TB3_SERIAL_HPP_

#include <string>
#include <vector>  
#include "tb3_hardware/tb3_mini_protocol.hpp"

namespace tb3_hardware {

class TB3Serial {
public:
  TB3Serial();
  ~TB3Serial();

  bool open_port(const std::string& port_name);
  void close_port();
  bool is_open() const;

  bool send_command(float left_vel, float right_vel);
  bool read_state(StatePacket& state);

private:
  int fd_;
  uint16_t seq_;
  std::vector<uint8_t> rx_buffer_; // ★ 수신 버퍼 추가
};

} // namespace tb3_hardware
#endif
