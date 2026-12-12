#include "tb3_hardware/tb3_kernel_serial.hpp"
#include <iostream>
#include <sys/ioctl.h>
#include "rclcpp/rclcpp.hpp"

namespace tb3_hardware {

TB3Serial::TB3Serial() : serial_(io_service_), cmd_sequence_(0) {}

TB3Serial::~TB3Serial() {
  close_port();
}

bool TB3Serial::open_port(const std::string& port_name) {
  try {
    serial_.open(port_name);
    serial_.set_option(boost::asio::serial_port_base::baud_rate(1000000));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));
    return true;
  } catch (boost::system::system_error& e) {
    return false;
  }
}

void TB3Serial::close_port() {
  if (serial_.is_open()) {
    serial_.close();
  }
}

bool TB3Serial::is_open() const {
  return serial_.is_open();
}

void TB3Serial::send_command(float left_vel, float right_vel, uint16_t buzzer_freq, uint16_t buzzer_ms, uint8_t flags) {
  if (!is_open()) return;

  OpenCRProtocol::CommandPacket cmd{};
  cmd.header[0] = OpenCRProtocol::HEADER_1;
  cmd.header[1] = OpenCRProtocol::HEADER_2;
  cmd.version = OpenCRProtocol::VERSION;
  cmd.type = OpenCRProtocol::TYPE_COMMAND;
  cmd.sequence = cmd_sequence_++;

  cmd.left_vel_cmd = left_vel;
  cmd.right_vel_cmd = right_vel;
  cmd.flags = flags;
  cmd.aux_cmd = 0;
  cmd.buzzer_freq = buzzer_freq;
  cmd.buzzer_ms = buzzer_ms;

  OpenCRProtocol::finalize_command(cmd);

  boost::system::error_code ec;
  boost::asio::write(serial_, boost::asio::buffer(&cmd, sizeof(cmd)), ec);

  if (ec) {
    close_port();
  }
}

bool TB3Serial::read_state(OpenCRProtocol::StatePacket& state) {
  if (!serial_.is_open()) return false;

  int available_bytes = 0;
  if (ioctl(serial_.native_handle(), FIONREAD, &available_bytes) < 0) {
    close_port();
    return false;
  }

  if (available_bytes <= 0) {
    return false;
  }

  size_t available = static_cast<size_t>(available_bytes);

  boost::system::error_code ec;
  std::vector<uint8_t> buf(available);
  serial_.read_some(boost::asio::buffer(buf), ec);

  if (ec) {
    close_port();
    return false;
  }

  rx_buffer_.insert(rx_buffer_.end(), buf.begin(), buf.end());
  bool valid_packet_found = false;

  while (rx_buffer_.size() >= OpenCRProtocol::STATE_PACKET_SIZE) {
    auto it = rx_buffer_.begin();
    while (it != rx_buffer_.end() - 1) {
      if (*it == OpenCRProtocol::HEADER_1 && *(it + 1) == OpenCRProtocol::HEADER_2) {
        break;
      }
      ++it;
    }

    if (it != rx_buffer_.begin()) {
      rx_buffer_.erase(rx_buffer_.begin(), it);
    }

    if (rx_buffer_.size() < OpenCRProtocol::STATE_PACKET_SIZE) {
      break;
    }

    OpenCRProtocol::StatePacket temp_state;
    std::memcpy(&temp_state, rx_buffer_.data(), OpenCRProtocol::STATE_PACKET_SIZE);

    if (OpenCRProtocol::verify_state(temp_state)) {
      state = temp_state;
      valid_packet_found = true;
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + OpenCRProtocol::STATE_PACKET_SIZE);
    } else {
      rx_buffer_.erase(rx_buffer_.begin());
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("TB3Serial"), steady_clock, 1000,
                           "⚠️ [Serial Drop] Corrupted packet received (CRC mismatch). Dropping and resyncing...");
    }
  }

  return valid_packet_found;
}

} // namespace tb3_hardware
