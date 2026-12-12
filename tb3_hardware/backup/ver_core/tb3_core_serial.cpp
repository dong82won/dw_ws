#include "tb3_hardware/tb3_core_serial.hpp"
#include <iostream>
#include <sys/ioctl.h> // ioctl 및 FIONREAD 사용을 위한 헤더 추가
#include "rclcpp/rclcpp.hpp" // ★ 로거를 사용하기 위한 헤더 추가

namespace tb3_hardware {

// (생성자, 소멸자, open_port, close_port, is_open, send_command 함수는 기존과 완벽히 동일하므로 생략 없이 기존 코드 유지)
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

  // 비상 정지나 기타 플래그가 오작동하지 않도록 명시적 초기화
  // cmd.flags = OpenCRProtocol::CMD_FLAG_NONE;
  cmd.flags = flags; // ★ E-STOP 플래그 반영

  cmd.aux_cmd = 0;

  // ★ 외부에서 전달된 부저 제어 값 반영
  cmd.buzzer_freq = buzzer_freq;
  cmd.buzzer_ms = buzzer_ms;

  OpenCRProtocol::finalize_command(cmd);

  boost::system::error_code ec;
  boost::asio::write(serial_, boost::asio::buffer(&cmd, sizeof(cmd)), ec);

  // ★ 추가: 쓰기 에러 발생 시(USB 뽑힘 등) 포트 강제 종료
  if (ec) {
    close_port();
  }
}

bool TB3Serial::read_state(OpenCRProtocol::StatePacket& state) {
  if (!serial_.is_open()) return false;

  // 운영체제 네이티브 핸들을 사용하여 수신 버퍼의 데이터 크기 확인
  int available_bytes = 0;

  // ★ 수정: ioctl 실패 시 에러로 간주하여 포트 종료
  if (ioctl(serial_.native_handle(), FIONREAD, &available_bytes) < 0) {
    close_port();
    return false;
  }

  if (available_bytes <= 0) {
    return false; // 수신 대기 중인 데이터 없음
  }

  size_t available = static_cast<size_t>(available_bytes);

  boost::system::error_code ec;
  std::vector<uint8_t> buf(available);
  serial_.read_some(boost::asio::buffer(buf), ec);

  // ★ 추가: 읽기 에러 발생 시 포트 강제 종료
  if (ec) {
    close_port();
    return false;
  }

  // 수신된 데이터를 내부 링 버퍼에 추가
  rx_buffer_.insert(rx_buffer_.end(), buf.begin(), buf.end());
  bool valid_packet_found = false;

  // 버퍼에 83 Bytes(상태 패킷 크기) 이상 쌓여있을 때 패킷 파싱 시도
  while (rx_buffer_.size() >= OpenCRProtocol::STATE_PACKET_SIZE) {
    // 헤더(0xFF, 0xFE) 찾기
    auto it = rx_buffer_.begin();
    while (it != rx_buffer_.end() - 1) {
      if (*it == OpenCRProtocol::HEADER_1 && *(it + 1) == OpenCRProtocol::HEADER_2) {
        break;
      }
      ++it;
    }

    // 쓰레기 데이터(헤더 이전 값) 폐기
    if (it != rx_buffer_.begin()) {
      rx_buffer_.erase(rx_buffer_.begin(), it);
    }

    // 쓰레기를 지운 후 남은 버퍼가 83 Bytes가 안 되면 다음 수신 대기
    if (rx_buffer_.size() < OpenCRProtocol::STATE_PACKET_SIZE) {
      break;
    }

    OpenCRProtocol::StatePacket temp_state;
    std::memcpy(&temp_state, rx_buffer_.data(), OpenCRProtocol::STATE_PACKET_SIZE);

    // CRC 검증 성공 시 패킷 적용
    if (OpenCRProtocol::verify_state(temp_state)) {
      state = temp_state;
      valid_packet_found = true;
      // 파싱 완료된 패킷 데이터를 버퍼에서 삭제
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + OpenCRProtocol::STATE_PACKET_SIZE);
    } else {
      // CRC 실패 시 첫 바이트(0xFF) 하나만 날리고 다음 헤더부터 다시 검색
      rx_buffer_.erase(rx_buffer_.begin());

      // ★ 추가: CRC 에러 시 로깅 (1초에 최대 1번만 출력하여 스팸 방지)
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("TB3Serial"), steady_clock, 1000,
                          "⚠️ [Serial Drop] Corrupted packet received (CRC mismatch). Dropping and resyncing...");
    }
  }

  return valid_packet_found;
}

} // namespace tb3_hardware
