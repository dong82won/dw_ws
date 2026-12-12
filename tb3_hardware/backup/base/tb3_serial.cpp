#include "tb3_hardware/tb3_serial.hpp"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

namespace tb3_hardware {

TB3Serial::TB3Serial() : fd_(-1), seq_(0) {}

TB3Serial::~TB3Serial() { close_port(); }

bool TB3Serial::open_port(const std::string& port_name) {
  fd_ = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) return false;

  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) return false;

  cfsetospeed(&tty, B1000000);
  cfsetispeed(&tty, B1000000);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
  tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
  tty.c_oflag &= ~OPOST;

  // ★ 완전 넌블로킹(Zero Timeout, Zero Minimum Read) 설정
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) return false;
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void TB3Serial::close_port() {
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

bool TB3Serial::is_open() const { return fd_ >= 0; }

bool TB3Serial::send_command(float left_vel, float right_vel) {
  if (fd_ < 0) return false;

  CommandPacket cmd{};
  cmd.header[0] = HEADER_1;
  cmd.header[1] = HEADER_2;
  cmd.version = VERSION;
  cmd.type = TYPE_COMMAND;
  cmd.sequence = seq_++;
  cmd.left_vel_cmd = left_vel;
  cmd.right_vel_cmd = right_vel;

  finalize_command(cmd);

  ssize_t written = write(fd_, &cmd, sizeof(CommandPacket));
  return written == static_cast<ssize_t>(sizeof(CommandPacket));
}

bool TB3Serial::read_state(StatePacket& state) {
  if (fd_ < 0) return false;

  uint8_t temp_buf[256];
  // 1. usleep 없이 OS 시리얼 버퍼의 모든 데이터를 즉시 읽어옵니다. (지연 시간 0ms)
  ssize_t bytes_read = read(fd_, temp_buf, sizeof(temp_buf));

  if (bytes_read > 0) {
    rx_buffer_.insert(rx_buffer_.end(), temp_buf, temp_buf + bytes_read);
  }

  bool found_valid_packet = false;
  StatePacket latest_state;

  // 2. 버퍼 내 헤더(0xFF 0xFE) 정렬 및 패킷 파싱
  while (rx_buffer_.size() >= STATE_PACKET_SIZE) {
    size_t header_idx = 0;
    bool header_found = false;

    for (; header_idx <= rx_buffer_.size() - STATE_PACKET_SIZE; ++header_idx) {
      if (rx_buffer_[header_idx] == HEADER_1 && rx_buffer_[header_idx + 1] == HEADER_2) {
        header_found = true;
        break;
      }
    }

    if (!header_found) {
      // 28바이트 검사 가능 영역 외 쓰레기 바이트 일괄 정리
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.end() - (STATE_PACKET_SIZE - 1));
      break;
    }

    // 헤더 이전 정렬 불량 바이트 제거
    if (header_idx > 0) {
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + header_idx);
    }

    StatePacket temp_state;
    std::memcpy(&temp_state, rx_buffer_.data(), STATE_PACKET_SIZE);

    if (verify_state(temp_state)) {
      latest_state = temp_state;
      found_valid_packet = true;
      // 정상 검증된 패킷 제거 후, 뒤에 더 최신 패킷이 남아있는지 루프 계속 순회
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + STATE_PACKET_SIZE);
    } else {
      // CRC 깨짐 시 헤더 첫 바이트를 날려 다음 패킷 재탐색 유도
      rx_buffer_.erase(rx_buffer_.begin());
    }
  }

  // 메모리 안전 비정상 대형 버퍼 초기화
  if (rx_buffer_.size() > 1024) {
    rx_buffer_.clear();
  }

  // 3. 가장 최신 유효 패킷 반환 후 즉시 리턴
  if (found_valid_packet) {
    state = latest_state;
    return true;
  }

  return false;
}

} // namespace tb3_hardware
