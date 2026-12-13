/**
 * @file opencr_serial.cpp
 * @brief Boost.Asio 시리얼 통신 구현체 (1Mbps 보드레이트 설정, CRC 검증 및 재동기화)
 */

#include "opencr_hardware/opencr_serial.hpp"
#include <cstring>  // std::memcpy
#include <iostream>
#include <sys/ioctl.h> // Linux 시리얼 I/O 버퍼 크기 조회를 위한 ioctl 헤더
#include "rclcpp/rclcpp.hpp"

namespace opencr_hardware {

// 생성자: io_service_ 인스턴스를 serial_ 객체로 초기화하고 시퀀스를 0으로 세팅
OpenCRSerial::OpenCRSerial() : serial_(io_service_), cmd_sequence_(0) {}

// 소멸자: 클래스 파괴 시 열려있는 시리얼 포트를 안전하게 닫음
OpenCRSerial::~OpenCRSerial() {
  close_port();
}

/**
 * @brief 시리얼 포트를 열고 1,000,000 bps (1Mbps), 8N1 설정 적용
 */
bool OpenCRSerial::open_port(const std::string& port_name) {
  try {
    serial_.open(port_name);
    // 통신 속도 1Mbps (OpenCR 펌웨어 보드레이트와 일치)
    serial_.set_option(boost::asio::serial_port_base::baud_rate(1000000));
    // 데이터 비트 8 비트
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    // 정지 비트 1 비트
    serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    // 패리티 비트 없음
    serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    // 흐름 제어 없음
    serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));
    return true;
  } catch (const boost::system::system_error&) {
    return false; // 포트가 없거나 권한 부족 시 예외 처리
  }
}

// 시리얼 포트 닫기
void OpenCRSerial::close_port() {
  if (serial_.is_open()) {
    boost::system::error_code ec;
    serial_.close(ec);
  }
}

// 시리얼 포트 오픈 여부 검사
bool OpenCRSerial::is_open() const {
  return serial_.is_open();
}

/**
 * @brief OpenCR로 명령 패킷(CommandPacket)을 생성하여 시리얼 라인으로 전송
 */
void OpenCRSerial::send_command(float left_vel, float right_vel, uint16_t buzzer_freq, uint16_t buzzer_ms, uint8_t flags) {
  if (!is_open()) return;

  OpenCRProtocol::CommandPacket cmd{};
  cmd.sequence = cmd_sequence_++; // 송신 시퀀스 1 증가
  cmd.left_vel_cmd = left_vel;
  cmd.right_vel_cmd = right_vel;
  cmd.flags = flags;
  cmd.buzzer_freq = buzzer_freq;
  cmd.buzzer_ms = buzzer_ms;

  // 헤더 작성 및 CRC-16 계산 완료
  OpenCRProtocol::finalize_command(cmd);

  boost::system::error_code ec;
  // Boost.Asio를 통해 21바이트 동기 쓰기(write) 수행
  boost::asio::write(serial_, boost::asio::buffer(&cmd, sizeof(cmd)), ec);

  // 시리얼 쓰기 중 에러 발생 시 포트를 닫아 다음 루프에서 재연결 유도
  if (ec) {
    static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("OpenCRSerial"), steady_clock, 1000,
                         "⚠️ [Serial Write] 명령 패킷 전송 실패: %s (포트 재연결 대기)", ec.message().c_str());
    close_port();
  }
}

/**
 * @brief 시리얼 커널 버퍼에서 바이트를 읽어 동기화 헤더(0xFF, 0xFE)를 찾고 CRC16 검증을 거쳐 StatePacket을 복원
 */
bool OpenCRSerial::read_state(OpenCRProtocol::StatePacket& state) {
  if (!serial_.is_open()) return false;

  // 1. Linux 커널 시리얼 수신 버퍼에 현재 가용한 바이트 수가 몇 바이트인지 ioctl로 조회
  int available_bytes = 0;
  if (ioctl(serial_.native_handle(), FIONREAD, &available_bytes) < 0) {
    close_port();
    return false;
  }

  // 가용 데이터가 없으면 즉시 종료
  if (available_bytes <= 0) return false;

  // 2. 가용 바이트를 읽어와 수신 링 버퍼(rx_buffer_) 끝에 누적(insert)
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

  // 3. 누적 버퍼 크기가 최소 패킷 크기(STATE_PACKET_SIZE, 95바이트) 이상인 동안 슬라이딩 파싱 처리
  while (rx_buffer_.size() >= OpenCRProtocol::STATE_PACKET_SIZE) {
    // 3-1. 동기화 헤더 {0xFF, 0xFE} 위치 탐색
    auto it = rx_buffer_.begin();
    while (it != rx_buffer_.end() - 1) {
      if (*it == OpenCRProtocol::HEADER_1 && *(it + 1) == OpenCRProtocol::HEADER_2) {
        break; // 헤더 발견 시 탈출
      }
      ++it;
    }

    // 3-2. 헤더 이전의 쓰레기(Garbage) 바이트들은 버퍼에서 잘라내어 버림
    if (it != rx_buffer_.begin()) {
      rx_buffer_.erase(rx_buffer_.begin(), it);
    }

    // 버퍼 크기가 STATE_PACKET_SIZE 미만으로 줄어들면 다음 수신 시점까지 대기
    if (rx_buffer_.size() < OpenCRProtocol::STATE_PACKET_SIZE) {
      break;
    }

    // 3-3. STATE_PACKET_SIZE 바이트 임시 구조체 복사 및 CRC16 검증
    OpenCRProtocol::StatePacket temp_state;
    std::memcpy(&temp_state, rx_buffer_.data(), OpenCRProtocol::STATE_PACKET_SIZE);

    if (OpenCRProtocol::verify_state(temp_state)) {
      // ✅ CRC 검증 성공: 최종 파싱 결과로 채우고 버퍼에서 해당 패킷만큼 삭제
      state = temp_state;
      valid_packet_found = true;
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + OpenCRProtocol::STATE_PACKET_SIZE);
    } else {
      // ❌ CRC 검증 실패 (데이터 깨짐): 맨 앞 1바이트만 버리고 다음 동기화 헤더 재탐색
      rx_buffer_.erase(rx_buffer_.begin());
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      // 1초 간격으로 스로틀링(Throttling) 경고 출력
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("OpenCRSerial"), steady_clock, 1000,
                          "⚠️ [Serial Drop] Corrupted packet received (CRC mismatch). Resyncing...");
    }
  }

  return valid_packet_found;
}

} // namespace opencr_hardware
