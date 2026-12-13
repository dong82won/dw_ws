/**
 * @file opencr_hardware_interface.hpp
 * @brief ros2_control SystemInterface 상속 클래스 선언 헤더
 * @details 100Hz 실시간 제어 루프, Thread-safe atomic 플래그, ROS 2 토픽/서비스 인터페이스 포함
 */

#ifndef OPENCR_HARDWARE__OPENCR_HARDWARE_INTERFACE_HPP_
#define OPENCR_HARDWARE__OPENCR_HARDWARE_INTERFACE_HPP_

#include <atomic> // 멀티스레드 환경에서 데이터 락(Lock) 없이 안전한 C++ 원자적 타입
#include <memory>
#include <string>
#include <vector>

// ros2_control 하드웨어 인터페이스 필수 헤더
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"

// ROS 2 표준 센서 및 상태 메시지/서비스 헤더
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "opencr_hardware/tb3_protocol_v6.hpp"
#include "opencr_hardware/opencr_serial.hpp"

namespace opencr_hardware {

/**
 * @class OpenCRHardwareInterface
 * @brief OpenCR 5-Core FSM 기반 Best-in-Class ros2_control SystemInterface 구현체
 */
class OpenCRHardwareInterface : public hardware_interface::SystemInterface {
public:
  // ros2_control 라이프사이클(Lifecycle) 콜백 메서드 재정의
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  // 관절 상태(State) 및 제어 명령(Command) 인터페이스 포인터 내보내기 메서드
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  // 100Hz 실시간 제어 루프 수신/송신 메서드
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // 시리얼 통신 드라이버 및 포트 경로
  OpenCRSerial serial_;
  std::string port_name_;

  // 내부 독립 ROS 2 노드 및 서비스/서브스크라이버 핸들
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calib_srv_; // IMU 캘리브레이션 서비스
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_; // 장애 복구 서비스

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_; // E-STOP 서브스크라이버
  rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr buzzer_sub_; // 부저 서브스크라이버

  // ROS 2 텔레메트리 퍼블리셔들
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr state_flags_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr motor_temp_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr motor_error_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr loop_time_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

  // 🚀 [Real-Time 스레드 세이프] 비동기 비블로킹(Lock-free) atomic 플래그 변수
  std::atomic<bool> request_calib_{false};       // IMU 캘리브레이션 요청 비동기 플래그
  std::atomic<bool> request_reset_{false};       // Clear Fault 장애 해제 요청 플래그
  std::atomic<bool> estop_active_{false};        // E-STOP 비상 정지 상태 플래그
  std::atomic<bool> trigger_startup_beep_{true}; // 부팅 알림음 1회 트리거 플래그

  std::atomic<uint16_t> custom_buzzer_freq_{0};  // 사용자 지정 부저 주파수
  std::atomic<uint16_t> custom_buzzer_ms_{0};    // 사용자 지정 부저 울림 시간

  // 시리얼 통신 재연결 및 FSM 모니터링 관리 변수
  bool is_connected_{true};
  double last_reconnect_time_sec_{0.0};
  uint32_t previous_fsm_state_{0xFFFFFFFF};

  // 주행 승인(ENABLE_MOTION) 무장 상태: on_activate ~ on_deactivate 동안 true
  bool enabled_{false};
  // 마지막으로 유효한 StatePacket을 받은 ROS 시각 [s] (0이면 아직 수신 없음)
  double last_valid_state_sec_{0.0};
  // 펌웨어 부팅 후 경과 시간(stamp_ms) 역전 감지용: 펌웨어 재부팅 시 엔코더 영점 재설정
  uint32_t last_fw_stamp_ms_{0};
  bool have_fw_stamp_{false};
  // 바퀴 속도 명령 상한 [rad/s] (URDF command_interface max 값, 파싱 실패 시 6.0)
  double max_wheel_vel_{6.0};

  // ros2_control 관절 명령 & 상태 메모리 버퍼
  double left_cmd_{0.0};  // 좌측 바퀴 속도 명령 [rad/s]
  double right_cmd_{0.0}; // 우측 바퀴 속도 명령 [rad/s]
  double left_pos_{0.0};  // 좌측 바퀴 측정 위치 [rad]
  double right_pos_{0.0}; // 우측 바퀴 측정 위치 [rad]
  double left_vel_{0.0};  // 좌측 바퀴 측정 속도 [rad/s]
  double right_vel_{0.0}; // 우측 바퀴 측정 속도 [rad/s]

  // 엔코더 영점 오프셋 및 최초 읽기 감지 변수
  double left_offset_{0.0};
  double right_offset_{0.0};
  bool initial_read_{true};
};

} // namespace opencr_hardware

#endif // OPENCR_HARDWARE__OPENCR_HARDWARE_INTERFACE_HPP_
