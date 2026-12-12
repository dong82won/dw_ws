#ifndef TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_
#define TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_

#include <vector>
#include <string>
#include <memory>

// ros2_control 필수 헤더
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

// ROS 2 메시지 헤더 추가
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_msgs/msg/float32.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "std_msgs/msg/u_int16_multi_array.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp" // 🚀 추가: 모터 온도 및 에러 퍼블리시용
#include "std_msgs/msg/u_int16.hpp"             // 🚀 추가: 루프 타임 퍼블리시용
#include "diagnostic_msgs/msg/diagnostic_array.hpp" // 🚀 추가: ROS 2 표준 진단 메시지

#include "tb3_hardware/tb3_serial.hpp"

namespace tb3_hardware {

class TB3HardwareInterface : public hardware_interface::SystemInterface {
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  TB3Serial serial_;
  std::string port_name_;

  // 내부 통신용 노드 및 서브스크라이버/퍼블리셔
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;

  // 🚀 [추가 1] 제어용 서비스 및 토픽
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calib_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr buzzer_sub_;

  // 🚀 [추가 2] 제어 명령을 write() 함수로 전달하기 위한 내부 플래그 변수
  bool request_calib_ = false;
  bool request_reset_ = false;
  uint16_t custom_buzzer_freq_ = 0;
  uint16_t custom_buzzer_ms_ = 0;

  // ★ 하드웨어 텔레메트리 퍼블리셔 추가
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr state_flags_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  // 상태 관리 및 제어 변수
  bool estop_active_ = false;
  double last_reconnect_time_sec_ = 0.0;
  bool is_connected_ = true;
  uint32_t previous_fsm_state_ = 0xFFFFFFFF;
  bool trigger_startup_beep_ = false;

  // 바퀴 제어 인터페이스 변수
  double left_cmd_ = 0.0;
  double right_cmd_ = 0.0;

  double left_pos_ = 0.0;
  double right_pos_ = 0.0;
  double left_vel_ = 0.0;
  double right_vel_ = 0.0;

  double left_offset_ = 0.0;
  double right_offset_ = 0.0;
  bool initial_read_ = true;

  // 🚀 [추가 데이터 퍼블리셔 변수 선언]
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr motor_temp_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr motor_error_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr loop_time_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

};

} // namespace tb3_hardware

#endif // TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_
