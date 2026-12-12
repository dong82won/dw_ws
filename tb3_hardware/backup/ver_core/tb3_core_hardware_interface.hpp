#ifndef TB3_HARDWARE__TB3_CORE_HARDWARE_INTERFACE_HPP_
#define TB3_HARDWARE__TB3_CORE_HARDWARE_INTERFACE_HPP_

#include <vector>
#include <string>
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp" // ★ 추가

#include "tb3_hardware/tb3_core_serial.hpp"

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

      // ★ 추가: 자동 재연결 타이머
      double last_reconnect_time_sec_ = 0.0;
      bool is_connected_ = true;
      uint32_t previous_fsm_state_ = 0xFFFFFFFF; // 초기 상태 강제 출력을 위해 최댓값 할당

      // 제어 및 상태 변수
      double left_cmd_ = 0.0;
      double right_cmd_ = 0.0;

      double left_pos_ = 0.0;
      double right_pos_ = 0.0;
      double left_vel_ = 0.0;
      double right_vel_ = 0.0;

      // IMU 상태 변수 (추후 imu_sensor_broadcaster 확장용)
      double imu_quat_[4] = {0.0, 0.0, 0.0, 1.0};
      double imu_gyro_[3] = {0.0, 0.0, 0.0};
      double imu_accel_[3] = {0.0, 0.0, 0.0};

      // 위치 0.0 rad 보정용 오프셋
      double left_offset_ = 0.0;
      double right_offset_ = 0.0;
      bool initial_read_ = true;

      bool trigger_startup_beep_ = false; // ★ 시작 알림음 발생 트리거 플래그


      // ★ 추가: E-STOP 수신용 서브스크라이버 객체
      rclcpp::Node::SharedPtr node_;
      rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;

      bool estop_active_ = false;
    };
} // namespace tb3_hardware

#endif // TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_
