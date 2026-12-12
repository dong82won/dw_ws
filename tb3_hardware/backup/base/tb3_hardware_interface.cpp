#include "tb3_hardware/tb3_hardware_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <rclcpp/rclcpp.hpp>

namespace tb3_hardware {

hardware_interface::CallbackReturn TB3HardwareInterface::on_init(const hardware_interface::HardwareInfo & info) {
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  port_name_ = info_.hardware_parameters["usb_port"];
  if (port_name_.empty()) port_name_ = "/dev/ttyACM0";
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_configure(const rclcpp_lifecycle::State &) {
  if (!serial_.open_port(port_name_)) {
    RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "Failed to open port %s", port_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_activate(const rclcpp_lifecycle::State &) {
  left_cmd_ = 0.0; right_cmd_ = 0.0;
  left_pos_ = 0.0; right_pos_ = 0.0;
  left_vel_ = 0.0; right_vel_ = 0.0;

  // ★ 활성화 시 최초 오프셋 수신 플래그 초기화
  initial_read_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_deactivate(const rclcpp_lifecycle::State &) {
  serial_.send_command(0.0, 0.0);
  serial_.close_port();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> TB3HardwareInterface::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &left_pos_);
  state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_vel_);
  state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_POSITION, &right_pos_);
  state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_vel_);
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> TB3HardwareInterface::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_cmd_);
  command_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_cmd_);
  return command_interfaces;
}

hardware_interface::return_type TB3HardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &) {
  StatePacket state;
  if (serial_.read_state(state)) {
    // ★ 엔코더 읽기 부호 완벽 반전
    double raw_left_pos  = static_cast<double>(state.left_pos);
    double raw_right_pos = static_cast<double>(state.right_pos);

    // ★ 1. 유효한 첫 데이터 수신 시 현재 모터 누적 위치를 오프셋으로 고정
    if (initial_read_) {
      left_offset_ = raw_left_pos;
      right_offset_ = raw_right_pos;
      initial_read_ = false;
    }

    // ★ 2. 읽은 원본 위치에서 오프셋을 차감하여 항상 0.0 rad부터 시작하도록 보정
    left_pos_ = raw_left_pos - left_offset_;
    right_pos_ = raw_right_pos - right_offset_;

    //★ 속도(Velocity) 읽기 부호도 동일하게 반전
    left_vel_  = static_cast<double>(state.left_vel);
    right_vel_ = static_cast<double>(state.right_vel);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TB3HardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &) {
  // ★ 명령 부호 완벽 반전
  float out_left = static_cast<float>(left_cmd_);
  float out_right = static_cast<float>(right_cmd_);

  serial_.send_command(out_left, out_right);
  return hardware_interface::return_type::OK;
}

} // namespace tb3_hardware

PLUGINLIB_EXPORT_CLASS(tb3_hardware::TB3HardwareInterface, hardware_interface::SystemInterface)
