#ifndef TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_
#define TB3_HARDWARE__TB3_HARDWARE_INTERFACE_HPP_

#include <vector>
#include "hardware_interface/system_interface.hpp"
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

  double left_cmd_ = 0.0;
  double right_cmd_ = 0.0;
  double left_pos_ = 0.0;
  double right_pos_ = 0.0;
  double left_vel_ = 0.0;
  double right_vel_ = 0.0;

  // 오프셋 차감용 멤버 변수
  double left_offset_ = 0.0;
  double right_offset_ = 0.0;
  bool initial_read_ = true;
  
};

} // namespace tb3_hardware
#endif
