#include "tb3_hardware/tb3_core_hardware_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"


namespace tb3_hardware {

  hardware_interface::CallbackReturn TB3HardwareInterface::on_init(const hardware_interface::HardwareInfo & info) {

    // ★ 추가: ROS 2 Jazzy의 Deprecated 경고 메시지를 해당 구문에서만 무시하도록 처리
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
      }
    #pragma GCC diagnostic pop

    port_name_ = info_.hardware_parameters["usb_port"];
    if (port_name_.empty()) port_name_ = "/dev/ttyACM0";

    RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "⚙️ [HW Init] Initializing TB3HardwareInterface on port: %s", port_name_.c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn TB3HardwareInterface::on_configure(const rclcpp_lifecycle::State &) {

    if (!serial_.open_port(port_name_)) {
      RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "❌[Serial Fatal] Failed to open initial port %s. Check connection!", port_name_.c_str());

      return hardware_interface::CallbackReturn::ERROR;
    }

    // ★ 추가: E-STOP 토픽 구독용 전용 노드 및 서브스크라이버 생성
    node_ = rclcpp::Node::make_shared("tb3_hw_estop_subscriber");
    estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>("/opencr/estop", 10,
                                [this](const std_msgs::msg::Bool::SharedPtr msg) {this->estop_active_ = msg->data;
    });


    RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🔌[HW Configure] Serial port opened successfully. Ready for activation.");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn TB3HardwareInterface::on_activate(const rclcpp_lifecycle::State &) {
    left_cmd_ = 0.0; right_cmd_ = 0.0;
    left_pos_ = 0.0; right_pos_ = 0.0;
    left_vel_ = 0.0; right_vel_ = 0.0;

    initial_read_ = true; // 컨트롤러 시작 시 오프셋 초기화 보장
    last_reconnect_time_sec_ = 0.0;
    is_connected_ = true;
    previous_fsm_state_ = 0xFFFFFFFF;

    // ★ 구동 준비 완료 시 시작 알림음 예약
    trigger_startup_beep_ = true;

    RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🚀[HW Activate] Hardware activated. Resetting commands and waiting for first packet...");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn TB3HardwareInterface::on_deactivate(const rclcpp_lifecycle::State &) {
    serial_.send_command(0.0, 0.0);
    serial_.close_port();

    RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🛑[HW Deactivate] Hardware deactivated. Motors stopped and serial port closed.");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> TB3HardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    // 바퀴 상태 인터페이스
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

  hardware_interface::return_type TB3HardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & /*period*/) {
    // ★ 1. 시리얼 통신 단절 감지 및 자동 재연결 로직
    if (!serial_.is_open()) {
      if (is_connected_) {
        RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "🚨🔌[Serial Error] Connection lost! Hardware unplugged or powered off.");
        is_connected_ = false;
      }

      double current_time_sec = time.seconds();
      if ((current_time_sec - last_reconnect_time_sec_) > 1.0) {
        RCLCPP_WARN(rclcpp::get_logger("TB3HardwareInterface"), "⏳[Serial Retry] Attempting to reconnect to %s... 🔄", port_name_.c_str());
        if (serial_.open_port(port_name_)) {
          RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🚀✨[Serial Restored] Port reconnected successfully! Resuming operation.");
          is_connected_ = true;
        }
        last_reconnect_time_sec_ = current_time_sec;
      }
      return hardware_interface::return_type::OK;
    }

    OpenCRProtocol::StatePacket state;
    if (serial_.read_state(state)) {
      // ★ 2. OpenCR FSM 상태 변경 감지
      if (previous_fsm_state_ != state.state_flags) {
        if (state.state_flags & OpenCRProtocol::STATE_FLAG_EMERGENCY) {
          RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "🔴[OpenCR State] EMERGENCY: Fault detected! (Low battery, Motor error, or E-Stop)");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_WARNING) {
          RCLCPP_WARN(rclcpp::get_logger("TB3HardwareInterface"), "🟠[OpenCR State] WARNING: Command timeout! Braking safely.");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_RECOVERY) {
          RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🔄[OpenCR State] RECOVERY: Attempting power cycle and hardware reset...");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_NORMAL) {
          RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🟢[OpenCR State] NORMAL: System ready. Motion enabled.");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_INIT) {
          RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🟡[OpenCR State] INIT: Board is booting and initializing motors/IMU...");
        }
        previous_fsm_state_ = state.state_flags;
      }

      double raw_left_pos  = static_cast<double>(state.left_pos);
      double raw_right_pos = static_cast<double>(state.right_pos);

      // ★ 3. 초기 엔코더 영점 포착 (최초 1회)
      if (initial_read_) {
        left_offset_ = raw_left_pos;
        right_offset_ = raw_right_pos;
        initial_read_ = false;
        RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🎯[Odometry] Initial encoder offsets captured (L: %.2f, R: %.2f). Starting from 0.0 rad.", left_offset_, right_offset_);
      }

      left_pos_ = raw_left_pos - left_offset_;
      right_pos_ = raw_right_pos - right_offset_;
      left_vel_ = static_cast<double>(state.left_vel);
      right_vel_ = static_cast<double>(state.right_vel);

      for (int i = 0; i < 4; i++) imu_quat_[i] = static_cast<double>(state.imu_quat[i]);
      for (int i = 0; i < 3; i++) {
        imu_gyro_[i] = static_cast<double>(state.imu_gyro[i]);
        imu_accel_[i] = static_cast<double>(state.imu_accel[i]);
      }
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type TB3HardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &) {

    // ★ 추가: 100Hz 루프 내에서 E-STOP 토픽 콜백 비동기 처리 (논블로킹)
    if (node_) {
      rclcpp::spin_some(node_);
    }

    if (serial_.is_open()) {
      uint16_t freq = 0;
      uint16_t duration_ms = 0;
      uint8_t cmd_flags = OpenCRProtocol::CMD_FLAG_NONE;

      // 1. 시작 알림음 처리 ★ 컨트롤러 및 하드웨어가 완전히 켜진 직후 1회성 2단계 시작 멜로디 전송
      if (trigger_startup_beep_) {
        freq = 1500;        // 1500Hz 경쾌한 고음
        duration_ms = 200;  // 200ms 동안 출력
        trigger_startup_beep_ = false;
        RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🔔 [Buzzer] Playing startup beep sequence!");
      }

      // 2. 조이스틱 비상 정지(E-STOP) 발동 시 부저 및 플래그 처리
      if (estop_active_) {
        freq = 2500;       // 강렬한 경고음 주파수
        duration_ms = 500; // 500ms 출력
        cmd_flags |= OpenCRProtocol::CMD_FLAG_EMERGENCY_STOP;

        // ★ 올바른 방식: static으로 시계 객체를 선언하여 인자로 전달
        static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("TB3HardwareInterface"),
                              steady_clock, 1000,
                              "🎶[E-STOP] Emergency Stop Flag Sent to OpenCR with Alarm!");
      }

      // ★ 수정: 5번째 인자로 cmd_flags 명시적 전달
      serial_.send_command(static_cast<float>(left_cmd_), static_cast<float>(right_cmd_), freq, duration_ms, cmd_flags);
    }
    return hardware_interface::return_type::OK;
  }

} // namespace tb3_hardware

PLUGINLIB_EXPORT_CLASS(tb3_hardware::TB3HardwareInterface, hardware_interface::SystemInterface)
