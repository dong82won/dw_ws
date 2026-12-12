#include "tb3_hardware/tb3_hardware_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace tb3_hardware {

hardware_interface::CallbackReturn TB3HardwareInterface::on_init(const hardware_interface::HardwareInfo & info){
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
#pragma GCC diagnostic pop

  port_name_ = info_.hardware_parameters["usb_port"];
  if (port_name_.empty()) port_name_ = "/dev/ttyOpenCR";

  RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "⚙️ [HW Init] 포트 초기화: %s", port_name_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_configure(const rclcpp_lifecycle::State &){
  if (!serial_.open_port(port_name_)) {
    RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "❌ [Serial Fatal] 포트 열기 실패 %s. 연결을 확인하세요!", port_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 1️⃣ [가장 중요] 내부 ROS 2 노드(집)를 가장 먼저 생성합니다!
  node_ = rclcpp::Node::make_shared("tb3_hw_node");

  // 2️⃣ 노드가 생성되었으므로, 이제 안전하게 서비스(가구)들을 추가합니다.
  // 🚀 [추가 3] IMU 캘리브레이션 서비스 서버
  calib_srv_ = node_->create_service<std_srvs::srv::Trigger>(
    "/opencr/calib_imu",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
      this->request_calib_ = true;
      res->success = true;
      res->message = "IMU Calibration Command Sent to OpenCR";
      RCLCPP_INFO(rclcpp::get_logger("TB3HW"), "📐 [서비스 요청] IMU 영점 캘리브레이션 실행");
    });

  // 🚀 [추가 4] 시스템 에러 초기화 서비스 서버
  reset_srv_ = node_->create_service<std_srvs::srv::Trigger>(
    "/opencr/reset_fault",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
      this->request_reset_ = true;
      res->success = true;
      res->message = "Fault Reset Command Sent to OpenCR";
      RCLCPP_INFO(rclcpp::get_logger("TB3HW"), "♻️ [서비스 요청] 시스템 FAULT 상태 초기화");
    });

  // 🚀 [추가 5] 사용자 맞춤형 부저 제어 토픽 구독
  buzzer_sub_ = node_->create_subscription<std_msgs::msg::UInt16MultiArray>(
    "/opencr/buzzer", 10,
    [this](const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
      if (msg->data.size() >= 2) {
        this->custom_buzzer_freq_ = msg->data[0];
        this->custom_buzzer_ms_ = msg->data[1];
        RCLCPP_INFO(rclcpp::get_logger("TB3HW"), "🎵 [토픽 수신] 부저 요청 - %d Hz, %d ms", msg->data[0], msg->data[1]);
      }
    });

  // 3️⃣ 기존 서브스크라이버 및 퍼블리셔 초기화
  estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/opencr/estop", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      this->estop_active_ = msg->data;
    });

  state_flags_pub_ = node_->create_publisher<std_msgs::msg::UInt32>("/opencr/state_flags", 10);
  battery_pub_     = node_->create_publisher<std_msgs::msg::Float32>("/opencr/battery_voltage", 10);
  imu_pub_         = node_->create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", 10);


  // 🚀 [신규 토픽 및 진단 퍼블리셔 초기화]
  motor_temp_pub_  = node_->create_publisher<std_msgs::msg::UInt8MultiArray>("/opencr/motor_temperature", 10);
  motor_error_pub_ = node_->create_publisher<std_msgs::msg::UInt8MultiArray>("/opencr/motor_error", 10);
  loop_time_pub_   = node_->create_publisher<std_msgs::msg::UInt16>("/opencr/loop_time_us", 10);
  diagnostics_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);


  RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🔌 [HW Configure] 시리얼 포트 오픈 및 퍼블리셔/서브스크라이버 설정 완료.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_activate(const rclcpp_lifecycle::State &){
  left_cmd_ = 0.0; right_cmd_ = 0.0;
  left_pos_ = 0.0; right_pos_ = 0.0;
  left_vel_ = 0.0; right_vel_ = 0.0;

  initial_read_ = true;
  last_reconnect_time_sec_ = 0.0;
  is_connected_ = true;
  previous_fsm_state_ = 0xFFFFFFFF;
  trigger_startup_beep_ = true;

  RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🚀 [HW Activate] 제어 루프 활성화 됨.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TB3HardwareInterface::on_deactivate(const rclcpp_lifecycle::State &){
  serial_.send_command(0.0, 0.0);
  serial_.close_port();
  RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🛑 [HW Deactivate] 하드웨어 안전 정지 및 포트 닫힘.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> TB3HardwareInterface::export_state_interfaces(){
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &left_pos_);
  state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_vel_);
  state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_POSITION, &right_pos_);
  state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_vel_);
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> TB3HardwareInterface::export_command_interfaces(){
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_cmd_);
  command_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_cmd_);
  return command_interfaces;
}

hardware_interface::return_type TB3HardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period){
  if (!serial_.is_open()) {
    if (is_connected_) {
      RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "🚨 [Serial Error] 연결 끊김!");
      is_connected_ = false;
    }

    double current_time_sec = time.seconds();
    if ((current_time_sec - last_reconnect_time_sec_) > 1.0) {
      if (serial_.open_port(port_name_)) {
        RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "✅ [Serial Restored] 포트 재연결 성공!");
        is_connected_ = true;
      }
      last_reconnect_time_sec_ = current_time_sec;
    }
    return hardware_interface::return_type::OK;
  }

  OpenCRProtocol::StatePacket state;
  if (serial_.read_state(state)) {
    // FSM 상태 변경 디버그 로그
    if (previous_fsm_state_ != state.state_flags) {
      if (state.state_flags & OpenCRProtocol::STATE_FLAG_EMERGENCY) {
        RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "🔴 [OpenCR State] EMERGENCY: Hard Emergency (Low battery < 11.0V)!");
      } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_FAULT) {
        RCLCPP_ERROR(rclcpp::get_logger("TB3HardwareInterface"), "🔴 [OpenCR State] FAULT: Hardware/DXL fault detected!");
      } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_WARNING) {
        RCLCPP_WARN(rclcpp::get_logger("TB3HardwareInterface"), "🟠 [OpenCR State] WARNING: Command timeout!");
      } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_NORMAL) {
        RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "🟢 [OpenCR State] NORMAL: System ready. Motion enabled.");
      } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_IDLE) {
        RCLCPP_INFO(rclcpp::get_logger("TB3HardwareInterface"), "⚪ [OpenCR State] IDLE: System ready. Torque OFF.");
      }
      previous_fsm_state_ = state.state_flags;
    }

    // 부호 대칭 처리 (우측 모터 -1.0)
    double raw_left_pos  = static_cast<double>(state.left_pos);
    double raw_right_pos = -static_cast<double>(state.right_pos);

    double raw_left_vel  = static_cast<double>(state.left_vel);
    double raw_right_vel = -static_cast<double>(state.right_vel);

    if (initial_read_) {
      left_offset_ = raw_left_pos;
      right_offset_ = raw_right_pos;
      left_pos_ = 0.0;
      right_pos_ = 0.0;
      initial_read_ = false;
    }

    // 속도 적분 기반 position 업데이트 (안전망)
    double dt = period.seconds();
    if (dt > 0.0 && dt < 0.1) {
      left_pos_  += raw_left_vel * dt;
      right_pos_ += raw_right_vel * dt;
    }

    left_vel_  = raw_left_vel;
    right_vel_ = raw_right_vel;

    // ★ [1] FSM state_flags 토픽 퍼블리시
    if (state_flags_pub_) {
      auto flags_msg = std_msgs::msg::UInt32();
      flags_msg.data = state.state_flags;
      state_flags_pub_->publish(flags_msg);
    }

    // ★ [2] 배터리 전압 토픽 퍼블리시
    if (battery_pub_) {
      auto bat_msg = std_msgs::msg::Float32();
      bat_msg.data = state.battery_voltage;
      battery_pub_->publish(bat_msg);
    }

    // ★ [3] IMU 토픽 퍼블리시
    if (imu_pub_ && state.imu_valid) {
      auto imu_msg = sensor_msgs::msg::Imu();
      imu_msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
      imu_msg.header.frame_id = "imu_link";

      imu_msg.orientation.x = state.imu_quat[0];
      imu_msg.orientation.y = state.imu_quat[1];
      imu_msg.orientation.z = state.imu_quat[2];
      imu_msg.orientation.w = state.imu_quat[3];

      imu_msg.angular_velocity.x = state.imu_gyro[0];
      imu_msg.angular_velocity.y = state.imu_gyro[1];
      imu_msg.angular_velocity.z = state.imu_gyro[2];

      imu_msg.linear_acceleration.x = state.imu_accel[0];
      imu_msg.linear_acceleration.y = state.imu_accel[1];
      imu_msg.linear_acceleration.z = state.imu_accel[2];

      imu_pub_->publish(imu_msg);
    }
    // --- [ 🚀 보완 영역 1: 모터 온도 퍼블리시 ] ---
    if (motor_temp_pub_) {
      auto temp_msg = std_msgs::msg::UInt8MultiArray();
      temp_msg.data = {state.left_temp, state.right_temp};
      motor_temp_pub_->publish(temp_msg);
    }

    // --- [ 🚀 보완 영역 2: 모터 하드웨어 에러 코드 퍼블리시 ] ---
    if (motor_error_pub_) {
      auto err_msg = std_msgs::msg::UInt8MultiArray();
      err_msg.data = {state.left_error, state.right_error};
      motor_error_pub_->publish(err_msg);
    }

    // --- [ 🚀 보완 영역 3: 펌웨어 제어 루프 소요 시간(us) 퍼블리시 ] ---
    if (loop_time_pub_) {
      auto loop_msg = std_msgs::msg::UInt16();
      loop_msg.data = state.loop_time_us;
      loop_time_pub_->publish(loop_msg);
    }

    // --- [ 🚀 보완 영역 4: ROS 2 표준 Diagnostics (/diagnostics) 퍼블리시 ] ---
    if (diagnostics_pub_) {
      auto diag_array = diagnostic_msgs::msg::DiagnosticArray();
      diag_array.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();

      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "OpenCR Hardware: Dynamixel & Firmware";
      status.hardware_id = "OpenCR_TB3_Burger";

      // 진단 상태 레벨 결정
      if (state.left_error > 0 || state.right_error > 0) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "Dynamixel Hardware Error Detected!";
      } else if (state.left_temp > 65 || state.right_temp > 65) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Dynamixel Overheating Warning!";
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "Hardware Operating Normally";
      }

      // 키-값 디테일 정보 등록
      auto add_key_value = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };

      add_key_value("Left Motor Temp (C)", std::to_string(state.left_temp));
      add_key_value("Right Motor Temp (C)", std::to_string(state.right_temp));
      add_key_value("Left Motor Hardware Error", std::to_string(state.left_error));
      add_key_value("Right Motor Hardware Error", std::to_string(state.right_error));
      add_key_value("Firmware Loop Time (us)", std::to_string(state.loop_time_us));

      diag_array.status.push_back(status);
      diagnostics_pub_->publish(diag_array);
    }

    // --- [ 🚀 보완 영역 5: 종합 Telemetry 터미널 로깅 (2초 주기) ] ---
    static rclcpp::Clock telemetry_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(
      rclcpp::get_logger("TB3HardwareInterface"),
      telemetry_clock,
      2000,
      "📊 [Telemetry] 🔋 %.1fV | 🔄 Vel(L/R): %.2f/%.2f rad/s | 🌡️ Temp(L/R): %d°C/%d°C | ⏱️ Loop: %dus",
      state.battery_voltage, left_vel_, right_vel_,
      state.left_temp, state.right_temp, state.loop_time_us
    );
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TB3HardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period){
  if (node_) {
    rclcpp::spin_some(node_);
  }

  if (serial_.is_open()) {
    uint16_t freq = 0;
    uint16_t duration_ms = 0;
    uint8_t cmd_flags = OpenCRProtocol::CMD_FLAG_NONE;

    // 🚀 [추가 6] 일회성 서비스 명령 플래그 인가 및 즉시 해제 (도배 방지)
    if (request_calib_) {
      cmd_flags |= OpenCRProtocol::CMD_FLAG_CALIB_IMU;
      request_calib_ = false;
    }
    if (request_reset_) {
      cmd_flags |= OpenCRProtocol::CMD_FLAG_CLEAR_FAULT;
      request_reset_ = false;
    }

    // 🚀 [핵심 수정] 타이머를 이용한 커스텀 부저 지속(Hold) 로직
    static double buzzer_end_time = 0.0;
    static uint16_t active_freq = 0;
    static uint16_t active_ms = 0;

    // time.seconds()를 이용해 현재 시간을 가져옵니다.
    double current_time = time.seconds();

   // 새로운 부저 토픽이 들어오면 타이머 목표 시간을 갱신합니다.
    if (custom_buzzer_freq_ > 0 && custom_buzzer_ms_ > 0) {
      active_freq = custom_buzzer_freq_;
      active_ms = custom_buzzer_ms_;
      buzzer_end_time = current_time + (custom_buzzer_ms_ / 1000.0);

      custom_buzzer_freq_ = 0; // 수신 버퍼는 비워줍니다.
      custom_buzzer_ms_ = 0;
    }

    // ★ 목표 시간이 지나기 전까지는 0으로 끄지 않고 계속 주파수를 유지해서 펌웨어로 전송합니다.
    if (current_time < buzzer_end_time) {
      freq = active_freq;
      duration_ms = active_ms;
    }

    if (trigger_startup_beep_) {
      freq = 1500;
      duration_ms = 200;
      buzzer_end_time = current_time + (200 / 1000.0); // 0.2초 지속 타이머 세팅
      trigger_startup_beep_ = false;
    }

    if (estop_active_) {
      freq = 2500;
      duration_ms = 500;
      buzzer_end_time = 0.0; // 하드웨어 긴급 정지 시, 재생 중이던 커스텀 멜로디 즉시 취소
      cmd_flags |= OpenCRProtocol::CMD_FLAG_EMERGENCY_STOP;
    } else {
      cmd_flags |= OpenCRProtocol::CMD_FLAG_ENABLE_MOTION;
    }

    // 🚀 [수정됨] 컨트롤러가 계산한 값을 float으로 안전하게 형변환
    float send_left_cmd  = static_cast<float>(left_cmd_);
    float send_right_cmd = -static_cast<float>(right_cmd_); // 하드웨어 조립 방향에 따른 부호 반전 유지

    // 🚀 [디버깅 로직 추가] 1초마다 터미널에 현재 바퀴 속도 명령을 출력합니다.
    static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("TB3HardwareInterface"),
                        steady_clock, 1000,
                        "🚗 [Wheel Cmd] L: %.3f rad/s, R: %.3f rad/s (Raw L_cmd_: %.3f, R_cmd_: %.3f)",
                        send_left_cmd, send_right_cmd, left_cmd_, right_cmd_);

    serial_.send_command(send_left_cmd, send_right_cmd, freq, duration_ms, cmd_flags);
  }
  return hardware_interface::return_type::OK;
}

} // namespace tb3_hardware

PLUGINLIB_EXPORT_CLASS(tb3_hardware::TB3HardwareInterface, hardware_interface::SystemInterface)
