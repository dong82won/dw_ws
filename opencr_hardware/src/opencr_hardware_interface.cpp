/**
 * @file opencr_hardware_interface.cpp
 * @brief OpenCR 마이크로컨트롤러와 ROS 2 ros2_control 간의 통신 및 제어를 담당하는 하드웨어 인터페이스 플러그인
 * @details 100Hz 실시간 제어 루프(read/write), 시리얼 통신 재연결, IMU 캘리브레이션, FSM 모니터링, E-STOP 제어 구현
 */

#include "opencr_hardware/opencr_hardware_interface.hpp"

#include <algorithm> // 값의 범위를 제한하는 std::clamp 함수를 사용하기 위한 C++ 표준 라이브러리
#include <cmath>     // std::abs(double), std::isfinite
#include "hardware_interface/types/hardware_interface_type_values.hpp" // HW_IF_POSITION, HW_IF_VELOCITY 등의 표준 인터페이스 상수 정의
#include "pluginlib/class_list_macros.hpp" // C++ 클래스를 ROS 2 동적 동적 라이브러리(Plugin)로 내보내기 위한 매크로

namespace opencr_hardware {

  /**
   * @brief 하드웨어 인터페이스 초기화 메서드 (하드웨어 매개변수 파싱)
   * @param info URDF(Xacro) 파일에서 넘겨받은 <ros2_control> 하드웨어 설정 정보 구조체
   * @return CallbackReturn::SUCCESS (성공) 또는 ERROR (실패)
   */
  hardware_interface::CallbackReturn OpenCRHardwareInterface::on_init(const hardware_interface::HardwareInfo & info) {

    // ROS 2 Jazzy 버전에서 SystemInterface::on_init() 사용 시 발생하는 Deprecated(폐지 예정) 경고를 컴파일러 단에서 억제
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    #pragma GCC diagnostic pop

    // URDF 파일에서 설정된 시리얼 포트 경로 매개변수("usb_port")를 읽어옴
    port_name_ = info_.hardware_parameters["usb_port"];
    // 매개변수가 비어있다면 기본 Udev 규칙 포트 경로("/dev/ttyOpenCR")로 자동 설정
    if (port_name_.empty()) port_name_ = "/dev/ttyOpenCR";

    // 관절 구성 검증: 좌/우 바퀴 2개와 velocity 명령 인터페이스가 있어야 한다.
    if (info_.joints.size() != 2 ||
        info_.joints[0].command_interfaces.empty() ||
        info_.joints[1].command_interfaces.empty()) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenCRHW"), "❌ [HW Init] URDF 관절은 좌/우 2개와 velocity 명령 인터페이스가 필요합니다.");
      return hardware_interface::CallbackReturn::ERROR;
    }

    // 바퀴 속도 상한: URDF command_interface의 max 값을 사용 (파싱 실패 또는 0 이하이면 6.0 rad/s)
    try {
      max_wheel_vel_ = std::stod(info_.joints[0].command_interfaces[0].max);
    } catch (const std::exception &) {
      max_wheel_vel_ = 6.0;
    }
    if (!(max_wheel_vel_ > 0.0)) max_wheel_vel_ = 6.0;

    RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "⚙️ [HW Init] 시리얼 디바이스 포트 설정: %s, 바퀴 속도 상한: %.2f rad/s",
                port_name_.c_str(), max_wheel_vel_);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  /**
   * @brief 하드웨어 설정 및 리소스 할당 메서드 (시리얼 포트 오픈 및 ROS 2 노드/퍼블리셔/서브스크라이버 생성)
   * @return CallbackReturn::SUCCESS (성공) 또는 ERROR (실패)
   */
  hardware_interface::CallbackReturn OpenCRHardwareInterface::on_configure(const rclcpp_lifecycle::State &) {
    // 1. 지정된 시리얼 포트(/dev/ttyOpenCR) 오픈 시도
    if (!serial_.open_port(port_name_)) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenCRHW"), "❌ [Serial Error] OpenCR 포트 오픈 실패: %s", port_name_.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    // 2. 하드웨어 인터페이스 전용 내부 독립 ROS 2 노드 생성 (토픽 퍼블리시 및 서비스 응답용)
    node_ = rclcpp::Node::make_shared("opencr_hw_interface_node");

    // 3. 서비스 인터페이스 정의: IMU 영점 캘리브레이션 요청 서비스 ("/opencr/calibrate_imu")
    calib_srv_ = node_->create_service<std_srvs::srv::Trigger>(
      "/opencr/calibrate_imu",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        // 서비스 콜백은 write() 안의 spin_some()에서 실행되므로 명령 값을 안전하게 읽을 수 있다.
        // 주행 중이면 펌웨어가 거부하므로 응답도 실패로 돌려준다 (성공 응답 후 무시되는 문제 방지).
        const bool moving = std::abs(left_cmd_) > 0.001 || std::abs(right_cmd_) > 0.001;
        const bool running = (previous_fsm_state_ & OpenCRProtocol::STATE_FLAG_RUN) != 0;
        if (moving || running) {
          res->success = false;
          res->message = "Rejected: robot is moving. Stop the robot and retry.";
          RCLCPP_WARN(rclcpp::get_logger("OpenCRHW"), "⚠ [Service] 주행 중 IMU 캘리브레이션 요청 거부");
          return;
        }
        // 원자적(Atomic) 플래그를 true로 변경하여 write() 루프에서 캘리브레이션 패킷을 전송하도록 스케줄링
        this->request_calib_.store(true);
        res->success = true;
        res->message = "IMU Calibration Triggered";
        RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "📐 [Service] IMU 영점 캘리브레이션 서비스 요청 수신");
      });

    // 4. 서비스 인터페이스 정의: OpenCR 비상 장애 해제 서비스 ("/opencr/clear_fault")
    reset_srv_ = node_->create_service<std_srvs::srv::Trigger>(
      "/opencr/clear_fault",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        // 원자적(Atomic) 플래그를 true로 변경하여 write() 루프에서 FAULT 해제 패킷을 전송하도록 스케줄링
        this->request_reset_.store(true);
        res->success = true;
        res->message = "Clear Fault Command Triggered";
        RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "♻️ [Service] OpenCR 장애 복구(Clear Fault) 요청");
      });

    // 5. 서브스크라이버 설정: 부저 음향 제어 토픽 서브스크라이브 ("/opencr/buzzer")
    buzzer_sub_ = node_->create_subscription<std_msgs::msg::UInt16MultiArray>(
      "/opencr/buzzer", 10,
      [this](const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        // [주파수, 지속시간ms] 형태의 배열 데이터를 수신하여 원자적 변수에 저장
        if (msg->data.size() >= 2) {
          this->custom_buzzer_freq_.store(msg->data[0]);
          this->custom_buzzer_ms_.store(msg->data[1]);
        }
      });

    // 6. 서브스크라이버 설정: 비상 정지(E-STOP) 토픽 서브스크라이브 ("/opencr/estop")
    estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/opencr/estop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        // 비상 정지 활성화 상태(true/false)를 원자적 변수에 저장
        this->estop_active_.store(msg->data);
      });

    // 7. 표준 ROS 2 텔레메트리 퍼블리셔 등록 (센서 데이터 및 로봇 상태 모니터링용)
    state_flags_pub_ = node_->create_publisher<std_msgs::msg::UInt32>("/opencr/state_flags", 10);
    battery_pub_     = node_->create_publisher<sensor_msgs::msg::BatteryState>("/battery_status", 10);
    imu_pub_         = node_->create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", 10);
    motor_temp_pub_  = node_->create_publisher<std_msgs::msg::UInt8MultiArray>("/opencr/motor_temperature", 10);
    motor_error_pub_ = node_->create_publisher<std_msgs::msg::UInt8MultiArray>("/opencr/motor_error", 10);
    loop_time_pub_   = node_->create_publisher<std_msgs::msg::UInt16>("/opencr/loop_time_us", 10);
    diagnostics_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "🔌 [HW Configure] 최적화 텔레메트리 파이프라인 구성 완료.");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  /**
   * @brief 제어 루프 활성화 메서드 (ros2_control 컨트롤러들이 동작을 시작할 때 호출)
   * @return CallbackReturn::SUCCESS
   */
  hardware_interface::CallbackReturn OpenCRHardwareInterface::on_activate(const rclcpp_lifecycle::State &) {
    // 1. 내부 명령 및 상태 변수 초기화 (급발진 방지 및 시작 시점 정렬)
    left_cmd_ = 0.0; right_cmd_ = 0.0;
    left_pos_ = 0.0; right_pos_ = 0.0;
    left_vel_ = 0.0; right_vel_ = 0.0;

    // 엔코더 영점 오프셋(left_offset_/right_offset_)은 여기서 다시 잡지 않는다.
    // 컨트롤러 재활성화 시 위치가 0으로 되돌아가면 diff_drive 오도메트리가 점프하기 때문이다.
    // 오프셋은 최초 수신 시와 펌웨어 재부팅 감지 시에만 설정한다.
    enabled_ = true;                  // 주행 승인(ENABLE_MOTION) 무장
    last_reconnect_time_sec_ = 0.0;
    is_connected_ = true;
    previous_fsm_state_ = 0xFFFFFFFF; // 이전 FSM 상태 감지용 초기화

    // 2. 시작 알림음(Beep) 발송 트리거 활성화
    trigger_startup_beep_.store(true);

    // 3. 런치 시작 시 OpenCR이 이전 FAULT 상태에 머물러 있다면 자동 복구하도록 리셋 트리거 발송
    request_reset_.store(true);

    RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "🚀 [HW Activate] ros2_control 실시간 제어 루프 활성화.");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  /**
   * @brief 제어 루프 비활성화 메서드 (컨트롤러 종료 또는 노드 강제 종료 시 호출)
   * @return CallbackReturn::SUCCESS
   */
  hardware_interface::CallbackReturn OpenCRHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &) {
    // 0. 주행 승인 해제: 이후 write()는 ENABLE_MOTION을 보내지 않는다
    enabled_ = false;
    // 1. OpenCR로 모터 정지(0, 0) 및 플래그 초기화 패킷을 보내어 하드웨어를 안전하게 정지
    serial_.send_command(0.0f, 0.0f, 0, 0, OpenCRProtocol::CMD_FLAG_NONE);
    // 2. 시리얼 포트 닫기
    serial_.close_port();
    RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "🛑 [HW Deactivate] 하드웨어 안전 정지 및 시리얼 포트 해제.");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  /**
   * @brief ros2_control 시스템에 로봇이 읽어 제공할 수 있는 상태 인터페이스(State Interfaces) 등록
   * @return 관절 위치 및 속도 읽기 포인터 배열
   */
  std::vector<hardware_interface::StateInterface> OpenCRHardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    // 좌측 바퀴 위치(Position) 및 속도(Velocity) 상태 인터페이스 포인터 연결
    state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &left_pos_);
    state_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_vel_);
    // 우측 바퀴 위치(Position) 및 속도(Velocity) 상태 인터페이스 포인터 연결
    state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_POSITION, &right_pos_);
    state_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_vel_);
    return state_interfaces;
  }

  /**
   * @brief ros2_control 시스템에 로봇이 제어받을 수 있는 명령 인터페이스(Command Interfaces) 등록
   * @return 관절 속도 제어 명령 포인터 배열
   */
  std::vector<hardware_interface::CommandInterface> OpenCRHardwareInterface::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    // 좌측 및 우측 바퀴의 목표 속도(Velocity Command) 제어 포인터 연결
    command_interfaces.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &left_cmd_);
    command_interfaces.emplace_back(info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &right_cmd_);
    return command_interfaces;
  }

  /**
   * @brief 실시간 100Hz 수신 메서드 (OpenCR -> PC 시리얼 패킷 읽기 및 ROS 2 토픽 발행)
   * @param time 현재 ROS Time
   * @return return_type::OK
   */
  hardware_interface::return_type OpenCRHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration &) {
    // 1. 시리얼 포트가 닫혀 있거나 연결이 끊긴 경우 자동 재연결 로직 수행
    if (!serial_.is_open()) {
      if (is_connected_) {
        RCLCPP_ERROR(rclcpp::get_logger("OpenCRHW"), "🚨 [Serial Connection Lost] OpenCR 응답 없음!");
        is_connected_ = false;
      }

      // 1초 주기로 포트 재오픈 시도 (시스템 과부하 방지)
      double current_time_sec = time.seconds();
      if ((current_time_sec - last_reconnect_time_sec_) > 1.0) {
        if (serial_.open_port(port_name_)) {
          RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "✅ [Serial Restored] OpenCR 시리얼 포트 복구 완료.");
          is_connected_ = true;
        }
        last_reconnect_time_sec_ = current_time_sec;
      }
      return hardware_interface::return_type::OK;
    }

    // 2. OpenCR로부터 97바이트 상태 패킷(StatePacket) 수신 및 파싱
    OpenCRProtocol::StatePacket state;
    if (serial_.read_state(state)) {
      last_valid_state_sec_ = time.seconds();

      // [2-0] 펌웨어 재부팅 감지: stamp_ms가 역행하면 엔코더 누적값이 리셋되었으므로 영점 오프셋을 다시 잡는다
      if (have_fw_stamp_ && state.stamp_ms < last_fw_stamp_ms_) {
        RCLCPP_WARN(rclcpp::get_logger("OpenCRHW"), "🔁 [Firmware Reboot] OpenCR 재부팅 감지: 엔코더 영점 재설정");
        initial_read_ = true;
      }
      last_fw_stamp_ms_ = state.stamp_ms;
      have_fw_stamp_ = true;

      // [2-1] 시리얼 패킷 시퀀스 번호 모니터링을 통한 누락(Packet Loss) 실시간 유실률 감지
      static uint16_t last_rx_sequence = 0;
      static uint32_t total_packets_received = 0;
      static uint32_t total_packets_dropped = 0;

      if (total_packets_received > 0) {
        uint16_t expected_seq = static_cast<uint16_t>(last_rx_sequence + 1);
        if (state.sequence != expected_seq) {
          uint16_t dropped_count = state.sequence - expected_seq;
          total_packets_dropped += dropped_count;

          // 2초 간격(RCLCPP_WARN_THROTTLE)으로 패킷 누락 경고 로그 출력
          RCLCPP_WARN_THROTTLE(
            rclcpp::get_logger("OpenCRHW"), *node_->get_clock(), 2000,
            "⚠️ [Packet Loss Alert] 패킷 누락 발생! (예상: %d, 수신: %d | 누락 수: %d, 누적 유실률: %.2f%%)",
            expected_seq, state.sequence, dropped_count,
            (static_cast<double>(total_packets_dropped) / (total_packets_received + total_packets_dropped)) * 100.0
          );
        }
      }
      last_rx_sequence = state.sequence;
      total_packets_received++;

      // [2-2] EEPROM 자이로 오프셋 유효성 최초 확인 로그 (1회 출력)
      static bool initial_imu_valid_logged = false;
      if (!initial_imu_valid_logged && (state.state_flags & OpenCRProtocol::STATE_FLAG_IMU_VALID)) {
        RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "💾 [IMU Status] EEPROM 자이로 오프셋 로드 성공 (유효한 IMU 영점 적용 됨)");
        initial_imu_valid_logged = true;
      }

      // [2-3] IMU 영점 캘리브레이션 엣지(Edge) 감지: 시작 및 완료 상태 변경 시 로깅
      static bool prev_calibrating = false;
      bool curr_calibrating = (state.state_flags & OpenCRProtocol::STATE_FLAG_CALIBRATING) != 0;

      if (!prev_calibrating && curr_calibrating) {
        RCLCPP_INFO(
          rclcpp::get_logger("OpenCRHW"),
          "📐 [CalibIMU] IMU 자이로 영점 보정이 시작되었습니다. (로봇을 정지 상태로 유지하세요 - 약 2초 소요)"
        );
      } else if (prev_calibrating && !curr_calibrating) {
        if (state.state_flags & OpenCRProtocol::STATE_FLAG_IMU_VALID) {
          RCLCPP_INFO(
            rclcpp::get_logger("OpenCRHW"),
            "✅ [CalibIMU] 자이로 영점 보정이 성공적으로 완료되어 EEPROM에 저장되었습니다."
          );
        } else {
          RCLCPP_WARN(
            rclcpp::get_logger("OpenCRHW"),
            "⚠️ [CalibIMU] 자이로 영점 보정이 종료되었으나 센서 오프셋이 유효하지 않습니다."
          );
        }
      }
      prev_calibrating = curr_calibrating;

      // [2-4] OpenCR 5대 핵심 Core FSM(BOOT, IDLE, RUN, STOP, FAULT) 상태 변환 감지 및 로깅
      if (previous_fsm_state_ != state.state_flags) {
        if (state.state_flags & OpenCRProtocol::STATE_FLAG_BOOT) {
          RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "🟡 [Core FSM: BOOT] 시스템 초기화 및 IMU 영점 보정 진행 중");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_IDLE) {
          RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "⚪ [Core FSM: IDLE] 주행 대기 (모터 토크 OFF)");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_RUN) {
          RCLCPP_INFO(rclcpp::get_logger("OpenCRHW"), "🟢 [Core FSM: RUN] 정상 주행 동작 중 (모터 토크 ON)");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_STOP) {
          RCLCPP_WARN(rclcpp::get_logger("OpenCRHW"), "🟠 [Core FSM: STOP] 안전 감속 및 소프트 제동 수행 중");
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_FAULT) {
          RCLCPP_ERROR(rclcpp::get_logger("OpenCRHW"), "🔴 [Core FSM: FAULT] 통합 장애 진입 (자가 치유 및 복구 시도 중)");
        }
        previous_fsm_state_ = state.state_flags;
      }

      // [2-5] 바퀴 엔코더 오프셋 기반 관절 위치(Position) 및 속도(Velocity) 계산
      double raw_left_pos  = static_cast<double>(state.left_pos);
      double raw_right_pos = static_cast<double>(state.right_pos);
      double raw_left_vel  = static_cast<double>(state.left_vel);
      double raw_right_vel = static_cast<double>(state.right_vel);

      // 로봇 부팅 직후의 첫 엔코더 수치를 영점(0 rad)으로 잡기 위한 오프셋 저장
      if (initial_read_) {
        left_offset_ = raw_left_pos;
        right_offset_ = raw_right_pos;
        initial_read_ = false;
      }

      // ros2_control 관절 상태 변수에 영점이 보정된 라디안(rad) 값 반영
      left_pos_  = raw_left_pos - left_offset_;
      right_pos_ = raw_right_pos - right_offset_;
      left_vel_  = raw_left_vel;
      right_vel_ = raw_right_vel;

      // [2-6] ROS 2 텔레메트리 토픽 퍼블리시: OpenCR 상태 플래그 (/opencr/state_flags)
      if (state_flags_pub_) {
        auto flags_msg = std_msgs::msg::UInt32();
        flags_msg.data = state.state_flags;
        state_flags_pub_->publish(flags_msg);
      }

      // [2-7] ROS 2 텔레메트리 토픽 퍼블리시: 배터리 상태 정보 (/battery_status)
      if (battery_pub_) {
        auto bat_msg = sensor_msgs::msg::BatteryState();
        bat_msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
        bat_msg.voltage = state.battery_voltage;
        bat_msg.present = true;
        bat_msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;

        // LiPo 3S 기준 전압 (11.0V ~ 12.6V) 잔량 백분율(0.0 ~ 1.0) 계산 및 범위 제한(std::clamp)
        float pct = (state.battery_voltage - 11.0f) / (12.6f - 11.0f);
        bat_msg.percentage = std::clamp(pct, 0.0f, 1.0f);

        // 배터리 저전압 장애 발생 여부에 따른 헬스 상태 분류
        if (state.state_flags & OpenCRProtocol::STATE_FLAG_POWER_FAULT) {
          bat_msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
          bat_msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD;
        } else {
          bat_msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
          bat_msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
        }
        battery_pub_->publish(bat_msg);
      }

      // [2-8] ROS 2 텔레메트리 토픽 퍼블리시: IMU 센서 데이터 (/imu/data_raw)
      if (imu_pub_ && state.imu_valid) {
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
        imu_msg.header.frame_id = "imu_link";

        // 쿼터니언 자세 (Quaternion)
        imu_msg.orientation.x = state.imu_quat[0];
        imu_msg.orientation.y = state.imu_quat[1];
        imu_msg.orientation.z = state.imu_quat[2];
        imu_msg.orientation.w = state.imu_quat[3];

        // 각속도 (Angular Velocity - rad/s)
        imu_msg.angular_velocity.x = state.imu_gyro[0];
        imu_msg.angular_velocity.y = state.imu_gyro[1];
        imu_msg.angular_velocity.z = state.imu_gyro[2];

        // 선가속도 (Linear Acceleration - m/s²)
        imu_msg.linear_acceleration.x = state.imu_accel[0];
        imu_msg.linear_acceleration.y = state.imu_accel[1];
        imu_msg.linear_acceleration.z = state.imu_accel[2];

        // 공분산 설정 (sensor_msgs/Imu: 3x3 행렬을 행 우선 9원소로 저장, 대각 index 0,4,8)
        // 방향 추정은 펌웨어 쿼터니언의 기준이 검증되지 않았으므로 "알 수 없음(-1)"으로 표시
        imu_msg.orientation_covariance[0] = -1.0;
        // 자이로/가속도 노이즈 추정치(튜닝 필요). 0으로 두면 EKF가 측정값을 완벽하다고 취급한다.
        imu_msg.angular_velocity_covariance[0] = 0.0004;
        imu_msg.angular_velocity_covariance[4] = 0.0004;
        imu_msg.angular_velocity_covariance[8] = 0.0004;
        imu_msg.linear_acceleration_covariance[0] = 0.01;
        imu_msg.linear_acceleration_covariance[4] = 0.01;
        imu_msg.linear_acceleration_covariance[8] = 0.01;

        imu_pub_->publish(imu_msg);
      }

      // [2-9] ROS 2 텔레메트리 토픽 퍼블리시: 모터 온도 (/opencr/motor_temperature)
      if (motor_temp_pub_) {
        auto temp_msg = std_msgs::msg::UInt8MultiArray();
        temp_msg.data = {state.left_temp, state.right_temp};
        motor_temp_pub_->publish(temp_msg);
      }

      // [2-10] ROS 2 텔레메트리 토픽 퍼블리시: 모터 하드웨어 에러 레지스터 (/opencr/motor_error)
      if (motor_error_pub_) {
        auto err_msg = std_msgs::msg::UInt8MultiArray();
        err_msg.data = {state.left_error, state.right_error};
        motor_error_pub_->publish(err_msg);
      }

      // [2-11] ROS 2 텔레메트리 토픽 퍼블리시: 펌웨어 제어 루프 소요시간 (/opencr/loop_time_us)
      if (loop_time_pub_) {
        auto loop_msg = std_msgs::msg::UInt16();
        loop_msg.data = state.loop_time_us;
        loop_time_pub_->publish(loop_msg);
      }

      // [2-12] ROS 2 표준 진단 체계 퍼블리시 (/diagnostics)
      if (diagnostics_pub_) {
        auto diag_array = diagnostic_msgs::msg::DiagnosticArray();
        diag_array.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();

        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "OpenCR Hardware: Core Engine & Dynamixel";
        status.hardware_id = "OpenCR_TB3";

        // 진단 레벨 결정 (OK, WARN, ERROR)
        if (state.state_flags & OpenCRProtocol::STATE_FLAG_FAULT) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
          if (state.state_flags & OpenCRProtocol::STATE_FLAG_POWER_FAULT) {
            status.message = "CRITICAL: Battery Low Voltage (< 11.0V)";
          } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_MOTOR_FAULT) {
            status.message = "ERROR: Dynamixel Hardware Register Error Triggered";
          } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_DXL_COMM_FAULT) {
            status.message = "ERROR: RS-485 Communication Failure";
          } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_COMM_TIMEOUT) {
            status.message = "ERROR: SBC-OpenCR Serial Communication Timeout";
          } else {
            status.message = "ERROR: General Core Fault Active";
          }
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_STOP) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          status.message = "WARN: Emergency Soft Stop Active";
        } else if (state.state_flags & OpenCRProtocol::STATE_FLAG_POWER_WARN) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          status.message = "WARN: Battery Voltage Low (< 11.5V)";
        } else {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
          status.message = "OK: System Operating Normally";
        }

        // 진단 키-값(Key-Value) 상세 데이터 추가 람다 함수
        auto add_kv = [&status](const std::string & k, const std::string & v) {
          diagnostic_msgs::msg::KeyValue kv; kv.key = k; kv.value = v; status.values.push_back(kv);
        };

        add_kv("Battery Voltage (V)", std::to_string(state.battery_voltage));
        add_kv("Motor Temp Left/Right (C)", std::to_string(state.left_temp) + " / " + std::to_string(state.right_temp));
        add_kv("Firmware Loop Time (us)", std::to_string(state.loop_time_us));

        // IMU 영점 보정 및 자이로 바이어스 상세 진단 데이터 추가
        add_kv("IMU Calibrating", curr_calibrating ? "YES" : "NO");
        add_kv("IMU Bias Status", (state.state_flags & OpenCRProtocol::STATE_FLAG_IMU_VALID) ? "VALID (EEPROM Saved)" : "INVALID (Need Calib)");
        add_kv("Gyro Bias X (rad/s)", std::to_string(state.imu_gyro_bias[0]));
        add_kv("Gyro Bias Y (rad/s)", std::to_string(state.imu_gyro_bias[1]));
        add_kv("Gyro Bias Z (rad/s)", std::to_string(state.imu_gyro_bias[2]));

        diag_array.status.push_back(status);
        diagnostics_pub_->publish(diag_array);
      }
    } else if (last_valid_state_sec_ > 0.0 && (time.seconds() - last_valid_state_sec_) > 0.2) {
      // 200ms 이상 유효 상태 패킷이 없으면 경고 (펌웨어 COMM_TIMEOUT 500ms보다 먼저 알린다)
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("OpenCRHW"), *node_->get_clock(), 2000,
        "⚠️ [Stale State] %.0f ms 동안 OpenCR 상태 패킷 없음: 조인트 값이 오래되었을 수 있습니다.",
        (time.seconds() - last_valid_state_sec_) * 1000.0);
    }
    return hardware_interface::return_type::OK;
  }

  /**
   * @brief 실시간 100Hz 송신 메서드 (ros2_control 제어 명령 및 플래그 -> OpenCR 시리얼 전송)
   * @param time 현재 ROS Time
   * @return return_type::OK
   */
  hardware_interface::return_type OpenCRHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration &) {
    // 1. 내부 독립 노드 콜백 처리 (서비스 요청, 서브스크라이버 수신 등 처리)
    if (node_) {
      rclcpp::spin_some(node_);
    }

    if (serial_.is_open()) {
      uint16_t freq = 0;
      uint16_t duration_ms = 0;
      uint8_t cmd_flags = OpenCRProtocol::CMD_FLAG_NONE;

      // 속도 명령 방어 처리: NaN/Inf는 0으로, 그 외에는 URDF 상한(max_wheel_vel_)으로 clamp
      auto sanitize = [this](double v) -> float {
        if (!std::isfinite(v)) return 0.0f;
        return static_cast<float>(std::clamp(v, -max_wheel_vel_, max_wheel_vel_));
      };
      const float send_left_cmd  = sanitize(left_cmd_);
      const float send_right_cmd = sanitize(right_cmd_);

      // 바퀴 제어 속도 명령 존재 여부 판단 (|속도| > 0.001 rad/s, 보정된 값 기준)
      bool is_moving_cmd = (std::abs(send_left_cmd) > 0.001f || std::abs(send_right_cmd) > 0.001f);

      // [인터록 1] 주행 중 IMU 영점 캘리브레이션 실행 안전 차단
      if (request_calib_.exchange(false)) {
        if (is_moving_cmd || (previous_fsm_state_ & OpenCRProtocol::STATE_FLAG_RUN)) {
          RCLCPP_WARN(
            rclcpp::get_logger("OpenCRHW"),
            "⚠ [CalibIMU] 로봇 주행 중에는 IMU 캘리브레이션을 실행할 수 없습니다! 로봇을 멈추고 다시 시도하세요."
          );
        } else {
          cmd_flags |= OpenCRProtocol::CMD_FLAG_CALIB_IMU;
        }
      }

      // [인터록 2] 장애 해제(Clear Fault) 요청 시 플래그 세팅
      if (request_reset_.exchange(false)) {
        cmd_flags |= OpenCRProtocol::CMD_FLAG_CLEAR_FAULT;
      }

      // 2. 부저 알림음 지속 타이머 제어 연산
      static double buzzer_end_time = 0.0;
      static uint16_t active_freq = 0;
      static uint16_t active_ms = 0;
      double current_time = time.seconds();

      uint16_t req_freq = custom_buzzer_freq_.exchange(0);
      uint16_t req_ms   = custom_buzzer_ms_.exchange(0);

      if (req_freq > 0 && req_ms > 0) {
        active_freq = req_freq;
        active_ms = req_ms;
        buzzer_end_time = current_time + (req_ms / 1000.0);
      } else if (trigger_startup_beep_.exchange(false)) {
        active_freq = 1500;
        active_ms = 200;
        buzzer_end_time = current_time + 0.2;
      }

      if (current_time < buzzer_end_time) {
        freq = active_freq;
        duration_ms = active_ms;
      }

      // 3. 비상 정지(E-STOP) 및 주행 승인(ENABLE_MOTION) 인터록 연산
      if (estop_active_.load()) {
        // E-STOP 토픽이 true인 경우 모터 구동을 즉시 강제 차단하는 비상 정지 플래그 전송
        cmd_flags |= OpenCRProtocol::CMD_FLAG_EMERGENCY_STOP;
      } else if (enabled_) {
        // 주행 승인(ENABLE_MOTION)은 컨트롤러가 활성인 동안 계속 보낸다.
        // 정지 명령(0 rad/s)일 때 승인을 끄면 펌웨어가 매번 토크를 끊어 제동/유지가 되지 않기 때문이다.
        // 장애 자동 해제(CLEAR_FAULT)는 보내지 않는다: 모터 HW 오류를 조작만으로 지우면 원인이 남은 채 재발한다.
        // 장애 해제는 /opencr/clear_fault 서비스로만 요청한다.
        cmd_flags |= OpenCRProtocol::CMD_FLAG_ENABLE_MOTION;
      }

      // 4. 최종 계산된 속도 및 명령 플래그를 21바이트 시리얼 명령 패킷으로 포장하여 OpenCR로 전송
      serial_.send_command(send_left_cmd, send_right_cmd, freq, duration_ms, cmd_flags);
    }
    return hardware_interface::return_type::OK;
  }

} // namespace opencr_hardware

// pluginlib 라이브러리에 이 클래스를 ROS 2 시스템이 동적으로 로드할 수 있도록 내보내기 등록
PLUGINLIB_EXPORT_CLASS(opencr_hardware::OpenCRHardwareInterface, hardware_interface::SystemInterface)
