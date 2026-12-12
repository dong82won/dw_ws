#!/usr/bin/env python3
"""
system_status_node.py

ROS 2 Jazzy / TurtleBot3 OpenCR 시스템 상태 통합 모니터링 노드 (Phase 1 최적화 적용)
--------------------------------------------------------------------------------
[기능 요약]
1. OpenCR 펌웨어 v9의 state_flags (32-bit Bitmask) 완전 해석
2. 드라이브 프로필(aux_cmd) 동적 변경을 위한 토픽(/opencr/set_drive_profile) 수신
3. 현재 드라이브 프로파일 상태를 확인할 수 있는 퍼블리셔(/opencr/current_drive_profile) 추가
4. E-STOP / 원치 않는 기울어짐 해소 후 복구 요청 신호(/opencr/clear_fault) 자동 연동
5. 통신 품질 측정(Hz, KB/s) 계산 및 크로스 플랫폼(Intel/AMD/ARM) CPU 온도 감지
"""

import math
from enum import IntFlag

import psutil
import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import Bool, Float32, UInt8, UInt8MultiArray, UInt16MultiArray, UInt32


# ==============================================================================
# 1. StateFlags 비트마스크 정의
# OpenCR 펌웨어에서 던져주는 숫자를 파이썬의 직관적인 클래스 속성으로 분해합니다.
# ==============================================================================
class StateFlags(IntFlag):
    NONE = 0
    INIT = 1 << 0  # 부팅/초기화 중
    NORMAL = 1 << 1  # 정상 구동 중
    WARNING = 1 << 2  # 통신 단절 경고
    EMERGENCY = 1 << 3  # 45도 기울어짐/전압 강하 등 비상 정지 상태
    RECOVERY = 1 << 4  # 안전 복구 시도 중
    COMM_TIMEOUT = 1 << 5
    IMU_FAULT = 1 << 6
    POWER_FAULT = 1 << 7
    MOTOR_FAULT = 1 << 8
    ESTOP = 1 << 9
    DXL_READY = 1 << 10  # 다이나믹셀 토크 인가 완료
    IMU_VALID = 1 << 11
    MOTION_ENABLED = 1 << 12


class DriveProfile:
    NORMAL = 0  # 12.0 rad/s²
    PRECISION = 1  # 3.0 rad/s² (미세 조작용)
    HIGH_SPEED = 2  # 24.0 rad/s² (급가속)
    HEAVY = 3  # 6.0 rad/s² (고하중)


class SystemStatusNode(Node):
    def __init__(self) -> None:
        super().__init__("system_status_node")

        # --- [1] 파라미터 로드 ---
        self.declare_parameter("tilt_threshold_deg", 40.0)
        self.declare_parameter("tilt_clear_deg", 30.0)
        self.declare_parameter("tilt_sample_count", 3)

        self.tilt_threshold_deg = (
            self.get_parameter("tilt_threshold_deg").get_parameter_value().double_value
        )
        self.tilt_clear_deg = (
            self.get_parameter("tilt_clear_deg").get_parameter_value().double_value
        )
        self.tilt_sample_count = (
            self.get_parameter("tilt_sample_count").get_parameter_value().integer_value
        )

        # --- [2] 퍼블리셔 선언 ---
        self.buzzer_pub_ = self.create_publisher(UInt16MultiArray, "/opencr/buzzer", 10)
        self.estop_pub_ = self.create_publisher(Bool, "/opencr/estop", 10)

        # 펌웨어로 명시적 에러 해제 승인을 내리는 퍼블리셔
        self.clear_fault_pub_ = self.create_publisher(Bool, "/opencr/clear_fault", 10)

        # ★ 현재 어떤 드라이브 프로파일이 적용되어 있는지 외부로 알려주는 퍼블리셔
        self.drive_profile_pub_ = self.create_publisher(
            UInt8, "/opencr/current_drive_profile", 10
        )

        self.cli_list_controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )

        # --- [3] 서브스크라이버 선언 ---
        # 펌웨어의 32비트 FSM 및 상태 비트마스크를 수신
        self.sub_state_flags = self.create_subscription(
            UInt32, "/opencr/state_flags", self.state_flags_callback, 10
        )
        self.sub_battery = self.create_subscription(
            Float32, "/opencr/battery_voltage", self.battery_callback, 10
        )
        self.sub_estop = self.create_subscription(
            Bool, "/opencr/estop", self.estop_callback, 10
        )
        self.sub_motor_error = self.create_subscription(
            UInt8MultiArray, "/opencr/motor_error", self.motor_error_callback, 10
        )
        self.sub_torque_state = self.create_subscription(
            UInt8, "/opencr/torque_state", self.torque_state_callback, 10
        )
        self.sub_imu = self.create_subscription(
            Imu, "/imu/data_raw", self.imu_callback, 10
        )
        self.sub_joy = self.create_subscription(Joy, "/joy", self.joy_callback, 10)

        # 터미널에서 가속도 프로파일 변경 명령을 받는 서브스크라이버
        self.sub_set_profile = self.create_subscription(
            UInt8, "/opencr/set_drive_profile", self.set_drive_profile_callback, 10
        )

        # 상태 및 필터 변수 초기화
        self.ready_sound_played = False
        self.estop_active = False
        self.serial_disconnected = False
        self.joy_disconnected = False
        self.torque_unlocked_warned = False
        self.overtilt_warned = False
        self.power_off_warned = False

        self.current_voltage = 12.0
        self.current_state_flags = StateFlags.NONE
        self.current_drive_profile = DriveProfile.NORMAL

        self.last_battery_time = self.get_clock().now()
        self.last_joy_time = self.get_clock().now()

        self.tilt_consecutive_count = 0
        self.battery_low_count = 0

        self.rx_packet_count = 0
        self.last_stat_time = self.get_clock().now()
        self.STATE_PACKET_SIZE_BYTES = 103

        self.timer_controller = self.create_timer(0.5, self.check_controller_status)
        self.timer_health_check = self.create_timer(0.5, self.health_check_loop)

        self.get_logger().info(
            "System Status Monitor Node (Phase 1 Optimized) Started."
        )

    def play_buzzer(self, freq_hz: int, duration_ms: int) -> None:
        msg = UInt16MultiArray()
        msg.data = [int(freq_hz), int(duration_ms)]
        self.buzzer_pub_.publish(msg)

    def publish_estop(self, enable: bool) -> None:
        msg = Bool()
        msg.data = enable
        self.estop_pub_.publish(msg)

    def send_clear_fault(self) -> None:
        """안전이 확보되었을 때 펌웨어의 Recovery FSM 진입을 허가하는 명령"""
        msg = Bool()
        msg.data = True
        self.clear_fault_pub_.publish(msg)
        self.get_logger().info(
            "🔄 Requesting OpenCR Fault Clear (CMD_FLAG_CLEAR_FAULT)..."
        )

    def state_flags_callback(self, msg: UInt32) -> None:
        """펌웨어의 현재 상태를 비트 단위로 파싱하여 추적"""
        try:
            prev_flags = self.current_state_flags
            self.current_state_flags = StateFlags(msg.data)

            # 비정상 상태 진입 시 즉시 로깅
            if not (prev_flags & StateFlags.EMERGENCY) and (
                self.current_state_flags & StateFlags.EMERGENCY
            ):
                self.get_logger().error(
                    f"🚨 OpenCR Entered EMERGENCY State! (Flags: 0x{msg.data:08X})"
                )
        except ValueError:
            self.current_state_flags = StateFlags.NONE

    def set_drive_profile_callback(self, msg: UInt8) -> None:
        """외부에서 들어온 가속도 모드(0~3) 변경 명령을 처리"""
        profile_names = ["NORMAL", "PRECISION", "HIGH_SPEED", "HEAVY"]
        if msg.data in [0, 1, 2, 3]:
            self.current_drive_profile = msg.data
            self.get_logger().info(
                f"🚗 Drive Profile Updated: {profile_names[msg.data]} (ID: {msg.data})"
            )
            self.play_buzzer(2000, 100)

            # ★ 모드 변경 성공 즉시, 현재 모드가 무엇인지 에코용으로 퍼블리시 해줍니다.
            status_msg = UInt8()
            status_msg.data = self.current_drive_profile
            self.drive_profile_pub_.publish(status_msg)
        else:
            self.get_logger().warn(f"⚠️ Invalid Drive Profile ID Received: {msg.data}")

    def battery_callback(self, msg: Float32) -> None:
        self.current_voltage = msg.data
        self.last_battery_time = self.get_clock().now()

        if self.serial_disconnected:
            self.serial_disconnected = False
            self.get_logger().info("▶ Serial Communication Restored!")

    def joy_callback(self, _msg: Joy) -> None:
        self.last_joy_time = self.get_clock().now()
        if self.joy_disconnected:
            self.joy_disconnected = False
            self.get_logger().info("🎮 Joystick Communication Restored!")

    def estop_callback(self, msg: Bool) -> None:
        if msg.data and not self.estop_active:
            self.estop_active = True
            self.get_logger().warn("🚨 E-STOP ACTIVATED! High Pitch Alarm Triggered.")
            self.play_buzzer(3000, 500)
        elif not msg.data and self.estop_active:
            self.estop_active = False
            self.get_logger().info("✅ E-STOP Released.")
            self.play_buzzer(1800, 200)

            # 사람이 조이스틱 버튼을 떼서 안전이 확보되면 명시적으로 복구 승인
            self.send_clear_fault()

    def motor_error_callback(self, msg: UInt8MultiArray) -> None:
        if len(msg.data) >= 2:
            left_err, right_err = msg.data[0], msg.data[1]
            if left_err != 0 or right_err != 0:
                self.get_logger().error(
                    f"⚠️ MOTOR FAULT DETECTED! Left: 0x{left_err:02X}, Right: 0x{right_err:02X}"
                )
                self.play_buzzer(2000, 300)

    def torque_state_callback(self, msg: UInt8) -> None:
        if msg.data != 3 and not self.torque_unlocked_warned:
            self.get_logger().warn("🔓 UNINTENDED TORQUE UNLOCKED! Check Motor Power.")
            self.play_buzzer(1600, 250)
            self.torque_unlocked_warned = True
        elif msg.data == 3:
            self.torque_unlocked_warned = False

    def imu_callback(self, msg: Imu) -> None:
        self.rx_packet_count += 1

        q = msg.orientation
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        sinp = 2 * (q.w * q.y - q.z * q.x)
        pitch = (
            math.degrees(math.asin(sinp))
            if abs(sinp) < 1.0
            else math.copysign(90.0, sinp)
        )

        abs_roll = abs(roll)
        abs_pitch = abs(pitch)

        if abs_roll > self.tilt_threshold_deg or abs_pitch > self.tilt_threshold_deg:
            self.tilt_consecutive_count += 1
            if (
                self.tilt_consecutive_count >= self.tilt_sample_count
                and not self.overtilt_warned
            ):
                self.get_logger().error(
                    f"🔥 OVER-TILT / TIP-OVER RISK! Roll: {roll:.1f}°, Pitch: {pitch:.1f}°"
                )
                self.play_buzzer(2800, 400)
                self.publish_estop(True)
                self.overtilt_warned = True

        elif abs_roll <= self.tilt_clear_deg and abs_pitch <= self.tilt_clear_deg:
            self.tilt_consecutive_count = 0
            if self.overtilt_warned:
                self.get_logger().info(
                    f"✅ Tilt Restored to Normal. Roll: {roll:.1f}°, Pitch: {pitch:.1f}°"
                )
                self.publish_estop(False)

                # 로봇을 똑바로 세우면 명시적으로 복구 승인
                self.send_clear_fault()
                self.overtilt_warned = False

    def check_controller_status(self) -> None:
        if self.ready_sound_played or not self.cli_list_controllers.service_is_ready():
            return
        req = ListControllers.Request()
        future = self.cli_list_controllers.call_async(req)
        future.add_done_callback(self.controller_callback)

    def controller_callback(self, future) -> None:
        exception = future.exception()
        if exception is not None:
            return
        res = future.result()
        for ctrl in res.controller:
            if (
                ctrl.name == "diff_drive_controller"
                and ctrl.state == "active"
                and not self.ready_sound_played
            ):
                self.ready_sound_played = True
                self.get_logger().info(
                    "🎉 Robot System Ready! Triggering Startup Sound."
                )
                self.play_buzzer(2500, 200)
                self.timer_controller.cancel()

    # --- 실시간 건강 검진 루프 (0.5초 주기) ---
    def health_check_loop(self) -> None:
        now = self.get_clock().now()

        # [통신 건강 점검] 패킷 개수와 시간차를 이용해 대역폭 산출
        elapsed_stat_sec = (now - self.last_stat_time).nanoseconds / 1e9
        if elapsed_stat_sec >= 1.0:
            current_rx_hz = self.rx_packet_count / elapsed_stat_sec
            current_kbps = (self.rx_packet_count * self.STATE_PACKET_SIZE_BYTES) / (
                elapsed_stat_sec * 1024.0
            )

            # 100Hz 미달 시 통신 랙 경고
            if current_rx_hz < 80.0 and self.rx_packet_count > 0:
                self.get_logger().warn(
                    f"📡 COMM LAG DETECTED! Rate: {current_rx_hz:.1f} Hz ({current_kbps:.2f} KB/s)"
                )

            # 메트릭 초기화 (메모리 누수 방지)
            self.rx_packet_count = 0
            self.last_stat_time = now

        if (now - self.last_battery_time).nanoseconds / 1e9 > 0.5:
            if not self.serial_disconnected:
                self.get_logger().error(
                    "⚠️ SERIAL TIMEOUT! OpenCR Communication Disconnected (<0.5s)."
                )
                self.serial_disconnected = True
                self.play_buzzer(800, 500)
            return

        if (
            now - self.last_joy_time
        ).nanoseconds / 1e9 > 0.5 and not self.joy_disconnected:
            self.get_logger().warn("🎮 JOYSTICK DISCONNECTED! Stopping input.")
            self.joy_disconnected = True

        # [배터리 디바운싱 필터]
        if self.current_voltage < 5.0:
            self.battery_low_count = 0
            if not self.power_off_warned:
                self.get_logger().warn(
                    f"🔌 12V MAIN POWER OFF ({self.current_voltage:.2f}V). Turn on 12V switch."
                )
                self.play_buzzer(1000, 300)
                self.power_off_warned = True
        else:
            self.power_off_warned = False
            if self.current_voltage <= 10.2:
                self.battery_low_count += 1
                if self.battery_low_count >= 2:
                    self.get_logger().error(
                        f"🔋 CRITICAL BATTERY: {self.current_voltage:.2f}V! Stop Robot!"
                    )
                    self.play_buzzer(1200, 300)
                    self.publish_estop(True)
            elif self.current_voltage <= 10.8:
                self.battery_low_count = 0
                self.get_logger().warn(
                    f"⚠️ LOW BATTERY: {self.current_voltage:.2f}V. Recharge soon."
                )
                self.play_buzzer(1000, 200)
            else:
                self.battery_low_count = 0

        cpu_usage = psutil.cpu_percent(interval=None)
        ram_usage = psutil.virtual_memory().percent

        if cpu_usage > 90.0:
            self.get_logger().warn(f"🖥️ HIGH CPU USAGE: {cpu_usage:.1f}%")
        if ram_usage > 90.0:
            self.get_logger().warn(f"🧠 HIGH RAM USAGE: {ram_usage:.1f}%")

        try:
            temps = psutil.sensors_temperatures()
            if temps:
                # ★ RUF015 린터 에러 완벽 해결: 메모리 낭비 없이 이터레이터 활용
                first_sensor = next(iter(temps.values()), None)
                if first_sensor:
                    cpu_temp = first_sensor[0].current
                    if cpu_temp > 80.0:
                        self.get_logger().warn(f"🔥 HIGH CPU TEMP: {cpu_temp:.1f}°C")
        except (
            AttributeError,
            KeyError,
            IndexError,
            NotImplementedError,
            OSError,
            StopIteration,
        ):
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SystemStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
