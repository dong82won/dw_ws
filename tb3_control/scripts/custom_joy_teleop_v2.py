#!/usr/bin/env python3
"""
custom_joy_teleop.py
TurtleBot3 Burger + ROS 2 Jazzy + OpenCR 5 Core FSM 최적화 조이스틱 텔레옵 노드
- teleop_params.yaml 규격 100% 매핑
- 스틱 축 정렬: Axis 1 (좌측 스틱 상하: 직진) / Axis 3 (우측 스틱 좌우: 회전)
- RB 버튼(Button 5) 상승 엣지(Rising Edge) 비상 정지 토글
- TwistStamped 메시지 규격 준수 (/diff_drive_controller/cmd_vel 50Hz 퍼블리시)
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, UInt16MultiArray


class CustomJoyTeleop(Node):
    def __init__(self) -> None:
        # YAML 파라미터 파일의 'custom_joy_teleop:' 네임스페이스와 1:1 일치
        super().__init__("custom_joy_teleop")

        # --- 1. 파라미터 선언 및 YAML 스펙 기본값 지정 ---
        self.declare_parameter("axis_linear", 1)  # 좌측 스틱 상하 (전/후진)
        self.declare_parameter("axis_angular", 3)  # 우측 스틱 좌우 (좌/우 회전)

        self.declare_parameter("button_deadman", 4)  # LB (데드맨 스위치)
        self.declare_parameter("button_estop", 5)  # RB (비상 정지 토글)

        self.declare_parameter("button_lin_down", 0)  # A (선속도 감소)
        self.declare_parameter("button_ang_up", 1)  # B (각속도 증가)
        self.declare_parameter("button_ang_down", 2)  # X (각속도 감소)
        self.declare_parameter("button_lin_up", 3)  # Y (선속도 증가)

        self.declare_parameter("scale_linear", 1.0)  # 직진 방향 스케일
        self.declare_parameter("scale_angular", 1.0)  # 회전 방향 스케일

        self.declare_parameter("initial_max_linear_vel", 0.1)  # 초기 최대 선속도 [m/s]
        self.declare_parameter(
            "initial_max_angular_vel", 1.0
        )  # 초기 최대 각속도 [rad/s]

        self.declare_parameter("linear_step", 0.01)  # 선속도 가감산 단계
        self.declare_parameter("angular_step", 0.2)  # 각속도 가감산 단계

        self.declare_parameter("alpha_linear", 0.3)  # LPF 가속 계수
        self.declare_parameter("alpha_angular", 0.3)  # LPF 가속 계수
        self.declare_parameter("deadzone", 0.05)  # 스틱 불감대 영역

        self._load_parameters()
        self.add_on_set_parameters_callback(self.parameter_callback)

        # --- 2. QoS 및 통신 인터페이스 설정 ---
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ROS 2 Jazzy diff_drive_controller 표준 속도 퍼블리셔
        self.cmd_vel_pub_ = self.create_publisher(
            TwistStamped, "/diff_drive_controller/cmd_vel", qos_profile
        )

        # OpenCR 하드웨어 비상 정지(E-STOP) 연동 퍼블리셔
        self.estop_pub_ = self.create_publisher(Bool, "/opencr/estop", qos_profile)

        # OpenCR 부저 제어 퍼블리셔
        self.buzzer_pub_ = self.create_publisher(
            UInt16MultiArray, "/opencr/buzzer", qos_profile
        )

        # 조이스틱 입력 서브스크라이버
        self.subscription = self.create_subscription(
            Joy, "joy", self.joy_callback, qos_profile
        )

        # --- 3. 내부 제어 변수 ---
        self.ABSOLUTE_MAX_LINEAR = 0.22  # TurtleBot3 Burger 물리적 최대 선속도 [m/s]
        self.ABSOLUTE_MAX_ANGULAR = 2.5  # TurtleBot3 Burger 물리적 최대 각속도 [rad/s]

        self.last_buttons: list[int] = []
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0
        # 마지막으로 0이 아닌 속도를 발행했는지 여부.
        # 조이스틱이 정지 상태이면 0 속도를 계속 보내지 않아 도킹 등 다른 노드의 /cmd_vel 명령을 가리지 않는다.
        self.sent_nonzero = False

        self.last_joy_time = self.get_clock().now()
        self.timeout_sec = 0.5  # 조이스틱 신호 두절 타임아웃 [s]

        self.is_timeout = False
        self.is_estop_active = False

        # --- 4. 50Hz (20ms) 고정 주기 제어 타이머 ---
        self.timer = self.create_timer(0.02, self.control_loop_callback)
        self.get_logger().info(
            "🚀 [Joy Teleop] 파라미터 매핑 완료 (Axis L:1 / A:3 | Button LB:4 / RB:5)"
        )

    def _load_parameters(self) -> None:
        """파라미터 일괄 로드"""
        self.axis_linear = (
            self.get_parameter("axis_linear").get_parameter_value().integer_value
        )
        self.axis_angular = (
            self.get_parameter("axis_angular").get_parameter_value().integer_value
        )

        self.btn_deadman = (
            self.get_parameter("button_deadman").get_parameter_value().integer_value
        )
        self.btn_estop = (
            self.get_parameter("button_estop").get_parameter_value().integer_value
        )

        self.btn_lin_up = (
            self.get_parameter("button_lin_up").get_parameter_value().integer_value
        )
        self.btn_lin_down = (
            self.get_parameter("button_lin_down").get_parameter_value().integer_value
        )
        self.btn_ang_up = (
            self.get_parameter("button_ang_up").get_parameter_value().integer_value
        )
        self.btn_ang_down = (
            self.get_parameter("button_ang_down").get_parameter_value().integer_value
        )

        self.scale_linear = (
            self.get_parameter("scale_linear").get_parameter_value().double_value
        )
        self.scale_angular = (
            self.get_parameter("scale_angular").get_parameter_value().double_value
        )

        self.max_linear_vel = (
            self.get_parameter("initial_max_linear_vel")
            .get_parameter_value()
            .double_value
        )
        self.max_angular_vel = (
            self.get_parameter("initial_max_angular_vel")
            .get_parameter_value()
            .double_value
        )
        self.linear_step = (
            self.get_parameter("linear_step").get_parameter_value().double_value
        )
        self.angular_step = (
            self.get_parameter("angular_step").get_parameter_value().double_value
        )
        self.alpha_linear = (
            self.get_parameter("alpha_linear").get_parameter_value().double_value
        )
        self.alpha_angular = (
            self.get_parameter("alpha_angular").get_parameter_value().double_value
        )
        self.deadzone = (
            self.get_parameter("deadzone").get_parameter_value().double_value
        )

    def parameter_callback(self, params: list[Parameter]) -> SetParametersResult:
        """런타임 동적 파라미터 변경 콜백"""
        for param in params:
            if hasattr(self, param.name):
                setattr(self, param.name, param.value)
        return SetParametersResult(successful=True)

    def apply_deadzone_and_rescale(self, raw_value: float) -> float:
        """데드존 필터링 및 선형 재스케일링"""
        if abs(raw_value) < self.deadzone:
            return 0.0
        sign = 1.0 if raw_value > 0 else -1.0
        return sign * (abs(raw_value) - self.deadzone) / (1.0 - self.deadzone)

    def play_buzzer_sound(self, freq: int, duration_ms: int) -> None:
        """부저음 출력 토픽 퍼블리시"""
        msg = UInt16MultiArray()
        msg.data = [freq, duration_ms]
        self.buzzer_pub_.publish(msg)

    def joy_callback(self, msg: Joy) -> None:
        """조이스틱 이벤트 수신 콜백"""
        self.last_joy_time = self.get_clock().now()

        if self.is_timeout:
            self.get_logger().info("🟢 조이스틱 통신 신호 복구 완료.")
            self.is_timeout = False

        if len(self.last_buttons) != len(msg.buttons):
            self.last_buttons = [0] * len(msg.buttons)

        # --- 1. E-STOP 상승 엣지(Rising Edge) 토글 (RB 버튼: 5번) ---
        if (
            len(msg.buttons) > self.btn_estop
            and msg.buttons[self.btn_estop] == 1
            and self.last_buttons[self.btn_estop] == 0
        ):
            self.is_estop_active = not self.is_estop_active
            if self.is_estop_active:
                self.get_logger().warn(
                    "🔴 [E-STOP] 비상 정지 발동! OpenCR 모터 토크 OFF"
                )
                self.play_buzzer_sound(2000, 300)
            else:
                self.get_logger().info("🟢 [E-STOP] 비상 정지 해제! 정상 주행 대기")
                self.play_buzzer_sound(1000, 150)

        # --- 2. 최대 속도 한계 가감산 (상승 엣지 감지) ---
        if not self.is_estop_active:
            if (
                len(msg.buttons) > self.btn_lin_up
                and msg.buttons[self.btn_lin_up] == 1
                and self.last_buttons[self.btn_lin_up] == 0
            ):
                self.max_linear_vel = min(
                    self.ABSOLUTE_MAX_LINEAR, self.max_linear_vel + self.linear_step
                )
                self.get_logger().info(
                    f"⬆️ 선속도 한계 증가: {self.max_linear_vel:.2f} m/s"
                )
                self.play_buzzer_sound(1200, 50)

            elif (
                len(msg.buttons) > self.btn_lin_down
                and msg.buttons[self.btn_lin_down] == 1
                and self.last_buttons[self.btn_lin_down] == 0
            ):
                self.max_linear_vel = max(0.0, self.max_linear_vel - self.linear_step)
                self.get_logger().info(
                    f"⬇️ 선속도 한계 감소: {self.max_linear_vel:.2f} m/s"
                )
                self.play_buzzer_sound(800, 50)

            if (
                len(msg.buttons) > self.btn_ang_up
                and msg.buttons[self.btn_ang_up] == 1
                and self.last_buttons[self.btn_ang_up] == 0
            ):
                self.max_angular_vel = min(
                    self.ABSOLUTE_MAX_ANGULAR, self.max_angular_vel + self.angular_step
                )
                self.get_logger().info(
                    f"⬆️ 각속도 한계 증가: {self.max_angular_vel:.2f} rad/s"
                )
                self.play_buzzer_sound(1200, 50)

            elif (
                len(msg.buttons) > self.btn_ang_down
                and msg.buttons[self.btn_ang_down] == 1
                and self.last_buttons[self.btn_ang_down] == 0
            ):
                self.max_angular_vel = max(
                    0.0, self.max_angular_vel - self.angular_step
                )
                self.get_logger().info(
                    f"⬇️ 각속도 한계 감소: {self.max_angular_vel:.2f} rad/s"
                )
                self.play_buzzer_sound(800, 50)

        self.last_buttons = list(msg.buttons)

        # --- 3. 스틱 입력 추출 및 목표 속도 산출 ---
        is_deadman = (
            len(msg.buttons) > self.btn_deadman and msg.buttons[self.btn_deadman] == 1
        )

        if self.is_estop_active:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

        elif is_deadman:
            raw_linear = (
                msg.axes[self.axis_linear] * self.scale_linear
                if len(msg.axes) > self.axis_linear
                else 0.0
            )
            raw_angular = (
                msg.axes[self.axis_angular] * self.scale_angular
                if len(msg.axes) > self.axis_angular
                else 0.0
            )

            clean_linear = self.apply_deadzone_and_rescale(raw_linear)
            clean_angular = self.apply_deadzone_and_rescale(raw_angular)

            self.target_linear_vel = clean_linear * self.max_linear_vel
            self.target_angular_vel = clean_angular * self.max_angular_vel

        else:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

    def control_loop_callback(self) -> None:
        """50Hz 고정 주기 제어 타이머 콜백"""
        elapsed_time = (self.get_clock().now() - self.last_joy_time).nanoseconds / 1e9
        if elapsed_time > self.timeout_sec:
            if not self.is_timeout:
                self.get_logger().warn(
                    f"🚨 조이스틱 신호 두절 (타임아웃 > {self.timeout_sec}s)! 로봇 정지"
                )
                self.is_timeout = True
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

        if self.is_estop_active or self.is_timeout:
            self.current_linear_vel = 0.0
            self.current_angular_vel = 0.0
        else:
            diff_linear = self.target_linear_vel - self.current_linear_vel
            diff_angular = self.target_angular_vel - self.current_angular_vel

            self.current_linear_vel += (
                diff_linear * self.alpha_linear
                if abs(diff_linear) >= 0.005
                else diff_linear
            )
            self.current_angular_vel += (
                diff_angular * self.alpha_angular
                if abs(diff_angular) >= 0.005
                else diff_angular
            )

        # E-STOP 상태 50Hz 지속 전송
        estop_msg = Bool()
        estop_msg.data = self.is_estop_active
        self.estop_pub_.publish(estop_msg)

        # 정지 상태에서는 발행하지 않는다 (단, 0이 아닌 명령 직후의 정지 명령 1회는 보낸다).
        # 이렇게 해야 Nav2 docking 등 다른 노드가 /diff_drive_controller/cmd_vel 을 사용할 수 있다.
        is_moving = (
            abs(self.current_linear_vel) > 1e-6 or abs(self.current_angular_vel) > 1e-6
        )
        if not is_moving and not self.sent_nonzero:
            return
        self.sent_nonzero = is_moving

        # TwistStamped 50Hz 속도 명령 지속 전송
        stamp_msg = TwistStamped()
        stamp_msg.header.stamp = self.get_clock().now().to_msg()
        stamp_msg.header.frame_id = "base_link"

        stamp_msg.twist.linear.x = self.current_linear_vel
        stamp_msg.twist.angular.z = self.current_angular_vel

        self.cmd_vel_pub_.publish(stamp_msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CustomJoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("조이스틱 텔레옵 노드가 안전하게 종료되었습니다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
