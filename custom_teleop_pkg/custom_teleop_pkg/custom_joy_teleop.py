import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy


class CustomJoyTeleop(Node):
    def __init__(self) -> None:
        super().__init__("custom_joy_teleop")

        # --- 1. 파라미터 선언 ---
        self.declare_parameter("axis_linear", 1)       # 좌측 스틱 상하
        self.declare_parameter("axis_angular", 3)      # 우측 스틱 좌우
        self.declare_parameter("button_deadman", 4)    # LB / LT
        self.declare_parameter("button_estop", 5)      # RB / RT

        self.declare_parameter("button_lin_down", 0)   # A
        self.declare_parameter("button_ang_up", 1)     # B
        self.declare_parameter("button_ang_down", 2)   # X
        self.declare_parameter("button_lin_up", 3)     # Y


        self.declare_parameter("initial_max_linear_vel", 0.1)
        self.declare_parameter("initial_max_angular_vel", 1.0)

        self.declare_parameter("linear_step", 0.01)
        self.declare_parameter("angular_step", 0.2)

        self.declare_parameter("alpha_linear", 0.3)
        self.declare_parameter("alpha_angular", 0.3)

        self.declare_parameter("deadzone", 0.05)

        self._load_parameters()

        # 런타임 파라미터 변경 콜백 등록
        self.add_on_set_parameters_callback(self.parameter_callback)

        # --- 2. QoS 및 통신 인터페이스 설정 ---
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.publisher_ = self.create_publisher(Twist, "cmd_vel", qos_profile)
        self.subscription = self.create_subscription(
            Joy, "joy", self.joy_callback, qos_profile
        )

        # --- 3. 내부 상태 변수 ---
        self.last_buttons: list[int] = []
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0

        self.last_joy_time = self.get_clock().now()
        self.timeout_sec = 0.5
        self.is_timeout = False

        # 50Hz (0.02초) 제어 루프 타이머
        self.timer = self.create_timer(0.02, self.control_loop_callback)
        self.get_logger().info("Custom Teleop Node Initialized successfully.")

    def _load_parameters(self) -> None:
        """파라미터 변수 일괄 로드"""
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

    def parameter_callback(self, params: list) -> SetParametersResult:
        """ros2 param set 명령으로 런타임 동적 파라미터 변경 지원"""
        for param in params:
            if param.name == "alpha_linear":
                self.alpha_linear = float(param.value)
            elif param.name == "alpha_angular":
                self.alpha_angular = float(param.value)
            elif param.name == "deadzone":
                self.deadzone = float(param.value)
            elif param.name == "initial_max_linear_vel":
                self.max_linear_vel = float(param.value)
            elif param.name == "initial_max_angular_vel":
                self.max_angular_vel = float(param.value)
        return SetParametersResult(successful=True)

    def joy_callback(self, msg: Joy) -> None:
        self.last_joy_time = self.get_clock().now()

        if self.is_timeout:
            self.get_logger().info("Joystick signal restored.")
            self.is_timeout = False

        if len(self.last_buttons) != len(msg.buttons):
            self.last_buttons = [0] * len(msg.buttons)

        # --- 1. Edge Trigger 속도 가감산 ---
        if (
            msg.buttons[self.btn_lin_up] == 1
            and self.last_buttons[self.btn_lin_up] == 0
        ):
            self.max_linear_vel += self.linear_step
            self.get_logger().info(f"Linear Speed UP: {self.max_linear_vel:.2f} m/s")
        elif (
            msg.buttons[self.btn_lin_down] == 1
            and self.last_buttons[self.btn_lin_down] == 0
        ):
            self.max_linear_vel = max(0.0, self.max_linear_vel - self.linear_step)
            self.get_logger().info(f"Linear Speed DOWN: {self.max_linear_vel:.2f} m/s")

        if (
            msg.buttons[self.btn_ang_up] == 1
            and self.last_buttons[self.btn_ang_up] == 0
        ):
            self.max_angular_vel += self.angular_step
            self.get_logger().info(f"Angular Speed UP: {self.max_angular_vel:.2f} rad/s")
        elif (
            msg.buttons[self.btn_ang_down] == 1
            and self.last_buttons[self.btn_ang_down] == 0
        ):
            self.max_angular_vel = max(0.0, self.max_angular_vel - self.angular_step)
            self.get_logger().info(
                f"Angular Speed DOWN: {self.max_angular_vel:.2f} rad/s"
            )

        self.last_buttons = list(msg.buttons)

        # --- 2. 비상 정지 및 주행 스위치 ---
        if msg.buttons[self.btn_estop] == 1:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0
            self.current_linear_vel = 0.0
            self.current_angular_vel = 0.0
            self.get_logger().warn("E-STOP ACTIVATED!", throttle_duration_sec=1.0)

        elif msg.buttons[self.btn_deadman] == 1:
            clean_linear = self.apply_deadzone_and_rescale(msg.axes[self.axis_linear])
            clean_angular = self.apply_deadzone_and_rescale(msg.axes[self.axis_angular])

            self.target_linear_vel = clean_linear * self.max_linear_vel
            self.target_angular_vel = clean_angular * self.max_angular_vel

        else:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

    def apply_deadzone_and_rescale(self, raw_value: float) -> float:
        if abs(raw_value) < self.deadzone:
            return 0.0
        sign = 1.0 if raw_value > 0 else -1.0
        return sign * (abs(raw_value) - self.deadzone) / (1.0 - self.deadzone)

    def control_loop_callback(self) -> None:
        # Watchdog 타임아웃
        elapsed_time = (self.get_clock().now() - self.last_joy_time).nanoseconds / 1e9
        if elapsed_time > self.timeout_sec:
            if not self.is_timeout:
                self.get_logger().warn("Joystick timeout! Stopping robot.")
                self.is_timeout = True
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

        # Low-pass Filter 적용
        diff_linear = self.target_linear_vel - self.current_linear_vel
        diff_angular = self.target_angular_vel - self.current_angular_vel

        self.current_linear_vel += (
            diff_linear * self.alpha_linear
            if abs(diff_linear) >= 0.005
            else self.target_linear_vel
        )
        self.current_angular_vel += (
            diff_angular * self.alpha_angular
            if abs(diff_angular) >= 0.005
            else self.target_angular_vel
        )

        # Twist 발행
        twist = Twist()
        twist.linear.x = self.current_linear_vel
        twist.angular.z = self.current_angular_vel
        self.publisher_.publish(twist)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CustomJoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Teleop Node Stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
