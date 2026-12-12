#!/usr/bin/env python3
"""
custom_joy_teleop.py

ROS 2 Jazzy 조이스틱 텔레옵 노드 (50Hz 지속 하트비트)
- custom_joy_teleop (copy).py 조이스틱 매핑 기준 완벽 동기화
- Axis 1 (전후진: Linear Velocity, Scale +1.0)
- Axis 2 (좌우 회전: Angular Velocity, Scale +1.0)
- LB 버튼(buttons[4]): Deadman Switch (눌렀을 때만 이동 허용)
- RB 버튼(buttons[5]): E-STOP 토픽 (/opencr/estop) 발행 ➔ OpenCR 적색 LED 10Hz 점멸 연동
- Y/A 버튼(buttons[3]/[1]): 선속도 증감
- B/X 버튼(buttons[2]/[0]): 각속도 증감
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class CustomJoyTeleop(Node):
    def __init__(self):
        super().__init__("custom_joy_teleop")

        # TwistStamped 타입 퍼블리셔 (Jazzy diff_drive_controller 연동)
        self.publisher_ = self.create_publisher(
            TwistStamped, "/diff_drive_controller/cmd_vel", 10
        )
        self.cmd_vel_pub_ = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        self.estop_pub_ = self.create_publisher(Bool, "/opencr/estop", 10)
        self.subscription = self.create_subscription(Joy, "joy", self.joy_callback, 10)

        # 기본 파라미터 선언
        self.declare_parameter("initial_max_linear_vel", 0.1)
        self.declare_parameter("initial_max_angular_vel", 0.5)

        self.declare_parameter("linear_step", 0.03)
        self.declare_parameter("angular_step", 0.1)
        self.declare_parameter("alpha_linear", 0.7)
        self.declare_parameter("alpha_angular", 0.7)
        self.declare_parameter("deadzone", 0.05)

        # ★ [copy 원본 기준 축 및 부호 매핑 동기화]
        self.declare_parameter("axis_linear", 1)  # 전후진: Axis 1 (copy 기준)
        self.declare_parameter("axis_angular", 2)  # 좌우 회전: Axis 2 (copy 기준)
        self.declare_parameter("scale_linear", 1.0)  # 전후진 부호 스케일 (+1.0)
        self.declare_parameter("scale_angular", -1.0)  # 회전 부호 스케일 (+1.0)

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

        self.axis_linear_idx = (
            self.get_parameter("axis_linear").get_parameter_value().integer_value
        )
        self.axis_angular_idx = (
            self.get_parameter("axis_angular").get_parameter_value().integer_value
        )
        self.scale_linear = (
            self.get_parameter("scale_linear").get_parameter_value().double_value
        )
        self.scale_angular = (
            self.get_parameter("scale_angular").get_parameter_value().double_value
        )

        self.ABSOLUTE_MAX_LINEAR = 0.22
        self.ABSOLUTE_MAX_ANGULAR = 2.5

        self.last_buttons = []
        self.target_linear_vel = 0.0
        self.target_angular_vel = 0.0
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0

        self.last_joy_time = self.get_clock().now()
        self.timeout_sec = 0.5
        self.is_timeout = False
        self.is_estop_active = False

        self.timer = self.create_timer(0.02, self.control_loop_callback)
        self.get_logger().info(
            f"Custom Joy Teleop Node Started (Linear Axis: {self.axis_linear_idx}, Angular Axis: {self.axis_angular_idx})."
        )

    def joy_callback(self, msg):
        self.last_joy_time = self.get_clock().now()

        if self.is_timeout:
            self.get_logger().info("Joystick signal restored.")
            self.is_timeout = False

        if len(self.last_buttons) != len(msg.buttons):
            self.last_buttons = [0] * len(msg.buttons)

        # Y/A 버튼 (buttons[3]/[1]): 선속도 증감 (copy 기준)
        if len(msg.buttons) > 3 and msg.buttons[3] == 1 and self.last_buttons[3] == 0:
            self.max_linear_vel = min(
                self.ABSOLUTE_MAX_LINEAR,
                self.max_linear_vel + self.linear_step,
            )
            self.get_logger().info(f"Linear Speed UP: {self.max_linear_vel:.2f} m/s")
        elif len(msg.buttons) > 1 and msg.buttons[1] == 1 and self.last_buttons[1] == 0:
            self.max_linear_vel = max(0.0, self.max_linear_vel - self.linear_step)
            self.get_logger().info(f"Linear Speed DOWN: {self.max_linear_vel:.2f} m/s")

        # B/X 버튼 (buttons[2]/[0]): 각속도 증감 (copy 기준)
        if len(msg.buttons) > 2 and msg.buttons[2] == 1 and self.last_buttons[2] == 0:
            self.max_angular_vel = min(
                self.ABSOLUTE_MAX_ANGULAR,
                self.max_angular_vel + self.angular_step,
            )
            self.get_logger().info(
                f"Angular Speed UP: {self.max_angular_vel:.2f} rad/s"
            )
        elif len(msg.buttons) > 0 and msg.buttons[0] == 1 and self.last_buttons[0] == 0:
            self.max_angular_vel = max(0.0, self.max_angular_vel - self.angular_step)
            self.get_logger().info(
                f"Angular Speed DOWN: {self.max_angular_vel:.2f} rad/s"
            )

        self.last_buttons = list(msg.buttons)

        # RB 버튼 (buttons[5]): E-Stop
        is_estop = len(msg.buttons) > 5 and msg.buttons[5] == 1
        # LB 버튼 (buttons[4]): Deadman Switch
        is_deadman = len(msg.buttons) > 4 and msg.buttons[4] == 1

        if is_estop != self.is_estop_active:
            self.is_estop_active = is_estop
            estop_msg = Bool()
            estop_msg.data = is_estop
            self.estop_pub_.publish(estop_msg)

        if is_estop:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0
            self.current_linear_vel = 0.0
            self.current_angular_vel = 0.0
            self.get_logger().warn("E-STOP ACTIVATED!", throttle_duration_sec=1.0)
        elif is_deadman:
            # Axis 1 (전후진), Axis 2 (회전)
            raw_linear = (
                msg.axes[self.axis_linear_idx] * self.scale_linear
                if len(msg.axes) > self.axis_linear_idx
                else 0.0
            )
            raw_angular = (
                msg.axes[self.axis_angular_idx] * self.scale_angular
                if len(msg.axes) > self.axis_angular_idx
                else 0.0
            )

            clean_linear = self.apply_deadzone_and_rescale(raw_linear)
            clean_angular = self.apply_deadzone_and_rescale(raw_angular)

            self.target_linear_vel = clean_linear * self.max_linear_vel
            self.target_angular_vel = clean_angular * self.max_angular_vel
        else:
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

    def apply_deadzone_and_rescale(self, raw_value):
        if abs(raw_value) < self.deadzone:
            return 0.0
        sign = 1.0 if raw_value > 0 else -1.0
        return sign * (abs(raw_value) - self.deadzone) / (1.0 - self.deadzone)

    def control_loop_callback(self):
        elapsed_time = (self.get_clock().now() - self.last_joy_time).nanoseconds / 1e9
        if elapsed_time > self.timeout_sec:
            if not self.is_timeout:
                self.get_logger().warn("Joystick timeout! Stopping robot.")
                self.is_timeout = True
            self.target_linear_vel = 0.0
            self.target_angular_vel = 0.0

        diff_linear = self.target_linear_vel - self.current_linear_vel
        diff_angular = self.target_angular_vel - self.current_angular_vel

        if abs(diff_linear) < 0.005:
            self.current_linear_vel = self.target_linear_vel
        else:
            self.current_linear_vel += diff_linear * self.alpha_linear

        if abs(diff_angular) < 0.005:
            self.current_angular_vel = self.target_angular_vel
        else:
            self.current_angular_vel += diff_angular * self.alpha_angular

        # TwistStamped 메시지 발행
        stamp_msg = TwistStamped()
        stamp_msg.header.stamp = self.get_clock().now().to_msg()
        stamp_msg.header.frame_id = "base_footprint"
        stamp_msg.twist.linear.x = self.current_linear_vel
        stamp_msg.twist.angular.z = self.current_angular_vel

        self.publisher_.publish(stamp_msg)
        self.cmd_vel_pub_.publish(stamp_msg)

        self.get_logger().info(
            f"🟢 [Running] Joy Teleop Active | Linear: {self.current_linear_vel:.2f} m/s, Angular: {self.current_angular_vel:.2f} rad/s",
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = CustomJoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Teleop Node Stopped.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
