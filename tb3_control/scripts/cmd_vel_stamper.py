#!/usr/bin/env python3
"""Bridge plain Twist commands (e.g. teleop_twist_keyboard on /cmd_vel) to the
diff_drive_controller, which expects TwistStamped on /diff_drive_controller/cmd_vel
(use_stamped_vel: true).

teleop_twist_keyboard publishes only when a key is pressed, so the latest command is
re-sent at `rate` Hz for at most `hold_timeout` seconds after it was received. When the
teleop goes quiet, the relay stops forwarding and the robot stops.
"""

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class CmdVelStamper(Node):

    def __init__(self) -> None:
        super().__init__('cmd_vel_stamper')

        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('hold_timeout', 0.5)

        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.hold_timeout = self.get_parameter('hold_timeout').get_parameter_value().double_value
        rate = self.get_parameter('rate').get_parameter_value().double_value
        in_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        out_topic = self.get_parameter('output_topic').get_parameter_value().string_value

        self.latest: Twist | None = None
        self.last_rx_time = None

        self.pub = self.create_publisher(TwistStamped, out_topic, 10)
        self.sub = self.create_subscription(Twist, in_topic, self._on_twist, 10)
        self.timer = self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(f'{in_topic} (Twist) -> {out_topic} (TwistStamped)')

    def _on_twist(self, msg: Twist) -> None:
        self.latest = msg
        self.last_rx_time = self.get_clock().now()

    def _on_timer(self) -> None:
        if self.latest is None or self.last_rx_time is None:
            return
        age = (self.get_clock().now() - self.last_rx_time).nanoseconds * 1e-9
        if age > self.hold_timeout:
            return

        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.twist = self.latest
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelStamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
