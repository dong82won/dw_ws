"""ROS 2 node: detect a V-shaped reflector in /scan and publish its pose.

Published topic:
    /v_mark/pose (geometry_msgs/PoseStamped) in the scan frame.
    Position = V apex, orientation yaw = direction from apex into the V opening.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from tb3_docking.v_mark_geometry import (
    VMarkParams,
    detect_v_mark,
    scan_to_points,
)


class VMarkDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("v_mark_detector")

        defaults = VMarkParams()
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("intensity_min", defaults.intensity_min)
        self.declare_parameter("range_min", defaults.range_min)
        self.declare_parameter("range_max", defaults.range_max)
        self.declare_parameter("cluster_gap", defaults.cluster_gap)
        self.declare_parameter("min_points", defaults.min_points)
        self.declare_parameter("min_arm_length", defaults.min_arm_length)
        self.declare_parameter("max_arm_length", defaults.max_arm_length)
        self.declare_parameter("max_line_residual", defaults.max_line_residual)
        self.declare_parameter("v_angle_min_deg", defaults.v_angle_min_deg)
        self.declare_parameter("v_angle_max_deg", defaults.v_angle_max_deg)
        self.declare_parameter("max_apex_distance", defaults.max_apex_distance)
        self.declare_parameter("corner_split_dev", defaults.corner_split_dev)

        self.params = self._load_params()

        self.pose_pub = self.create_publisher(PoseStamped, "/v_mark/pose", 10)
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.get_parameter("scan_topic").get_parameter_value().string_value,
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self._warned_no_intensity = False
        self.get_logger().info("V-mark detector started")

    def _load_params(self) -> VMarkParams:
        def f(name: str) -> float:
            return self.get_parameter(name).get_parameter_value().double_value

        def i(name: str) -> int:
            return self.get_parameter(name).get_parameter_value().integer_value

        return VMarkParams(
            intensity_min=f("intensity_min"),
            range_min=f("range_min"),
            range_max=f("range_max"),
            cluster_gap=f("cluster_gap"),
            min_points=i("min_points"),
            min_arm_length=f("min_arm_length"),
            max_arm_length=f("max_arm_length"),
            max_line_residual=f("max_line_residual"),
            v_angle_min_deg=f("v_angle_min_deg"),
            v_angle_max_deg=f("v_angle_max_deg"),
            max_apex_distance=f("max_apex_distance"),
            corner_split_dev=f("corner_split_dev"),
        )

    def scan_callback(self, msg: LaserScan) -> None:
        if len(msg.intensities) == 0 and not self._warned_no_intensity:
            self.get_logger().warn(
                "LaserScan has no intensities; V-mark detection disabled"
            )
            self._warned_no_intensity = True
            return

        points = scan_to_points(
            msg.ranges, msg.intensities, msg.angle_min, msg.angle_increment, self.params
        )
        detection = detect_v_mark(points, self.params)
        if detection is None:
            return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = detection.apex[0]
        pose.pose.position.y = detection.apex[1]
        pose.pose.orientation.z = math.sin(detection.heading / 2.0)
        pose.pose.orientation.w = math.cos(detection.heading / 2.0)
        self.pose_pub.publish(pose)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VMarkDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
