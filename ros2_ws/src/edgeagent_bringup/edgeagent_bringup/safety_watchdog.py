"""ROS 2 cmd_vel safety gate: velocity clamp, proximity stop, and command watchdog."""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class SafetyWatchdogNode(Node):
    """Subscribes to /cmd_vel_raw and /scan, publishes guarded commands on /cmd_vel."""

    def __init__(self) -> None:
        super().__init__("edgeagent_safety_watchdog")
        self.declare_parameter("max_linear_mps", 0.20)
        self.declare_parameter("max_angular_rps", 1.50)
        self.declare_parameter("stop_distance_m", 0.42)
        self.declare_parameter("front_arc_half_deg", 45.0)
        self.declare_parameter("cmd_timeout_s", 0.50)

        self._front_min = float("inf")
        self._last_cmd_time = self.get_clock().now()
        self._last_cmd = Twist()

        self._pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel_raw", self._on_cmd, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_timer(0.05, self._on_timer)

    def _on_scan(self, msg: LaserScan) -> None:
        half_rad = math.radians(float(self.get_parameter("front_arc_half_deg").value))
        nearest = float("inf")
        for idx, r in enumerate(msg.ranges):
            angle = msg.angle_min + idx * msg.angle_increment
            # Normalize to [-pi, pi]
            angle = (angle + math.pi) % (2.0 * math.pi) - math.pi
            if abs(angle) <= half_rad and math.isfinite(r) and r >= msg.range_min:
                nearest = min(nearest, r)
        self._front_min = nearest

    def _on_cmd(self, msg: Twist) -> None:
        max_lin = float(self.get_parameter("max_linear_mps").value)
        max_ang = float(self.get_parameter("max_angular_rps").value)
        stop_d = float(self.get_parameter("stop_distance_m").value)

        safe = Twist()
        lin = max(-max_lin, min(max_lin, msg.linear.x))
        ang = max(-max_ang, min(max_ang, msg.angular.z))
        if lin > 0.0 and self._front_min < stop_d:
            self.get_logger().warn(
                f"Proximity stop triggered: front_min={self._front_min:.2f}m < {stop_d:.2f}m"
            )
            lin = 0.0
        safe.linear.x = lin
        safe.angular.z = ang
        self._last_cmd = safe
        self._last_cmd_time = self.get_clock().now()
        self._pub.publish(safe)

    def _on_timer(self) -> None:
        timeout = float(self.get_parameter("cmd_timeout_s").value)
        elapsed = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if elapsed > timeout and (self._last_cmd.linear.x != 0.0 or self._last_cmd.angular.z != 0.0):
            self._last_cmd = Twist()
            self._pub.publish(self._last_cmd)


def main() -> None:
    rclpy.init()
    node = SafetyWatchdogNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
