"""Telemetry heartbeat bridge logging camera/LiDAR readiness for EdgeAgent MCP."""

from __future__ import annotations

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan


class EdgeAgentBridgeNode(Node):
    """Monitors Gazebo TurtleBot3 topics and confirms live telemetry streams."""

    def __init__(self) -> None:
        super().__init__("edgeagent_bridge_node")
        self._counts = {"odom": 0, "scan": 0, "image": 0}
        self.create_subscription(Odometry, "/odom", lambda _m: self._bump("odom"), 10)
        self.create_subscription(LaserScan, "/scan", lambda _m: self._bump("scan"), 10)
        self.create_subscription(Image, "/camera/image_raw", lambda _m: self._bump("image"), 10)
        self.create_timer(5.0, self._report)

    def _bump(self, key: str) -> None:
        self._counts[key] += 1

    def _report(self) -> None:
        self.get_logger().info(
            f"Telemetry stream counts: odom={self._counts['odom']} "
            f"scan={self._counts['scan']} image={self._counts['image']}"
        )


def main() -> None:
    rclpy.init()
    node = EdgeAgentBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
