"""Live ROS 2 / Gazebo backend adapter (requires WSL2 Ubuntu + ROS 2 Humble/Jazzy)."""

from __future__ import annotations

import math
import threading
import time

import numpy as np

from edgeagent.config import EdgeAgentConfig, load_config
from edgeagent.sim.backend import CameraFrame, LidarScan, Pose2D, RobotState, VelocityCmd


class Ros2GazeboBackend:
    """Connects EdgeAgent MCP tools to live ROS 2 topics published by Gazebo TurtleBot3."""

    backend_name: str = "ros2_gazebo"

    def __init__(self, config: EdgeAgentConfig | None = None) -> None:
        self.config = config or load_config()
        try:
            import rclpy  # type: ignore[import-not-found]
            from geometry_msgs.msg import Twist  # type: ignore[import-not-found]
            from nav_msgs.msg import Odometry  # type: ignore[import-not-found]
            from sensor_msgs.msg import Image as RosImage  # type: ignore[import-not-found]
            from sensor_msgs.msg import LaserScan  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "ROS 2 Python packages (rclpy) are not installed in this environment. "
                "Run inside WSL2 Ubuntu after ./scripts/setup_wsl_ros2.sh, "
                "or use RaycastSimBackend (--backend sim)."
            ) from exc

        self._rclpy = rclpy
        self._Twist = Twist
        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node("edgeagent_mcp_backend")
        self._lock = threading.Lock()
        self._pose = Pose2D(0.0, 0.0, 0.0)
        self._vel = VelocityCmd(0.0, 0.0)
        self._latest_scan: LidarScan | None = None
        self._latest_frame: CameraFrame | None = None
        self._frame_id = 0
        self._emergency_stopped = False
        self._trajectory: list[tuple[float, float]] = []

        self._cmd_pub = self._node.create_publisher(Twist, "/cmd_vel", 10)
        self._node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self._node.create_subscription(RosImage, "/camera/image_raw", self._on_image, 10)

        self._spin_thread = threading.Thread(target=rclpy.spin, args=(self._node,), daemon=True)
        self._spin_thread.start()

    def _on_odom(self, msg: object) -> None:
        pos = msg.pose.pose.position  # type: ignore[attr-defined]
        q = msg.pose.pose.orientation  # type: ignore[attr-defined]
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        with self._lock:
            self._pose = Pose2D(float(pos.x), float(pos.y), yaw)
            self._trajectory.append((self._pose.x, self._pose.y))

    def _on_scan(self, msg: object) -> None:
        ranges = np.asarray(msg.ranges, dtype=np.float32)  # type: ignore[attr-defined]
        with self._lock:
            self._latest_scan = LidarScan(
                ranges=ranges,
                angle_min=float(msg.angle_min),  # type: ignore[attr-defined]
                angle_max=float(msg.angle_max),  # type: ignore[attr-defined]
                angle_increment=float(msg.angle_increment),  # type: ignore[attr-defined]
                range_min=float(msg.range_min),  # type: ignore[attr-defined]
                range_max=float(msg.range_max),  # type: ignore[attr-defined]
                timestamp_s=time.time(),
            )

    def _on_image(self, msg: object) -> None:
        raw = np.frombuffer(msg.data, dtype=np.uint8)  # type: ignore[attr-defined]
        h, w = int(msg.height), int(msg.width)  # type: ignore[attr-defined]
        enc = str(msg.encoding).lower()  # type: ignore[attr-defined]
        if enc in ("rgb8", "bgr8"):
            img = raw.reshape((h, w, 3))
            if enc == "bgr8":
                img = img[:, :, ::-1].copy()
        else:
            img = raw.reshape((h, w))
            img = np.stack([img, img, img], axis=-1)
        with self._lock:
            self._frame_id += 1
            self._latest_frame = CameraFrame(
                rgb=img,
                hfov_deg=self.config.sensors.camera.hfov_deg,
                timestamp_s=time.time(),
                frame_id=self._frame_id,
            )

    def get_state(self) -> RobotState:
        with self._lock:
            return RobotState(
                pose=self._pose,
                velocity=self._vel,
                timestamp_s=time.time(),
                collision_count=0,
                emergency_stopped=self._emergency_stopped,
                trajectory=list(self._trajectory[-500:]),
            )

    def get_lidar_scan(self) -> LidarScan:
        with self._lock:
            if self._latest_scan is None:
                raise RuntimeError("No /scan message received from Gazebo yet.")
            return self._latest_scan

    def get_camera_frame(self) -> CameraFrame:
        with self._lock:
            if self._latest_frame is None:
                raise RuntimeError("No /camera/image_raw message received from Gazebo yet.")
            return self._latest_frame

    def apply_velocity(self, cmd: VelocityCmd, duration_s: float) -> RobotState:
        twist = self._Twist()
        twist.linear.x = float(cmd.linear_mps)
        twist.angular.z = float(cmd.angular_rps)
        with self._lock:
            self._vel = cmd
            self._emergency_stopped = False
        end_time = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < end_time:
            self._cmd_pub.publish(twist)
            time.sleep(self.config.robot.control_dt_s)
        return self.get_state()

    def stop(self) -> RobotState:
        twist = self._Twist()
        self._cmd_pub.publish(twist)
        with self._lock:
            self._vel = VelocityCmd(0.0, 0.0)
            self._emergency_stopped = True
        return self.get_state()

    def reset(self, pose: Pose2D | None = None, world_objects: list | None = None) -> RobotState:
        self.stop()
        return self.get_state()
