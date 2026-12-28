"""Unit tests for the warehouse world, SDF sync, raycast simulator, and ROS 2 adapter."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from edgeagent.sim import (  # noqa: E402
    Pose2D,
    RaycastSimBackend,
    VelocityCmd,
    default_warehouse_world,
)
from edgeagent.sim.ros2_backend import Ros2GazeboBackend  # noqa: E402


class TestSimBackend(unittest.TestCase):
    def test_sdf_matches_python_world_objects(self) -> None:
        world = default_warehouse_world()
        sdf_path = REPO_ROOT / "ros2_ws" / "src" / "edgeagent_bringup" / "worlds" / "warehouse_room.sdf"
        tree = ET.parse(sdf_path)
        models = {m.attrib["name"]: m for m in tree.findall(".//world/model")}
        for obj in world.objects:
            self.assertIn(obj.name, models, f"Missing {obj.name} in warehouse_room.sdf")
            pose_text = models[obj.name].findtext("pose")
            assert pose_text is not None
            px, py, pz = [float(v) for v in pose_text.split()[:3]]
            self.assertAlmostEqual(px, obj.x, places=3)
            self.assertAlmostEqual(py, obj.y, places=3)
            self.assertAlmostEqual(pz, obj.height * 0.5, places=3)

    def test_lidar_measures_known_wall_distance(self) -> None:
        sim = RaycastSimBackend(initial_pose=Pose2D(0.0, 0.0, 0.0))
        sim.world.objects = []
        scan = sim.get_lidar_scan()
        self.assertEqual(scan.ranges.shape[0], 360)
        # Forward (+x) and rear (-x) walls are 4.0m away
        front = scan.min_distance_in_arc(5.0)
        self.assertAlmostEqual(front, 4.0, delta=0.1)
        summary = scan.to_summary_dict()
        self.assertAlmostEqual(float(summary["left_min_m"]), 4.0, delta=0.1)

    def test_camera_sees_red_box_when_facing_it(self) -> None:
        world = default_warehouse_world()
        red = world.get_object("red_box")
        yaw = math.atan2(red.y - 0.6, red.x - 0.4)
        sim = RaycastSimBackend(world=world, initial_pose=Pose2D(0.4, 0.6, yaw))
        frame = sim.get_camera_frame()
        self.assertEqual(frame.rgb.shape, (120, 160, 3))
        self.assertEqual(frame.rgb.dtype, np.uint8)
        r = frame.rgb[:, :, 0].astype(np.int32)
        g = frame.rgb[:, :, 1].astype(np.int32)
        b = frame.rgb[:, :, 2].astype(np.int32)
        red_pixels = int(np.sum((r > 130) & (r - g > 60) & (r - b > 60)))
        self.assertGreater(red_pixels, 200, "Expected red_box pixels prominently in view")

    def test_diff_drive_and_wall_collision(self) -> None:
        sim = RaycastSimBackend(initial_pose=Pose2D(3.5, 0.0, 0.0))
        sim.world.objects = []
        st = sim.apply_velocity(VelocityCmd(0.20, 0.0), duration_s=4.0)
        self.assertGreater(st.collision_count, 0)
        self.assertLess(st.pose.x, 4.0)
        stopped = sim.stop()
        self.assertTrue(stopped.emergency_stopped)
        self.assertEqual(stopped.velocity.linear_mps, 0.0)

    def test_ros2_backend_fails_gracefully_without_rclpy(self) -> None:
        try:
            import rclpy  # noqa: F401
        except ImportError:
            with self.assertRaises(RuntimeError) as ctx:
                Ros2GazeboBackend()
            self.assertIn("rclpy", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
