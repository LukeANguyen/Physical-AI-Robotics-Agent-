"""Unit and closed-loop tests for perception detectors, task parser, and MCP agent."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from edgeagent.config import load_config  # noqa: E402
from edgeagent.mcp_server import EdgeAgentToolExecutor  # noqa: E402
from edgeagent.perception import (  # noqa: E402
    ColorEdgeDetector,
    EdgeAgentController,
    SmolVLMDetector,
    YOLOv8nDetector,
    parse_task,
    sobel_l1_magnitude,
)
from edgeagent.sim import Pose2D, RaycastSimBackend, default_warehouse_world  # noqa: E402


class TestPerceptionAndAgent(unittest.TestCase):
    def test_task_parser_units_and_validation(self) -> None:
        t1 = parse_task("Find the red box and stop 1m away")
        self.assertEqual((t1.target_color, t1.target_object, t1.stop_distance_m), ("red", "box", 1.0))
        t2 = parse_task("Locate the blue pallet and halt 120 cm from it")
        self.assertEqual((t2.target_color, t2.target_object, t2.stop_distance_m), ("blue", "pallet", 1.2))
        t3 = parse_task("Approach the yellow barrel")
        self.assertEqual((t3.target_color, t3.stop_distance_m), ("yellow", 1.0))
        with self.assertRaises(ValueError):
            parse_task("Drive forward forever")

    def test_sobel_and_color_edge_detector_finds_red_box(self) -> None:
        world = default_warehouse_world()
        red = world.get_object("red_box")
        yaw = math.atan2(red.y - 0.6, red.x - 0.2)
        sim = RaycastSimBackend(world=world, initial_pose=Pose2D(0.2, 0.6, yaw))
        frame = sim.get_camera_frame()
        edges = sobel_l1_magnitude(frame.rgb)
        self.assertEqual(edges.shape, (120, 160))
        self.assertGreater(int(np.max(edges)), 100)

        det = ColorEdgeDetector().detect(frame.rgb, hfov_deg=frame.hfov_deg, target_color="red", target_label="box")
        self.assertGreaterEqual(len(det.detections), 1)
        top = det.detections[0]
        self.assertEqual(top.color_name, "red")
        self.assertLess(abs(math.degrees(top.bearing_rad)), 10.0)
        self.assertGreater(top.edge_density, 0.0)

    def test_optional_ml_backends_fail_gracefully(self) -> None:
        try:
            import ultralytics  # noqa: F401
        except ImportError:
            with self.assertRaises(RuntimeError):
                YOLOv8nDetector()
        try:
            import transformers  # noqa: F401
        except ImportError:
            with self.assertRaises(RuntimeError):
                SmolVLMDetector()

    def test_agent_finds_red_box_and_stops_1m_away(self) -> None:
        cfg = load_config()
        world = default_warehouse_world()
        # Clear line of sight to red_box (2.2, 0.6)
        sim = RaycastSimBackend(config=cfg, world=world, initial_pose=Pose2D(-0.4, 0.9, 0.35))
        exec_ = EdgeAgentToolExecutor(sim, cfg)
        agent = EdgeAgentController(exec_, config=cfg)

        res = agent.run_task("Find the red box and stop 1m away")
        self.assertTrue(res.success, f"Expected success, got {res.status}: {res.failure_reason}")
        self.assertIsNotNone(res.final_distance_m)
        assert res.distance_error_m is not None
        self.assertLessEqual(res.distance_error_m, 0.16)
        self.assertEqual(res.collisions, 0)
        self.assertGreater(res.tool_calls, 0)

    def test_agent_reports_missing_target_cleanly(self) -> None:
        cfg = load_config()
        sim = RaycastSimBackend(config=cfg, initial_pose=Pose2D(-2.0, 0.0, 0.0))
        exec_ = EdgeAgentToolExecutor(sim, cfg)
        agent = EdgeAgentController(exec_, config=cfg)

        res = agent.run_task("Find the purple sphere and stop 1m away", max_steps=60)
        self.assertFalse(res.success)
        self.assertEqual(res.status, "target_not_found")


if __name__ == "__main__":
    unittest.main()
