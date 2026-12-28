"""Unit and stdio integration tests for the EdgeAgent-Sim MCP server and safety guardrails."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

from jsonschema import Draft202012Validator

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from edgeagent.config import load_config  # noqa: E402
from edgeagent.mcp_server import (  # noqa: E402
    EdgeAgentToolExecutor,
    StdioMCPClient,
    TOOL_SCHEMAS,
    validate_tool_args,
)
from edgeagent.sim import Pose2D, RaycastSimBackend, default_warehouse_world  # noqa: E402


class TestMCPServer(unittest.TestCase):
    def test_all_tool_schemas_are_valid_draft_2020_12(self) -> None:
        self.assertGreaterEqual(len(TOOL_SCHEMAS), 5)
        for spec in TOOL_SCHEMAS:
            Draft202012Validator.check_schema(spec["inputSchema"])

    def test_validation_rejects_nan_and_extra_fields(self) -> None:
        with self.assertRaises(Exception):
            validate_tool_args("set_velocity", {"linear_mps": float("nan"), "angular_rps": 0.0})
        with self.assertRaises(Exception):
            validate_tool_args("nav_to_pose", {"x": 1.0, "y": 1.0, "unexpected": 123})
        with self.assertRaises(KeyError):
            validate_tool_args("nonexistent_tool", {})

    def test_velocity_clamp_and_proximity_stop(self) -> None:
        cfg = load_config()
        world = default_warehouse_world()
        # Place robot right in front of gray_pillar (x=0.9, y=0.1, r=0.22) facing +x
        sim = RaycastSimBackend(config=cfg, world=world, initial_pose=Pose2D(0.42, 0.1, 0.0))
        exec_ = EdgeAgentToolExecutor(sim, cfg)

        # Excessive velocity must be clamped AND forward motion halted by proximity stop
        res = exec_.call_tool("set_velocity", {"linear_mps": 1.5, "angular_rps": 3.0, "duration_s": 0.2})
        self.assertFalse(res["isError"])
        data = res["structuredContent"]
        self.assertEqual(data["applied_velocity"]["linear_mps"], 0.0)
        self.assertAlmostEqual(data["applied_velocity"]["angular_rps"], cfg.safety.max_angular_clamp_rps, places=3)
        kinds = {ev["kind"] for ev in data["safety_overrides"]}
        self.assertIn("velocity_clamp", kinds)
        self.assertIn("proximity_stop", kinds)

        # Backing up must remain allowed even when obstacle is directly ahead
        back = exec_.call_tool("set_velocity", {"linear_mps": -0.15, "angular_rps": 0.0, "duration_s": 0.2})
        self.assertLess(back["structuredContent"]["applied_velocity"]["linear_mps"], 0.0)

    def test_geofence_clamp_and_emergency_stop(self) -> None:
        cfg = load_config()
        sim = RaycastSimBackend(config=cfg, initial_pose=Pose2D(-2.0, 0.0, 0.0))
        sim.world.objects = []
        exec_ = EdgeAgentToolExecutor(sim, cfg)

        res = exec_.call_tool("nav_to_pose", {"x": 12.0, "y": -9.0, "max_steps": 5})
        self.assertFalse(res["isError"])
        target = res["structuredContent"]["target_pose"]
        self.assertEqual(target["x"], cfg.safety.arena_half_extent_m)
        self.assertEqual(target["y"], -cfg.safety.arena_half_extent_m)
        self.assertGreaterEqual(exec_.safety.count_by_kind().get("geofence_clamp", 0), 1)

        estop = exec_.call_tool("emergency_stop", {"reason": "unit_test"})
        self.assertTrue(estop["structuredContent"]["stopped"])
        state = exec_.call_tool("get_robot_state", {})["structuredContent"]
        self.assertTrue(state["emergency_stopped"])

    def test_stdio_jsonrpc_end_to_end_roundtrip(self) -> None:
        with StdioMCPClient(backend="sim", seed=7) as client:
            self.assertEqual(client.server_info["name"], "edgeagent-sim")
            self.assertEqual(client.ping(), {})
            tools = client.list_tools()
            names = {t["name"] for t in tools}
            self.assertTrue({"get_camera_frame", "get_lidar_scan", "nav_to_pose", "emergency_stop"}.issubset(names))

            cam = client.call_tool("get_camera_frame", {"include_base64": True})
            self.assertFalse(cam["isError"])
            self.assertEqual(cam["structuredContent"]["width"], 160)
            self.assertTrue(any(c.get("type") == "image" for c in cam["content"]))

            scan = client.call_tool("get_lidar_scan", {"sectors": 8})
            self.assertFalse(scan["isError"])
            self.assertEqual(scan["structuredContent"]["num_beams"], 360)

            nav = client.call_tool("nav_to_pose", {"x": -1.5, "y": 0.0, "yaw": 0.0})
            self.assertFalse(nav["isError"])
            self.assertTrue(nav["structuredContent"]["reached"])
            self.assertLess(nav["structuredContent"]["distance_error_m"], 0.15)

            bad = client.send_raw("{not valid json")
            self.assertEqual(bad["error"]["code"], -32700)

            unknown = client.send_raw('{"jsonrpc":"2.0","id":999,"method":"foo/bar"}')
            self.assertEqual(unknown["error"]["code"], -32601)

            stop = client.call_tool("emergency_stop", {"reason": "end_of_test"})
            self.assertTrue(stop["structuredContent"]["stopped"])
            self.assertTrue(math.isfinite(stop["structuredContent"]["pose"]["x"]))


if __name__ == "__main__":
    unittest.main()
