"""Unit tests for configuration validation and environment probe."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from edgeagent.config import load_config  # noqa: E402


class TestConfigAndEnv(unittest.TestCase):
    def test_default_config_loads_and_validates(self) -> None:
        cfg = load_config()
        self.assertEqual(cfg.robot.model, "turtlebot3_burger")
        self.assertLessEqual(cfg.safety.max_linear_clamp_mps, cfg.robot.max_linear_vel_mps)
        self.assertGreater(cfg.safety.obstacle_slow_distance_m, cfg.safety.obstacle_stop_distance_m)
        self.assertEqual(cfg.sensors.lidar.num_beams, 360)

    def test_invalid_safety_thresholds_rejected(self) -> None:
        cfg_data = load_config().model_dump()
        cfg_data["safety"]["obstacle_slow_distance_m"] = 0.2
        cfg_data["safety"]["obstacle_stop_distance_m"] = 0.5
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as tmp:
            yaml.safe_dump(cfg_data, tmp)
            tmp_path = Path(tmp.name)
        try:
            with self.assertRaises(ValueError):
                load_config(tmp_path)
        finally:
            tmp_path.unlink(missing_ok=True)

    def test_env_probe_returns_expected_keys(self) -> None:
        spec = importlib.util.spec_from_file_location("check_env", REPO_ROOT / "scripts" / "check_env.py")
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        report = mod.collect_environment()
        self.assertIn("cli_tools", report)
        self.assertIn("python_packages", report)
        self.assertTrue(report["ready_for_pure_sim"])
        self.assertIsInstance(report["ready_for_rtl_sim"], bool)


if __name__ == "__main__":
    unittest.main()
