"""Integration test streaming a live simulated camera frame through edge_accel_top.sv."""

from __future__ import annotations

from pathlib import Path
import shutil
import sys
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from edgeagent.hil import RTLSobelBridge  # noqa: E402
from edgeagent.sim import Pose2D, RaycastSimBackend  # noqa: E402


class TestHILBridge(unittest.TestCase):
    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_camera_frame_streams_through_rtl_with_zero_diff(self) -> None:
        sim = RaycastSimBackend(initial_pose=Pose2D(-1.2, 0.2, 0.12))
        frame = sim.get_camera_frame()
        res = RTLSobelBridge(img_size=32).process_rgb(frame.rgb, mode=0, thresh_en=False)
        self.assertEqual(res.rtl_output.shape, (30, 30))
        self.assertEqual(res.golden_diff_count, 0)
        self.assertGreater(res.throughput_px_per_cycle, 0.8)


if __name__ == "__main__":
    unittest.main()
