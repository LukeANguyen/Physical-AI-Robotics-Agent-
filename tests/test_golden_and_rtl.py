"""Unit tests for the Python golden convolution model and live Icarus Verilog RTL sim."""

from __future__ import annotations

from pathlib import Path
import shutil
import sys
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "rtl" / "scripts"))

from golden_sobel import MODE_GAUSSIAN, MODE_SHARPEN, MODE_SOBEL, golden_convolve_3x3  # noqa: E402
from run_verification import run_all  # noqa: E402


class TestGoldenAndRTL(unittest.TestCase):
    def test_golden_flat_and_step_edge(self) -> None:
        flat = np.full((8, 8), 100, dtype=np.uint8)
        self.assertEqual(int(np.max(golden_convolve_3x3(flat, mode=MODE_SOBEL))), 0)
        self.assertEqual(int(np.min(golden_convolve_3x3(flat, mode=MODE_GAUSSIAN))), 100)
        self.assertEqual(int(np.min(golden_convolve_3x3(flat, mode=MODE_SHARPEN))), 100)

        step = np.zeros((8, 8), dtype=np.uint8)
        step[:, 4:] = 100
        sob = golden_convolve_3x3(step, mode=MODE_SOBEL)
        # Edge saturated at 255 since |Gx| = 4 * 100 = 400 -> clamped 255
        self.assertEqual(int(sob[2, 2]), 255)
        self.assertEqual(int(sob[2, 0]), 0)

    @unittest.skipUnless(shutil.which("iverilog") and shutil.which("vvp"), "iverilog/vvp not installed")
    def test_full_rtl_verification_zero_mismatches(self) -> None:
        report = run_all()
        self.assertEqual(report["fifo_testbench"]["status"], "PASS")
        self.assertEqual(report["fifo_testbench"]["mismatches"], 0)
        self.assertEqual(report["overall"]["STATUS"], "PASS")
        self.assertEqual(report["overall"]["total_mismatches"], 0)
        self.assertEqual(report["python_hex_crosscheck"]["sobel_mismatches"], 0)
        self.assertEqual(report["python_hex_crosscheck"]["threshold_mismatches"], 0)


if __name__ == "__main__":
    unittest.main()
