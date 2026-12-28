"""Smoke test confirming the benchmark harness outputs CSV, JSON, Markdown, and SVGs."""

from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT))

from benchmarks.run_benchmark import run_trials  # noqa: E402
from benchmarks.trials import build_20_trials  # noqa: E402


class TestBenchmarkSmoke(unittest.TestCase):
    def test_twenty_trials_defined_and_smoke_artifacts_generated(self) -> None:
        trials = build_20_trials()
        self.assertEqual(len(trials), 20)
        subset = [trials[0], trials[6], trials[19]]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            summary, rows = run_trials(subset, detector_backend="color_edge", output_dir=out)
            self.assertEqual(len(rows), 3)
            self.assertEqual(summary["total_trials"], 3)
            for name in ("trials_20.csv", "summary.json", "report.md", "benchmark_dashboard.svg", "warehouse_trajectories.svg"):
                self.assertTrue((out / name).exists(), f"Missing generated artifact: {name}")
                self.assertGreater((out / name).stat().st_size, 100)


if __name__ == "__main__":
    unittest.main()
