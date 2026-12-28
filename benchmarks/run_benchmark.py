"""Execute the 20 scripted EdgeAgent-Sim benchmark trials and save CSV/JSON/SVG artifacts."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from benchmarks.plot_results import generate_dashboard_svg, generate_trajectories_svg  # noqa: E402
from benchmarks.trials import BenchmarkTrial, build_20_trials  # noqa: E402
from edgeagent.config import load_config  # noqa: E402
from edgeagent.mcp_server import EdgeAgentToolExecutor  # noqa: E402
from edgeagent.perception import EdgeAgentController, create_detector  # noqa: E402
from edgeagent.sim import RaycastSimBackend  # noqa: E402

DEFAULT_OUT_DIR = REPO_ROOT / "benchmarks" / "results"


def run_trials(
    trials: list[BenchmarkTrial],
    detector_backend: str = "color_edge",
    output_dir: Path = DEFAULT_OUT_DIR,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    cfg = load_config()
    detector = create_detector(detector_backend, confidence_threshold=cfg.perception.confidence_threshold)

    rows: list[dict[str, Any]] = []
    trajectories: list[dict[str, Any]] = []
    all_overrides_by_kind: dict[str, int] = {}
    all_mean_lat: list[float] = []
    all_p95_lat: list[float] = []
    pos_errors: list[float] = []

    for trial in trials:
        world = trial.build_world()
        sim = RaycastSimBackend(config=cfg, world=world, initial_pose=trial.initial_pose, seed=trial.seed)
        executor = EdgeAgentToolExecutor(sim, cfg)
        agent = EdgeAgentController(executor, detector=detector, config=cfg)
        res = agent.run_task(trial.prompt, max_steps=trial.max_steps)

        trial_passed = res.success if trial.expect_found else (not res.success and res.status == "target_not_found")
        for kind, cnt in res.safety_by_kind.items():
            all_overrides_by_kind[kind] = all_overrides_by_kind.get(kind, 0) + cnt
        all_mean_lat.append(res.mean_latency_ms)
        all_p95_lat.append(res.p95_latency_ms)
        if trial.expect_found and res.distance_error_m is not None:
            pos_errors.append(res.distance_error_m)

        row = {
            "trial_id": trial.trial_id,
            "category": trial.category,
            "prompt": trial.prompt,
            "expect_found": trial.expect_found,
            "trial_passed": trial_passed,
            "status": res.status,
            "target_stop_distance_m": res.target_stop_distance_m,
            "final_distance_m": res.final_distance_m,
            "distance_error_m": res.distance_error_m,
            "steps": res.steps,
            "tool_calls": res.tool_calls,
            "safety_override_count": res.safety_override_count,
            "collisions": res.collisions,
            "mean_latency_ms": res.mean_latency_ms,
            "p95_latency_ms": res.p95_latency_ms,
            "total_sim_time_s": res.total_sim_time_s,
            "final_x": res.final_pose["x"],
            "final_y": res.final_pose["y"],
            "final_yaw": res.final_pose["yaw"],
            "failure_reason": res.failure_reason or "",
        }
        rows.append(row)
        trajectories.append(
            {
                "trial_id": trial.trial_id,
                "category": trial.category,
                "trial_passed": trial_passed,
                "trajectory": res.trajectory,
            }
        )

    pos_rows = [r for r in rows if r["expect_found"]]
    neg_rows = [r for r in rows if not r["expect_found"]]
    pos_passed = sum(1 for r in pos_rows if r["trial_passed"])
    neg_passed = sum(1 for r in neg_rows if r["trial_passed"])
    total_passed = sum(1 for r in rows if r["trial_passed"])

    summary: dict[str, Any] = {
        "sim_backend": "raycast_sim",
        "detector_backend": detector.backend_name,
        "total_trials": len(rows),
        "total_passed": total_passed,
        "overall_pass_rate_pct": round(100.0 * total_passed / max(1, len(rows)), 2),
        "positive_trial_count": len(pos_rows),
        "positive_success_count": pos_passed,
        "positive_success_rate_pct": round(100.0 * pos_passed / max(1, len(pos_rows)), 2),
        "negative_control_count": len(neg_rows),
        "negative_control_pass_count": neg_passed,
        "mean_inference_latency_ms": round(float(np.mean(all_mean_lat)), 3),
        "p95_inference_latency_ms": round(float(np.percentile(all_p95_lat, 95)), 3),
        "mean_stop_distance_error_m": round(float(np.mean(pos_errors)), 4) if pos_errors else None,
        "max_stop_distance_error_m": round(float(np.max(pos_errors)), 4) if pos_errors else None,
        "total_safety_overrides": sum(all_overrides_by_kind.values()),
        "safety_overrides_by_kind": all_overrides_by_kind,
        "total_collisions": sum(int(r["collisions"]) for r in rows),
        "total_mcp_tool_calls": sum(int(r["tool_calls"]) for r in rows),
        "note": (
            "Executed end-to-end on Windows CPU using RaycastSimBackend + EdgeAgentToolExecutor + "
            f"{detector.backend_name}. Swap --detector yolov8n/smolvlm and --backend ros2 inside WSL2/Jetson "
            "for GPU VLM and live Gazebo physics metrics."
        ),
    }

    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / "trials_20.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    json_path = output_dir / "summary.json"
    json_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    generate_dashboard_svg(summary, rows, output_dir / "benchmark_dashboard.svg")
    generate_trajectories_svg(trajectories, output_dir / "warehouse_trajectories.svg")
    _write_markdown_report(summary, rows, output_dir / "report.md")
    return summary, rows


def _write_markdown_report(summary: dict[str, Any], rows: list[dict[str, Any]], out_path: Path) -> None:
    lines = [
        "# EdgeAgent-Sim — 20-Trial Benchmark Report",
        "",
        f"- **Simulator backend:** `{summary['sim_backend']}` (deterministic pure-Python raycast RGB + 360° LiDAR)",
        f"- **Perception backend:** `{summary['detector_backend']}`",
        f"- **Positive trials passed:** `{summary['positive_success_count']}/{summary['positive_trial_count']}` (`{summary['positive_success_rate_pct']:.1f}%`)",
        f"- **Negative control rejected:** `{summary['negative_control_pass_count']}/{summary['negative_control_count']}`",
        f"- **Overall pass rate:** `{summary['total_passed']}/{summary['total_trials']}` (`{summary['overall_pass_rate_pct']:.1f}%`)",
        f"- **Mean / p95 inference latency:** `{summary['mean_inference_latency_ms']:.3f} ms` / `{summary['p95_inference_latency_ms']:.3f} ms`",
        f"- **Mean / max stop distance error:** `{summary['mean_stop_distance_error_m']}` m / `{summary['max_stop_distance_error_m']}` m",
        f"- **Total MCP safety overrides:** `{summary['total_safety_overrides']}` (`{summary['safety_overrides_by_kind']}`)",
        f"- **Total collisions:** `{summary['total_collisions']}`",
        f"- **Total MCP tool calls:** `{summary['total_mcp_tool_calls']}`",
        "",
        "![Benchmark Dashboard](benchmark_dashboard.svg)",
        "",
        "![Warehouse Trajectories](warehouse_trajectories.svg)",
        "",
        "## Per-Trial Results",
        "",
        "| ID | Category | Prompt | Pass | Status | Dist (m) | Err (m) | Latency (ms) | Overrides | Collisions |",
        "|---:|---|---|---:|---|---:|---:|---:|---:|---:|",
    ]
    for r in rows:
        d = f"{r['final_distance_m']:.3f}" if r["final_distance_m"] is not None else "—"
        e = f"{r['distance_error_m']:.3f}" if r["distance_error_m"] is not None else "—"
        lines.append(
            f"| {r['trial_id']} | `{r['category']}` | {r['prompt']} | "
            f"{'YES' if r['trial_passed'] else 'NO'} | `{r['status']}` | {d} | {e} | "
            f"{r['mean_latency_ms']:.2f} | {r['safety_override_count']} | {r['collisions']} |"
        )
    lines.extend(["", f"> {summary['note']}", ""])
    out_path.write_text("\n".join(lines), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Run 20 scripted EdgeAgent-Sim benchmark trials")
    parser.add_argument("--detector", choices=["color_edge", "yolov8n", "smolvlm"], default="color_edge")
    parser.add_argument("--output-dir", default=str(DEFAULT_OUT_DIR))
    args = parser.parse_args()

    summary, _ = run_trials(build_20_trials(), detector_backend=args.detector, output_dir=Path(args.output_dir))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
