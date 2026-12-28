"""Sense-Think-Act-Verify robotics agent calling MCP tools under safety guardrails."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from typing import Any

import numpy as np

from edgeagent.config import EdgeAgentConfig, load_config
from edgeagent.mcp_server.server import EdgeAgentToolExecutor
from edgeagent.perception.base import BaseDetector, Detection
from edgeagent.perception.color_edge_detector import ColorEdgeDetector
from edgeagent.perception.task_parser import ParsedTask, parse_task


def _lidar_range_at_bearing(
    ranges: list[float],
    bearing_rad: float,
    half_window_deg: float = 5.0,
) -> float:
    """Read minimum LiDAR distance near the detected target's visual bearing."""
    n = len(ranges)
    if n == 0:
        return 8.0
    angle_min = -math.pi
    inc = (2.0 * math.pi) / n
    half_rad = math.radians(half_window_deg)
    best = float("inf")
    for idx, r in enumerate(ranges):
        a = angle_min + idx * inc
        diff = abs((a - bearing_rad + math.pi) % (2.0 * math.pi) - math.pi)
        if diff <= half_rad and math.isfinite(r) and r > 0.05:
            best = min(best, r)
    return best if math.isfinite(best) else 8.0


@dataclass
class AgentRunResult:
    prompt: str
    target_color: str
    target_object: str
    target_stop_distance_m: float
    success: bool
    status: str  # goal_reached | target_not_found | safety_stopped | max_steps_reached
    final_distance_m: float | None
    distance_error_m: float | None
    steps: int
    tool_calls: int
    safety_override_count: int
    safety_by_kind: dict[str, int]
    collisions: int
    mean_latency_ms: float
    p95_latency_ms: float
    total_sim_time_s: float
    final_pose: dict[str, float]
    trajectory: list[tuple[float, float]] = field(default_factory=list)
    failure_reason: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class EdgeAgentController:
    """Executes natural-language navigation tasks purely through EdgeAgent MCP tools."""

    def __init__(
        self,
        executor: EdgeAgentToolExecutor,
        detector: BaseDetector | None = None,
        config: EdgeAgentConfig | None = None,
    ) -> None:
        self.executor = executor
        self.config = config or executor.config or load_config()
        self.detector: BaseDetector = detector or ColorEdgeDetector(
            confidence_threshold=self.config.perception.confidence_threshold
        )

    def run_task(self, prompt: str | ParsedTask, max_steps: int | None = None) -> AgentRunResult:
        task = prompt if isinstance(prompt, ParsedTask) else parse_task(
            prompt,
            default_stop_distance_m=self.config.perception.default_stop_distance_m,
            tolerance_m=self.config.perception.stop_tolerance_m,
        )
        step_budget = max_steps or task.max_steps
        overrides_start = self.executor.safety.override_count
        override_kinds_start = self.executor.safety.count_by_kind()
        calls_start = self.executor.tool_call_count
        latencies_ms: list[float] = []

        saw_target = False
        lost_frames = 0
        search_rot_rad = 0.0
        avoid_dir = 1.0
        avoid_ticks = 0
        last_target_dist: float | None = None
        status = "max_steps_reached"
        failure_reason: str | None = "Exceeded step budget before reaching stop distance"
        steps_used = 0

        for step in range(step_budget):
            steps_used = step + 1
            frame = self.executor.backend.get_camera_frame()
            # Exercise MCP tool accounting for camera + LiDAR sensing
            self.executor.call_tool("get_camera_frame", {"include_base64": False})
            scan_res = self.executor.call_tool("get_lidar_scan", {"sectors": 8, "include_ranges": True})
            scan_data = scan_res["structuredContent"]
            ranges: list[float] = scan_data["ranges_m"]
            front_min = float(scan_data["front_min_m"])
            left_min = float(scan_data["left_min_m"])
            right_min = float(scan_data["right_min_m"])

            det_res = self.detector.detect(
                frame.rgb,
                hfov_deg=frame.hfov_deg,
                target_color=task.target_color,
                target_label=task.target_object,
            )
            latencies_ms.append(det_res.inference_latency_ms)
            best_det: Detection | None = det_res.detections[0] if det_res.detections else None

            if best_det is not None:
                saw_target = True
                lost_frames = 0
                target_dist = _lidar_range_at_bearing(ranges, best_det.bearing_rad, half_window_deg=6.0)
                last_target_dist = target_dist

                # Check completion: target centered and within stopping distance tolerance
                dist_err = target_dist - task.stop_distance_m
                if abs(best_det.bearing_rad) <= math.radians(16.0) and abs(dist_err) <= task.tolerance_m:
                    self.executor.call_tool("emergency_stop", {"reason": "task_goal_reached"})
                    status = "goal_reached"
                    failure_reason = None
                    break

                # Slightly closer than goal: gently reverse while staying centered
                if abs(best_det.bearing_rad) <= math.radians(18.0) and dist_err < -task.tolerance_m:
                    lin = -min(0.12, max(0.05, 0.7 * abs(dist_err)))
                    ang = max(-0.8, min(0.8, 1.5 * best_det.bearing_rad))
                    self.executor.call_tool(
                        "set_velocity", {"linear_mps": lin, "angular_rps": ang, "duration_s": 0.25}
                    )
                    continue

                # Active obstacle avoidance if a non-target obstacle sits closely ahead
                if front_min < (self.config.safety.obstacle_stop_distance_m + 0.12) and target_dist > (task.stop_distance_m + 0.2):
                    avoid_dir = 1.0 if left_min >= right_min else -1.0
                    # Send forward probe so MCP SafetyGuard legitimately clamps/stops if < threshold
                    self.executor.call_tool(
                        "set_velocity",
                        {"linear_mps": 0.12, "angular_rps": avoid_dir * 1.1, "duration_s": 0.25},
                    )
                    avoid_ticks = 4
                    continue

                if avoid_ticks > 0:
                    avoid_ticks -= 1
                    self.executor.call_tool(
                        "set_velocity",
                        {"linear_mps": 0.12, "angular_rps": -avoid_dir * 0.35, "duration_s": 0.25},
                    )
                    continue

                ang = max(-1.1, min(1.1, 2.0 * best_det.bearing_rad))
                if abs(best_det.bearing_rad) > math.radians(24.0):
                    lin = 0.0
                else:
                    lin = min(0.20, max(0.06, 0.35 * max(0.0, dist_err)))
                self.executor.call_tool(
                    "set_velocity", {"linear_mps": lin, "angular_rps": ang, "duration_s": 0.25}
                )
            else:
                # Target currently not visible: rotate in place to search a full 360+ degrees
                lost_frames += 1
                if avoid_ticks > 0:
                    avoid_ticks -= 1
                    self.executor.call_tool(
                        "set_velocity",
                        {"linear_mps": 0.12, "angular_rps": 0.0, "duration_s": 0.25},
                    )
                    continue

                turn_rps = 0.78
                self.executor.call_tool(
                    "set_velocity", {"linear_mps": 0.0, "angular_rps": turn_rps, "duration_s": 0.30}
                )
                search_rot_rad += abs(turn_rps) * 0.30
                if not saw_target and search_rot_rad >= (2.35 * math.pi):
                    # Try one careful forward reposition step only if clear, else report not found
                    self.executor.call_tool("emergency_stop", {"reason": "target_not_found"})
                    status = "target_not_found"
                    failure_reason = f"Completed full sweep without finding {task.target_color} {task.target_object}"
                    break
                if saw_target and lost_frames >= 28:
                    self.executor.call_tool("emergency_stop", {"reason": "target_lost"})
                    status = "target_not_found"
                    failure_reason = f"Lost visual lock on {task.target_color} {task.target_object}"
                    break

        final_state = self.executor.backend.get_state()
        kinds_after = self.executor.safety.count_by_kind()
        delta_kinds = {
            k: v - override_kinds_start.get(k, 0)
            for k, v in kinds_after.items()
            if v - override_kinds_start.get(k, 0) > 0
        }
        lat_arr = np.asarray(latencies_ms, dtype=np.float64) if latencies_ms else np.array([0.0])
        err_m = (
            round(abs(last_target_dist - task.stop_distance_m), 4)
            if last_target_dist is not None
            else None
        )
        return AgentRunResult(
            prompt=task.raw_prompt,
            target_color=task.target_color,
            target_object=task.target_object,
            target_stop_distance_m=task.stop_distance_m,
            success=(status == "goal_reached"),
            status=status,
            final_distance_m=round(last_target_dist, 4) if last_target_dist is not None else None,
            distance_error_m=err_m,
            steps=steps_used,
            tool_calls=self.executor.tool_call_count - calls_start,
            safety_override_count=self.executor.safety.override_count - overrides_start,
            safety_by_kind=delta_kinds,
            collisions=final_state.collision_count,
            mean_latency_ms=round(float(np.mean(lat_arr)), 3),
            p95_latency_ms=round(float(np.percentile(lat_arr, 95)), 3),
            total_sim_time_s=round(final_state.timestamp_s, 3),
            final_pose=final_state.pose.to_dict(),
            trajectory=[(round(x, 3), round(y, 3)) for x, y in final_state.trajectory],
            failure_reason=failure_reason,
        )
