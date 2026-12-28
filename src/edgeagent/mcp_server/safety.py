"""Safety guardrails enforced at the MCP boundary before any robot actuation."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

from edgeagent.config import SafetyConfig
from edgeagent.sim.backend import LidarScan, VelocityCmd


@dataclass(frozen=True)
class SafetyOverrideEvent:
    timestamp_s: float
    kind: str  # velocity_clamp | proximity_slow | proximity_stop | geofence_clamp | emergency_stop
    reason: str
    requested: dict[str, float]
    applied: dict[str, float]
    front_min_m: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class SafetyGuard:
    """Applies hard velocity clamps, LiDAR proximity slow/stop, and arena geofencing."""

    def __init__(self, config: SafetyConfig) -> None:
        self.cfg = config
        self._events: list[SafetyOverrideEvent] = []

    @property
    def events(self) -> list[SafetyOverrideEvent]:
        return list(self._events)

    @property
    def override_count(self) -> int:
        return len(self._events)

    def count_by_kind(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for ev in self._events:
            counts[ev.kind] = counts.get(ev.kind, 0) + 1
        return counts

    def reset(self) -> None:
        self._events.clear()

    def record_emergency_stop(self, timestamp_s: float, reason: str) -> SafetyOverrideEvent:
        ev = SafetyOverrideEvent(
            timestamp_s=round(timestamp_s, 3),
            kind="emergency_stop",
            reason=reason,
            requested={},
            applied={"linear_mps": 0.0, "angular_rps": 0.0},
        )
        self._events.append(ev)
        return ev

    def clamp_goal_pose(self, x: float, y: float, timestamp_s: float) -> tuple[float, float, list[SafetyOverrideEvent]]:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Target pose coordinates must be finite")
        lim = self.cfg.arena_half_extent_m
        cx = max(-lim, min(lim, x))
        cy = max(-lim, min(lim, y))
        new_events: list[SafetyOverrideEvent] = []
        if cx != x or cy != y:
            ev = SafetyOverrideEvent(
                timestamp_s=round(timestamp_s, 3),
                kind="geofence_clamp",
                reason=f"Target ({x:.2f}, {y:.2f}) exceeded arena geofence +/-{lim:.2f}m",
                requested={"x": round(x, 4), "y": round(y, 4)},
                applied={"x": round(cx, 4), "y": round(cy, 4)},
            )
            self._events.append(ev)
            new_events.append(ev)
        return cx, cy, new_events

    def filter_velocity(
        self,
        cmd: VelocityCmd,
        scan: LidarScan,
        timestamp_s: float,
    ) -> tuple[VelocityCmd, list[SafetyOverrideEvent]]:
        """Clamp velocity and block/scale forward motion based on front-arc LiDAR range."""
        if not (math.isfinite(cmd.linear_mps) and math.isfinite(cmd.angular_rps)):
            raise ValueError("Velocity commands must be finite")

        emitted: list[SafetyOverrideEvent] = []
        lin = max(-self.cfg.max_linear_clamp_mps, min(self.cfg.max_linear_clamp_mps, cmd.linear_mps))
        ang = max(-self.cfg.max_angular_clamp_rps, min(self.cfg.max_angular_clamp_rps, cmd.angular_rps))

        if lin != cmd.linear_mps or ang != cmd.angular_rps:
            ev = SafetyOverrideEvent(
                timestamp_s=round(timestamp_s, 3),
                kind="velocity_clamp",
                reason=(
                    f"Command clamped to +/-{self.cfg.max_linear_clamp_mps:.2f} m/s, "
                    f"+/-{self.cfg.max_angular_clamp_rps:.2f} rad/s"
                ),
                requested={"linear_mps": round(cmd.linear_mps, 4), "angular_rps": round(cmd.angular_rps, 4)},
                applied={"linear_mps": round(lin, 4), "angular_rps": round(ang, 4)},
            )
            self._events.append(ev)
            emitted.append(ev)

        front_min = scan.min_distance_in_arc(self.cfg.front_arc_half_angle_deg)
        if lin > 0.0:
            if front_min < self.cfg.obstacle_stop_distance_m:
                ev = SafetyOverrideEvent(
                    timestamp_s=round(timestamp_s, 3),
                    kind="proximity_stop",
                    reason=(
                        f"Forward obstacle at {front_min:.3f}m < stop threshold "
                        f"{self.cfg.obstacle_stop_distance_m:.2f}m"
                    ),
                    requested={"linear_mps": round(lin, 4), "angular_rps": round(ang, 4)},
                    applied={"linear_mps": 0.0, "angular_rps": round(ang, 4)},
                    front_min_m=round(front_min, 4),
                )
                self._events.append(ev)
                emitted.append(ev)
                lin = 0.0
            elif front_min < self.cfg.obstacle_slow_distance_m:
                span = self.cfg.obstacle_slow_distance_m - self.cfg.obstacle_stop_distance_m
                ratio = max(0.0, min(1.0, (front_min - self.cfg.obstacle_stop_distance_m) / span))
                capped = max(0.04, self.cfg.max_linear_clamp_mps * ratio)
                if lin > capped:
                    ev = SafetyOverrideEvent(
                        timestamp_s=round(timestamp_s, 3),
                        kind="proximity_slow",
                        reason=(
                            f"Forward obstacle at {front_min:.3f}m within slow zone "
                            f"{self.cfg.obstacle_slow_distance_m:.2f}m"
                        ),
                        requested={"linear_mps": round(lin, 4), "angular_rps": round(ang, 4)},
                        applied={"linear_mps": round(capped, 4), "angular_rps": round(ang, 4)},
                        front_min_m=round(front_min, 4),
                    )
                    self._events.append(ev)
                    emitted.append(ev)
                    lin = capped

        return VelocityCmd(linear_mps=lin, angular_rps=ang), emitted

    def summary_dict(self) -> dict[str, Any]:
        return {
            "total_overrides": self.override_count,
            "by_kind": self.count_by_kind(),
            "max_linear_clamp_mps": self.cfg.max_linear_clamp_mps,
            "max_angular_clamp_rps": self.cfg.max_angular_clamp_rps,
            "obstacle_stop_distance_m": self.cfg.obstacle_stop_distance_m,
            "obstacle_slow_distance_m": self.cfg.obstacle_slow_distance_m,
        }
