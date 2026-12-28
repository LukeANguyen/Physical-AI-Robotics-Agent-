"""Backend interface and telemetry dataclasses shared by sim and ROS 2/Gazebo."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Protocol, runtime_checkable

import numpy as np


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def to_dict(self) -> dict[str, float]:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "yaw": round(self.yaw, 4)}


@dataclass(frozen=True)
class VelocityCmd:
    linear_mps: float
    angular_rps: float


@dataclass
class LidarScan:
    ranges: np.ndarray  # shape (N,), float32, meters
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    timestamp_s: float

    def min_distance_in_arc(self, half_angle_deg: float) -> float:
        """Return minimum valid range within [-half_angle_deg, +half_angle_deg] of forward."""
        half_rad = math.radians(half_angle_deg)
        angles = self.angle_min + np.arange(self.ranges.shape[0], dtype=np.float32) * self.angle_increment
        mask = np.abs(angles) <= half_rad
        if not np.any(mask):
            return float(self.range_max)
        arc = self.ranges[mask]
        valid = arc[np.isfinite(arc) & (arc >= self.range_min)]
        if valid.size == 0:
            return float(self.range_max)
        return float(np.min(valid))

    def to_summary_dict(self, sectors: int = 8) -> dict[str, object]:
        """Compact JSON-friendly sector summary plus full forward/left/right/rear mins."""
        angles = self.angle_min + np.arange(self.ranges.shape[0], dtype=np.float32) * self.angle_increment
        sector_edges = np.linspace(-math.pi, math.pi, sectors + 1)
        sector_mins: dict[str, float] = {}
        for idx in range(sectors):
            lo, hi = sector_edges[idx], sector_edges[idx + 1]
            mask = (angles >= lo) & (angles < hi)
            vals = self.ranges[mask]
            valid = vals[np.isfinite(vals) & (vals >= self.range_min)]
            deg_center = round(math.degrees(0.5 * (lo + hi)), 1)
            sector_mins[f"{deg_center:+.1f}deg"] = round(float(np.min(valid)) if valid.size else self.range_max, 4)

        def _dir_min(center_deg: float, half_deg: float = 30.0) -> float:
            center_rad = math.radians(center_deg)
            diff = np.abs((angles - center_rad + math.pi) % (2.0 * math.pi) - math.pi)
            vals = self.ranges[diff <= math.radians(half_deg)]
            valid = vals[np.isfinite(vals) & (vals >= self.range_min)]
            return round(float(np.min(valid)) if valid.size else self.range_max, 4)

        return {
            "timestamp_s": round(self.timestamp_s, 3),
            "num_beams": int(self.ranges.shape[0]),
            "range_min_m": self.range_min,
            "range_max_m": self.range_max,
            "front_min_m": _dir_min(0.0, 45.0),
            "left_min_m": _dir_min(90.0, 30.0),
            "right_min_m": _dir_min(-90.0, 30.0),
            "rear_min_m": _dir_min(180.0, 30.0),
            "sectors_min_m": sector_mins,
        }


@dataclass
class CameraFrame:
    rgb: np.ndarray  # shape (H, W, 3), uint8
    hfov_deg: float
    timestamp_s: float
    frame_id: int

    @property
    def width(self) -> int:
        return int(self.rgb.shape[1])

    @property
    def height(self) -> int:
        return int(self.rgb.shape[0])


@dataclass
class RobotState:
    pose: Pose2D
    velocity: VelocityCmd
    timestamp_s: float
    collision_count: int = 0
    emergency_stopped: bool = False
    trajectory: list[tuple[float, float]] = field(default_factory=list)


@runtime_checkable
class RobotBackend(Protocol):
    """Uniform robot control & telemetry interface implemented by sim and ROS 2 backends."""

    @property
    def backend_name(self) -> str: ...

    def get_state(self) -> RobotState: ...

    def get_lidar_scan(self) -> LidarScan: ...

    def get_camera_frame(self) -> CameraFrame: ...

    def apply_velocity(self, cmd: VelocityCmd, duration_s: float) -> RobotState: ...

    def stop(self) -> RobotState: ...

    def reset(self, pose: Pose2D | None = None, world_objects: list | None = None) -> RobotState: ...
