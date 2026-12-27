"""Typed configuration loader for EdgeAgent-Sim."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, Field

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "configs" / "robot_safety.yaml"


class RobotConfig(BaseModel):
    model: str = "turtlebot3_burger"
    radius_m: float = Field(gt=0.0, le=1.0)
    max_linear_vel_mps: float = Field(gt=0.0, le=2.0)
    max_angular_vel_rps: float = Field(gt=0.0, le=6.0)
    command_timeout_s: float = Field(gt=0.0, le=10.0)
    control_dt_s: float = Field(gt=0.01, le=1.0)


class SafetyConfig(BaseModel):
    max_linear_clamp_mps: float = Field(gt=0.0, le=2.0)
    max_angular_clamp_rps: float = Field(gt=0.0, le=6.0)
    obstacle_stop_distance_m: float = Field(gt=0.1, le=3.0)
    obstacle_slow_distance_m: float = Field(gt=0.15, le=5.0)
    front_arc_half_angle_deg: float = Field(gt=5.0, le=180.0)
    arena_half_extent_m: float = Field(gt=0.5, le=50.0)


class CameraConfig(BaseModel):
    width: int = Field(ge=32, le=1920)
    height: int = Field(ge=24, le=1080)
    hfov_deg: float = Field(gt=10.0, lt=170.0)
    near_clip_m: float = Field(gt=0.01)
    far_clip_m: float = Field(gt=0.5)


class LidarConfig(BaseModel):
    num_beams: int = Field(ge=36, le=1440)
    range_min_m: float = Field(gt=0.01)
    range_max_m: float = Field(gt=0.5)
    noise_std_m: float = Field(ge=0.0, le=0.5)


class SensorsConfig(BaseModel):
    camera: CameraConfig
    lidar: LidarConfig


class PerceptionConfig(BaseModel):
    default_backend: Literal["color_edge", "yolov8n", "smolvlm"] = "color_edge"
    default_stop_distance_m: float = Field(gt=0.2, le=5.0)
    stop_tolerance_m: float = Field(gt=0.02, le=1.0)
    confidence_threshold: float = Field(ge=0.0, le=1.0)


class ArenaConfig(BaseModel):
    width_m: float = Field(gt=2.0)
    height_m: float = Field(gt=2.0)
    wall_height_m: float = Field(gt=0.3)


class EdgeAgentConfig(BaseModel):
    robot: RobotConfig
    safety: SafetyConfig
    sensors: SensorsConfig
    perception: PerceptionConfig
    arena: ArenaConfig


def load_config(path: str | Path | None = None) -> EdgeAgentConfig:
    """Load and validate robot, safety, sensor, and arena configuration."""
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    with cfg_path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    cfg = EdgeAgentConfig.model_validate(raw)
    if cfg.safety.obstacle_slow_distance_m <= cfg.safety.obstacle_stop_distance_m:
        raise ValueError("obstacle_slow_distance_m must exceed obstacle_stop_distance_m")
    if cfg.safety.max_linear_clamp_mps > cfg.robot.max_linear_vel_mps:
        raise ValueError("max_linear_clamp_mps cannot exceed robot.max_linear_vel_mps")
    return cfg


def cli_print_config() -> None:
    """Print validated active configuration as JSON."""
    print(json.dumps(load_config().model_dump(), indent=2))


if __name__ == "__main__":
    cli_print_config()
