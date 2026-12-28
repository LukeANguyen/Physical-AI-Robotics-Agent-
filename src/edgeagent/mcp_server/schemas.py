"""JSON Schemas and Pydantic v2 validators for EdgeAgent-Sim MCP robot tools."""

from __future__ import annotations

import math
from typing import Any

from jsonschema import Draft202012Validator
from pydantic import BaseModel, ConfigDict, Field, field_validator


def _check_finite(v: float | None) -> float | None:
    if v is not None and not math.isfinite(v):
        raise ValueError("Value must be finite (NaN/Inf rejected)")
    return v


class GetCameraFrameArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")
    include_base64: bool = True
    save_path: str | None = None


class GetLidarScanArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")
    sectors: int = Field(default=8, ge=4, le=36)
    include_ranges: bool = False


class NavToPoseArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")
    x: float = Field(ge=-20.0, le=20.0)
    y: float = Field(ge=-20.0, le=20.0)
    yaw: float | None = Field(default=None, ge=-math.pi, le=math.pi)
    linear_speed_mps: float = Field(default=0.18, ge=0.01, le=2.0)
    angular_speed_rps: float = Field(default=1.20, ge=0.05, le=4.0)
    goal_tolerance_m: float = Field(default=0.12, ge=0.03, le=1.0)
    max_steps: int = Field(default=160, ge=1, le=1000)

    @field_validator("x", "y", "yaw", "linear_speed_mps", "angular_speed_rps", "goal_tolerance_m")
    @classmethod
    def _finite(cls, v: float | None) -> float | None:
        return _check_finite(v)


class SetVelocityArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")
    linear_mps: float = Field(ge=-2.0, le=2.0)
    angular_rps: float = Field(ge=-4.0, le=4.0)
    duration_s: float = Field(default=0.25, gt=0.0, le=5.0)

    @field_validator("linear_mps", "angular_rps", "duration_s")
    @classmethod
    def _finite(cls, v: float) -> float:
        res = _check_finite(v)
        assert res is not None
        return res


class EmergencyStopArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")
    reason: str = Field(default="operator_or_agent_requested", max_length=200)


class GetRobotStateArgs(BaseModel):
    model_config = ConfigDict(extra="forbid")


TOOL_MODELS: dict[str, type[BaseModel]] = {
    "get_camera_frame": GetCameraFrameArgs,
    "get_lidar_scan": GetLidarScanArgs,
    "nav_to_pose": NavToPoseArgs,
    "set_velocity": SetVelocityArgs,
    "emergency_stop": EmergencyStopArgs,
    "get_robot_state": GetRobotStateArgs,
}

TOOL_SCHEMAS: list[dict[str, Any]] = [
    {
        "name": "get_camera_frame",
        "description": "Capture the latest RGB camera frame from the robot front camera (PNG base64 + metadata).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "include_base64": {"type": "boolean", "default": True},
                "save_path": {"type": ["string", "null"], "default": None},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "get_lidar_scan",
        "description": "Read the latest 360-degree 2D LiDAR scan as directional/sector minimum ranges (meters).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "sectors": {"type": "integer", "minimum": 4, "maximum": 36, "default": 8},
                "include_ranges": {"type": "boolean", "default": False},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "nav_to_pose",
        "description": (
            "Navigate the robot toward a target 2D pose (x, y, optional yaw) under MCP safety guardrails "
            "(geofence clamp, velocity clamp, and LiDAR proximity slow/stop)."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number", "minimum": -20.0, "maximum": 20.0},
                "y": {"type": "number", "minimum": -20.0, "maximum": 20.0},
                "yaw": {"type": ["number", "null"], "minimum": -math.pi, "maximum": math.pi, "default": None},
                "linear_speed_mps": {"type": "number", "minimum": 0.01, "maximum": 2.0, "default": 0.18},
                "angular_speed_rps": {"type": "number", "minimum": 0.05, "maximum": 4.0, "default": 1.20},
                "goal_tolerance_m": {"type": "number", "minimum": 0.03, "maximum": 1.0, "default": 0.12},
                "max_steps": {"type": "integer", "minimum": 1, "maximum": 1000, "default": 160},
            },
            "required": ["x", "y"],
            "additionalProperties": False,
        },
    },
    {
        "name": "set_velocity",
        "description": (
            "Send a guarded differential-drive velocity command (linear_mps, angular_rps) for duration_s. "
            "Clamped to safety limits and halted automatically on forward proximity obstacles."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "linear_mps": {"type": "number", "minimum": -2.0, "maximum": 2.0},
                "angular_rps": {"type": "number", "minimum": -4.0, "maximum": 4.0},
                "duration_s": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 5.0, "default": 0.25},
            },
            "required": ["linear_mps", "angular_rps"],
            "additionalProperties": False,
        },
    },
    {
        "name": "emergency_stop",
        "description": "Immediately zero robot linear and angular velocity and latch emergency stop.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "reason": {"type": "string", "maxLength": 200, "default": "operator_or_agent_requested"},
            },
            "additionalProperties": False,
        },
    },
    {
        "name": "get_robot_state",
        "description": "Return current robot pose (x, y, yaw), velocity, collision count, e-stop flag, and safety counters.",
        "inputSchema": {
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
    },
]

TOOL_MAP: dict[str, dict[str, Any]] = {spec["name"]: spec for spec in TOOL_SCHEMAS}
_VALIDATORS: dict[str, Draft202012Validator] = {
    spec["name"]: Draft202012Validator(spec["inputSchema"]) for spec in TOOL_SCHEMAS
}


def validate_tool_args(tool_name: str, raw_args: dict[str, Any] | None) -> BaseModel:
    """Validate incoming tool arguments with both JSON Schema Draft 2020-12 and Pydantic."""
    if tool_name not in TOOL_MAP:
        raise KeyError(f"Unknown MCP tool: {tool_name!r}")
    args = raw_args if raw_args is not None else {}
    if not isinstance(args, dict):
        raise ValueError("Tool arguments must be a JSON object")
    _VALIDATORS[tool_name].validate(args)
    return TOOL_MODELS[tool_name].model_validate(args)
