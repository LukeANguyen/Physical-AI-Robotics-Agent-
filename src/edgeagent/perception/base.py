"""Common detector protocol, dataclasses, and backend factory."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class Detection:
    label: str
    color_name: str | None
    confidence: float
    bbox_xyxy: tuple[int, int, int, int]  # (x1, y1, x2, y2) pixels
    bearing_rad: float  # positive = left (ROS right-handed yaw frame)
    area_ratio: float
    edge_density: float = 0.0

    @property
    def center_x(self) -> float:
        return 0.5 * (self.bbox_xyxy[0] + self.bbox_xyxy[2])

    @property
    def height_px(self) -> int:
        return max(0, self.bbox_xyxy[3] - self.bbox_xyxy[1])


@dataclass
class DetectionResult:
    backend: str
    detections: list[Detection] = field(default_factory=list)
    inference_latency_ms: float = 0.0
    frame_width: int = 0
    frame_height: int = 0


@runtime_checkable
class BaseDetector(Protocol):
    @property
    def backend_name(self) -> str: ...

    def detect(
        self,
        rgb: np.ndarray,
        hfov_deg: float,
        target_color: str | None = None,
        target_label: str | None = None,
    ) -> DetectionResult: ...


def create_detector(backend: str, confidence_threshold: float = 0.45) -> BaseDetector:
    """Instantiate a perception backend by name."""
    name = backend.strip().lower()
    if name == "color_edge":
        from edgeagent.perception.color_edge_detector import ColorEdgeDetector

        return ColorEdgeDetector(confidence_threshold=confidence_threshold)
    if name == "yolov8n":
        from edgeagent.perception.yolo_detector import YOLOv8nDetector

        return YOLOv8nDetector(confidence_threshold=confidence_threshold)
    if name == "smolvlm":
        from edgeagent.perception.smolvlm_detector import SmolVLMDetector

        return SmolVLMDetector(confidence_threshold=confidence_threshold)
    raise ValueError(f"Unsupported perception backend: {backend!r}. Expected color_edge, yolov8n, or smolvlm.")
