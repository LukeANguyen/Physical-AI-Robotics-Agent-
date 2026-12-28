"""Optional YOLOv8n (PyTorch/ultralytics) detector adapter for Jetson / GPU hosts."""

from __future__ import annotations

import math
import time

import numpy as np

from edgeagent.perception.base import Detection, DetectionResult


class YOLOv8nDetector:
    """Runs lightweight YOLOv8n inference on simulated or Gazebo RGB frames."""

    backend_name: str = "yolov8n"

    def __init__(self, model_path: str = "yolov8n.pt", confidence_threshold: float = 0.35) -> None:
        self.confidence_threshold = confidence_threshold
        self.model_path = model_path
        try:
            from ultralytics import YOLO  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "YOLOv8n backend requires optional vision dependencies. "
                "Install with: pip install -e '.[vision-yolo]'"
            ) from exc
        self._model = YOLO(model_path)

    def detect(
        self,
        rgb: np.ndarray,
        hfov_deg: float,
        target_color: str | None = None,
        target_label: str | None = None,
    ) -> DetectionResult:
        h, w = rgb.shape[:2]
        focal = (0.5 * w) / math.tan(0.5 * math.radians(hfov_deg))
        t0 = time.perf_counter()
        results = self._model.predict(rgb, conf=self.confidence_threshold, verbose=False)
        latency_ms = (time.perf_counter() - t0) * 1000.0

        detections: list[Detection] = []
        for res in results:
            names = res.names
            for box in res.boxes:
                conf = float(box.conf[0])
                cls_id = int(box.cls[0])
                label = str(names.get(cls_id, cls_id))
                x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(w - 1, x2), min(h - 1, y2)
                if target_label and target_label.lower() not in label.lower():
                    continue
                area_ratio = ((x2 - x1 + 1) * (y2 - y1 + 1)) / float(w * h)
                bearing = -math.atan((0.5 * (x1 + x2) - (w - 1) * 0.5) / focal)
                detections.append(
                    Detection(
                        label=label,
                        color_name=target_color,
                        confidence=round(conf, 4),
                        bbox_xyxy=(x1, y1, x2, y2),
                        bearing_rad=bearing,
                        area_ratio=round(area_ratio, 5),
                    )
                )
        detections.sort(key=lambda d: d.confidence, reverse=True)
        return DetectionResult(
            backend=self.backend_name,
            detections=detections,
            inference_latency_ms=round(latency_ms, 3),
            frame_width=w,
            frame_height=h,
        )
