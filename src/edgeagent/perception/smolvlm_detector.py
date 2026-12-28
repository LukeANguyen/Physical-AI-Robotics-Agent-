"""Optional SmolVLM open-weight Vision-Language Model grounding adapter."""

from __future__ import annotations

import json
import math
import re
import time

import numpy as np
from PIL import Image

from edgeagent.perception.base import Detection, DetectionResult


class SmolVLMDetector:
    """Queries an open-weight SmolVLM model for natural-language object grounding."""

    backend_name: str = "smolvlm"

    def __init__(
        self,
        model_id: str = "HuggingFaceTB/SmolVLM-256M-Instruct",
        confidence_threshold: float = 0.45,
        device: str = "auto",
    ) -> None:
        self.model_id = model_id
        self.confidence_threshold = confidence_threshold
        try:
            import torch  # type: ignore[import-not-found]
            from transformers import AutoModelForImageTextToText, AutoProcessor  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "SmolVLM backend requires optional VLM dependencies. "
                "Install with: pip install -e '.[vision-vlm]'"
            ) from exc

        self._torch = torch
        self._device = (
            ("cuda" if torch.cuda.is_available() else "cpu") if device == "auto" else device
        )
        self._processor = AutoProcessor.from_pretrained(model_id)
        dtype = torch.bfloat16 if self._device == "cuda" else torch.float32
        self._model = AutoModelForImageTextToText.from_pretrained(model_id, torch_dtype=dtype).to(self._device)

    def detect(
        self,
        rgb: np.ndarray,
        hfov_deg: float,
        target_color: str | None = None,
        target_label: str | None = None,
    ) -> DetectionResult:
        h, w = rgb.shape[:2]
        query = " ".join(part for part in [target_color or "", target_label or "object"] if part).strip()
        prompt = (
            f"Locate the '{query}' in this robot camera image. "
            'Respond ONLY with JSON: {"found": bool, "bbox": [x1, y1, x2, y2], "confidence": float} '
            "using normalized 0-1 coordinates."
        )
        img = Image.fromarray(rgb, mode="RGB")
        messages = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": prompt}]}]
        text = self._processor.apply_chat_template(messages, add_generation_prompt=True)
        inputs = self._processor(text=text, images=[img], return_tensors="pt").to(self._device)

        t0 = time.perf_counter()
        with self._torch.no_grad():
            generated = self._model.generate(**inputs, max_new_tokens=64)
        latency_ms = (time.perf_counter() - t0) * 1000.0

        decoded = self._processor.batch_decode(generated, skip_special_tokens=True)[0]
        detections = self._parse_vlm_json(decoded, w, h, hfov_deg, target_color, query)
        return DetectionResult(
            backend=self.backend_name,
            detections=detections,
            inference_latency_ms=round(latency_ms, 3),
            frame_width=w,
            frame_height=h,
        )

    def _parse_vlm_json(
        self,
        text: str,
        w: int,
        h: int,
        hfov_deg: float,
        color: str | None,
        label: str,
    ) -> list[Detection]:
        match = re.search(r"\{[^{}]*\}", text)
        if not match:
            return []
        try:
            payload = json.loads(match.group(0))
        except json.JSONDecodeError:
            return []
        if not payload.get("found"):
            return []
        bbox = payload.get("bbox")
        conf = float(payload.get("confidence", 0.5))
        if not isinstance(bbox, list) or len(bbox) != 4 or conf < self.confidence_threshold:
            return []
        x1 = max(0, min(w - 1, int(round(float(bbox[0]) * w))))
        y1 = max(0, min(h - 1, int(round(float(bbox[1]) * h))))
        x2 = max(x1, min(w - 1, int(round(float(bbox[2]) * w))))
        y2 = max(y1, min(h - 1, int(round(float(bbox[3]) * h))))
        focal = (0.5 * w) / math.tan(0.5 * math.radians(hfov_deg))
        bearing = -math.atan((0.5 * (x1 + x2) - (w - 1) * 0.5) / focal)
        area_ratio = ((x2 - x1 + 1) * (y2 - y1 + 1)) / float(w * h)
        return [
            Detection(
                label=label,
                color_name=color,
                confidence=round(conf, 4),
                bbox_xyxy=(x1, y1, x2, y2),
                bearing_rad=bearing,
                area_ratio=round(area_ratio, 5),
            )
        ]
