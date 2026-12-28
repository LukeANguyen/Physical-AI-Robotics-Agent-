"""Lightweight CPU color-segmentation + 3x3 Sobel edge-confidence detector.

Uses the exact same integer 3x3 Sobel L1 gradient definition implemented in the
SystemVerilog streaming accelerator (`rtl/src/sobel_filter_3x3.sv`).
"""

from __future__ import annotations

from collections import deque
import math
import time

import numpy as np

from edgeagent.perception.base import Detection, DetectionResult


def sobel_l1_magnitude(rgb: np.ndarray) -> np.ndarray:
    """Compute uint8 3x3 Sobel L1 gradient magnitude |Gx|+|Gy| on RGB luminance."""
    r = rgb[:, :, 0].astype(np.int32)
    g = rgb[:, :, 1].astype(np.int32)
    b = rgb[:, :, 2].astype(np.int32)
    # Integer-friendly luminance matching RTL preprocessing: (R + 2*G + B) >> 2
    gray = (r + (g << 1) + b) >> 2

    h, w = gray.shape
    out = np.zeros((h, w), dtype=np.uint8)
    if h < 3 or w < 3:
        return out

    p00, p01, p02 = gray[:-2, :-2], gray[:-2, 1:-1], gray[:-2, 2:]
    p10, p12 = gray[1:-1, :-2], gray[1:-1, 2:]
    p20, p21, p22 = gray[2:, :-2], gray[2:, 1:-1], gray[2:, 2:]

    gx = -p00 + p02 - 2 * p10 + 2 * p12 - p20 + p22
    gy = -p00 - 2 * p01 - p02 + p20 + 2 * p21 + p22
    mag = np.clip(np.abs(gx) + np.abs(gy), 0, 255).astype(np.uint8)
    out[1:-1, 1:-1] = mag
    return out


def _rgb_to_hsv_simple(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized RGB [0..255] -> (hue_deg [0..360), sat [0..1], val [0..1])."""
    arr = rgb.astype(np.float32) / 255.0
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    sat = np.where(cmax > 1e-6, delta / np.maximum(cmax, 1e-6), 0.0)
    hue = np.zeros_like(cmax)
    nonzero = delta > 1e-6

    r_mask = nonzero & (cmax == r)
    g_mask = nonzero & (cmax == g) & ~r_mask
    b_mask = nonzero & ~r_mask & ~g_mask

    hue[r_mask] = (60.0 * ((g[r_mask] - b[r_mask]) / delta[r_mask])) % 360.0
    hue[g_mask] = 60.0 * ((b[g_mask] - r[g_mask]) / delta[g_mask] + 2.0)
    hue[b_mask] = 60.0 * ((r[b_mask] - g[b_mask]) / delta[b_mask] + 4.0)
    return hue, sat, cmax


def _color_mask(hue: np.ndarray, sat: np.ndarray, val: np.ndarray, color: str) -> np.ndarray:
    c = color.lower()
    if c == "red":
        return ((hue <= 16.0) | (hue >= 344.0)) & (sat >= 0.45) & (val >= 0.22)
    if c == "orange":
        return (hue > 16.0) & (hue <= 42.0) & (sat >= 0.45) & (val >= 0.25)
    if c == "yellow":
        return (hue > 42.0) & (hue <= 72.0) & (sat >= 0.40) & (val >= 0.25)
    if c == "green":
        return (hue > 75.0) & (hue <= 165.0) & (sat >= 0.35) & (val >= 0.20)
    if c == "blue":
        return (hue >= 195.0) & (hue <= 255.0) & (sat >= 0.38) & (val >= 0.20)
    if c == "purple":
        return (hue > 255.0) & (hue <= 315.0) & (sat >= 0.38) & (val >= 0.20)
    return np.zeros(hue.shape, dtype=bool)


def _largest_component_bbox(mask: np.ndarray, min_pixels: int = 12) -> tuple[int, int, int, int, int] | None:
    """Find the largest 4-connected blob on a 2x-strided binary mask for speed."""
    sub = mask[::2, ::2]
    sh, sw = sub.shape
    visited = np.zeros((sh, sw), dtype=bool)
    best: tuple[int, int, int, int, int] | None = None
    best_count = 0

    ys, xs = np.nonzero(sub)
    for start_y, start_x in zip(ys.tolist(), xs.tolist()):
        if visited[start_y, start_x]:
            continue
        q = deque([(start_y, start_x)])
        visited[start_y, start_x] = True
        min_x = max_x = start_x
        min_y = max_y = start_y
        count = 0
        while q:
            cy, cx = q.popleft()
            count += 1
            if cx < min_x:
                min_x = cx
            if cx > max_x:
                max_x = cx
            if cy < min_y:
                min_y = cy
            if cy > max_y:
                max_y = cy
            if cy > 0 and sub[cy - 1, cx] and not visited[cy - 1, cx]:
                visited[cy - 1, cx] = True
                q.append((cy - 1, cx))
            if cy + 1 < sh and sub[cy + 1, cx] and not visited[cy + 1, cx]:
                visited[cy + 1, cx] = True
                q.append((cy + 1, cx))
            if cx > 0 and sub[cy, cx - 1] and not visited[cy, cx - 1]:
                visited[cy, cx - 1] = True
                q.append((cy, cx - 1))
            if cx + 1 < sw and sub[cy, cx + 1] and not visited[cy, cx + 1]:
                visited[cy, cx + 1] = True
                q.append((cy, cx + 1))
        if count > best_count:
            best_count = count
            best = (min_x * 2, min_y * 2, min(mask.shape[1] - 1, max_x * 2 + 1), min(mask.shape[0] - 1, max_y * 2 + 1), count * 4)

    if best is None or best[4] < min_pixels:
        return None
    return best


class ColorEdgeDetector:
    """Zero-ML-dependency detector combining HSV color blobs with Sobel edge confidence."""

    backend_name: str = "color_edge"
    SUPPORTED_COLORS = ("red", "orange", "yellow", "green", "blue", "purple")

    def __init__(self, confidence_threshold: float = 0.45, min_blob_pixels: int = 24) -> None:
        self.confidence_threshold = confidence_threshold
        self.min_blob_pixels = min_blob_pixels

    def detect(
        self,
        rgb: np.ndarray,
        hfov_deg: float,
        target_color: str | None = None,
        target_label: str | None = None,
    ) -> DetectionResult:
        t0 = time.perf_counter()
        h, w = rgb.shape[:2]
        hue, sat, val = _rgb_to_hsv_simple(rgb)
        sobel = sobel_l1_magnitude(rgb)
        edge_bin = sobel >= 60

        colors = [target_color.lower()] if target_color else list(self.SUPPORTED_COLORS)
        focal = (0.5 * w) / math.tan(0.5 * math.radians(hfov_deg))
        detections: list[Detection] = []

        for color in colors:
            mask = _color_mask(hue, sat, val, color)
            if int(np.count_nonzero(mask)) < self.min_blob_pixels:
                continue
            blob = _largest_component_bbox(mask, min_pixels=self.min_blob_pixels)
            if blob is None:
                continue
            x1, y1, x2, y2, px_count = blob
            bw = max(1, x2 - x1 + 1)
            bh = max(1, y2 - y1 + 1)
            box_area = bw * bh
            fill_ratio = min(1.0, px_count / max(1, box_area))
            area_ratio = px_count / float(w * h)

            # Inspect Sobel edge ring around the bounding box perimeter (+1 px padded)
            ex1, ey1 = max(0, x1 - 1), max(0, y1 - 1)
            ex2, ey2 = min(w, x2 + 2), min(h, y2 + 2)
            roi_edge = edge_bin[ey1:ey2, ex1:ex2]
            edge_density = float(np.mean(roi_edge)) if roi_edge.size else 0.0

            size_score = min(1.0, px_count / 320.0)
            edge_score = min(1.0, edge_density / 0.08) if edge_density > 0.0 else 0.1
            conf = float(min(0.99, 0.45 * fill_ratio + 0.35 * size_score + 0.20 * edge_score))
            if conf < self.confidence_threshold:
                continue

            cx = 0.5 * (x1 + x2)
            bearing = -math.atan((cx - (w - 1) * 0.5) / focal)
            label = target_label if target_label else f"{color}_object"
            detections.append(
                Detection(
                    label=label,
                    color_name=color,
                    confidence=round(conf, 4),
                    bbox_xyxy=(x1, y1, x2, y2),
                    bearing_rad=bearing,
                    area_ratio=round(area_ratio, 5),
                    edge_density=round(edge_density, 4),
                )
            )

        detections.sort(key=lambda d: d.confidence * d.area_ratio, reverse=True)
        latency_ms = (time.perf_counter() - t0) * 1000.0
        return DetectionResult(
            backend=self.backend_name,
            detections=detections,
            inference_latency_ms=round(latency_ms, 3),
            frame_width=w,
            frame_height=h,
        )
