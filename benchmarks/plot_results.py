"""Pure-Python SVG chart generator for EdgeAgent-Sim benchmark results."""

from __future__ import annotations

import html
from pathlib import Path
from typing import Any

from edgeagent.sim.world import BoxObject, default_warehouse_world


def _esc(text: str) -> str:
    return html.escape(text, quote=True)


def generate_dashboard_svg(summary: dict[str, Any], rows: list[dict[str, Any]], out_path: Path) -> Path:
    """Create a 3-panel SVG dashboard (latency per trial, stop error, safety overrides)."""
    width, height = 980, 560
    bg = "#0f172a"
    card = "#1e293b"
    fg = "#e2e8f0"
    muted = "#94a3b8"
    green = "#22c55e"
    amber = "#f59e0b"
    red = "#ef4444"
    blue = "#38bdf8"
    violet = "#a78bfa"

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" font-family="Segoe UI, Arial, sans-serif">',
        f'<rect width="{width}" height="{height}" fill="{bg}" rx="12"/>',
        f'<text x="30" y="38" fill="{fg}" font-size="20" font-weight="700">EdgeAgent-Sim — 20-Trial Benchmark Summary ({_esc(summary["sim_backend"])} / {_esc(summary["detector_backend"])})</text>',
        f'<text x="30" y="59" fill="{muted}" font-size="12">Positive Task Success: {summary["positive_success_count"]}/{summary["positive_trial_count"]} ({summary["positive_success_rate_pct"]:.1f}%)   |   Negative Control Reject: {summary["negative_control_pass_count"]}/{summary["negative_control_count"]}   |   Mean Latency: {summary["mean_inference_latency_ms"]:.2f} ms (p95 {summary["p95_inference_latency_ms"]:.2f} ms)   |   Safety Overrides: {summary["total_safety_overrides"]}   |   Collisions: {summary["total_collisions"]}</text>',
    ]

    # Panel 1: Mean Inference Latency per Trial (top-left)
    p1x, p1y, p1w, p1h = 30, 82, 580, 215
    parts.append(f'<rect x="{p1x}" y="{p1y}" width="{p1w}" height="{p1h}" fill="{card}" rx="8"/>')
    parts.append(f'<text x="{p1x+16}" y="{p1y+24}" fill="{fg}" font-size="13" font-weight="600">Mean Per-Frame Perception Latency by Trial (ms)</text>')
    max_lat = max([float(r["mean_latency_ms"]) for r in rows] + [1.0]) * 1.18
    bx0, by0, bw, bh = p1x + 44, p1y + 42, p1w - 64, p1h - 74
    parts.append(f'<line x1="{bx0}" y1="{by0+bh}" x2="{bx0+bw}" y2="{by0+bh}" stroke="#475569" stroke-width="1"/>')
    for tick in range(4):
        frac = tick / 3.0
        yy = by0 + bh - frac * bh
        val = frac * max_lat
        parts.append(f'<line x1="{bx0}" y1="{yy:.1f}" x2="{bx0+bw}" y2="{yy:.1f}" stroke="#334155" stroke-dasharray="3,3" stroke-width="1"/>')
        parts.append(f'<text x="{bx0-6}" y="{yy+4:.1f}" fill="{muted}" font-size="10" text-anchor="end">{val:.1f}</text>')
    slot = bw / max(1, len(rows))
    for i, r in enumerate(rows):
        lat = float(r["mean_latency_ms"])
        bar_h = (lat / max_lat) * bh
        xx = bx0 + i * slot + slot * 0.16
        ww = max(6.0, slot * 0.68)
        yy = by0 + bh - bar_h
        col = green if r["trial_passed"] else red
        parts.append(f'<rect x="{xx:.1f}" y="{yy:.1f}" width="{ww:.1f}" height="{bar_h:.1f}" fill="{col}" rx="2"/>')
        parts.append(f'<text x="{xx+ww*0.5:.1f}" y="{by0+bh+14}" fill="{muted}" font-size="9" text-anchor="middle">{r["trial_id"]}</text>')

    # Panel 2: Safety Overrides by Kind (top-right)
    p2x, p2y, p2w, p2h = 630, 82, 320, 215
    parts.append(f'<rect x="{p2x}" y="{p2y}" width="{p2w}" height="{p2h}" fill="{card}" rx="8"/>')
    parts.append(f'<text x="{p2x+16}" y="{p2y+24}" fill="{fg}" font-size="13" font-weight="600">MCP Safety Overrides by Type</text>')
    by_kind: dict[str, int] = summary["safety_overrides_by_kind"]
    kind_colors = {
        "proximity_slow": amber,
        "proximity_stop": red,
        "velocity_clamp": blue,
        "geofence_clamp": violet,
        "emergency_stop": green,
    }
    ordered_kinds = list(by_kind.items()) or [("none", 0)]
    max_ov = max([v for _, v in ordered_kinds] + [1])
    for idx, (kind, count) in enumerate(ordered_kinds[:6]):
        row_y = p2y + 52 + idx * 26
        bar_max = p2w - 175
        w_px = (count / max_ov) * bar_max
        col = kind_colors.get(kind, blue)
        parts.append(f'<text x="{p2x+16}" y="{row_y+12}" fill="{fg}" font-size="11">{_esc(kind)}</text>')
        parts.append(f'<rect x="{p2x+124}" y="{row_y}" width="{max(2.0, w_px):.1f}" height="15" fill="{col}" rx="3"/>')
        parts.append(f'<text x="{p2x+130+max(2.0, w_px):.1f}" y="{row_y+12}" fill="{muted}" font-size="11">{count}</text>')

    # Panel 3: Stopping Distance Error per Positive Trial (bottom full-width)
    p3x, p3y, p3w, p3h = 30, 315, 920, 218
    parts.append(f'<rect x="{p3x}" y="{p3y}" width="{p3w}" height="{p3h}" fill="{card}" rx="8"/>')
    parts.append(f'<text x="{p3x+16}" y="{p3y+24}" fill="{fg}" font-size="13" font-weight="600">Final Stopping Distance Error (m) — Dashed Line = 0.15m Tolerance</text>')
    pos_rows = [r for r in rows if r["expect_found"] and r["distance_error_m"] is not None]
    max_err = max([float(r["distance_error_m"]) for r in pos_rows] + [0.20]) * 1.15
    ex0, ey0, ew, eh = p3x + 44, p3y + 42, p3w - 64, p3h - 76
    parts.append(f'<line x1="{ex0}" y1="{ey0+eh}" x2="{ex0+ew}" y2="{ey0+eh}" stroke="#475569" stroke-width="1"/>')
    tol_y = ey0 + eh - (0.15 / max_err) * eh
    parts.append(f'<line x1="{ex0}" y1="{tol_y:.1f}" x2="{ex0+ew}" y2="{tol_y:.1f}" stroke="{amber}" stroke-dasharray="6,4" stroke-width="1.5"/>')
    parts.append(f'<text x="{ex0+ew-4}" y="{tol_y-4:.1f}" fill="{amber}" font-size="10" text-anchor="end">tol = 0.15m</text>')
    eslot = ew / max(1, len(pos_rows))
    for i, r in enumerate(pos_rows):
        err = float(r["distance_error_m"])
        bar_h = (err / max_err) * eh
        xx = ex0 + i * eslot + eslot * 0.20
        ww = max(8.0, eslot * 0.60)
        yy = ey0 + eh - bar_h
        col = blue if r["trial_passed"] else red
        parts.append(f'<rect x="{xx:.1f}" y="{yy:.1f}" width="{ww:.1f}" height="{bar_h:.1f}" fill="{col}" rx="2"/>')
        parts.append(f'<text x="{xx+ww*0.5:.1f}" y="{ey0+eh+14}" fill="{muted}" font-size="9" text-anchor="middle">T{r["trial_id"]}</text>')
        parts.append(f'<text x="{xx+ww*0.5:.1f}" y="{yy-4:.1f}" fill="{fg}" font-size="8.5" text-anchor="middle">{err:.2f}</text>')

    parts.append("</svg>")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(parts) + "\n", encoding="utf-8")
    return out_path


def generate_trajectories_svg(trajectories: list[dict[str, Any]], out_path: Path) -> Path:
    """Render top-down warehouse map with canonical objects and all trial trajectories."""
    size = 640
    pad = 58
    plot = size - 2 * pad
    world = default_warehouse_world()
    scale = plot / world.width_m

    def wx(x: float) -> float:
        return pad + (x + world.half_w) * scale

    def wy(y: float) -> float:
        return pad + (world.half_h - y) * scale

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size+36}" viewBox="0 0 {size} {size+36}" font-family="Segoe UI, Arial, sans-serif">',
        f'<rect width="{size}" height="{size+36}" fill="#0f172a" rx="12"/>',
        f'<text x="{size/2:.0f}" y="30" fill="#e2e8f0" font-size="16" font-weight="700" text-anchor="middle">Warehouse Top-Down Robot Trajectories (8m x 8m)</text>',
        f'<rect x="{pad}" y="{pad}" width="{plot}" height="{plot}" fill="#1e293b" stroke="#64748b" stroke-width="2.5"/>',
    ]

    # Grid lines every 1m
    for m in range(-3, 4):
        gx, gy = wx(float(m)), wy(float(m))
        parts.append(f'<line x1="{gx:.1f}" y1="{pad}" x2="{gx:.1f}" y2="{pad+plot}" stroke="#334155" stroke-width="0.8"/>')
        parts.append(f'<line x1="{pad}" y1="{gy:.1f}" x2="{pad+plot}" y2="{gy:.1f}" stroke="#334155" stroke-width="0.8"/>')
        parts.append(f'<text x="{gx:.1f}" y="{pad+plot+16}" fill="#94a3b8" font-size="10" text-anchor="middle">{m}m</text>')
        parts.append(f'<text x="{pad-10}" y="{gy+4:.1f}" fill="#94a3b8" font-size="10" text-anchor="end">{m}m</text>')

    # Trajectories
    for item in trajectories:
        pts = item["trajectory"]
        if len(pts) < 2:
            continue
        passed = bool(item["trial_passed"])
        col = "#38bdf8" if passed else "#ef4444"
        if item["category"] == "negative_control":
            col = "#a78bfa"
        poly = " ".join(f"{wx(x):.1f},{wy(y):.1f}" for x, y in pts)
        parts.append(f'<polyline points="{poly}" fill="none" stroke="{col}" stroke-opacity="0.62" stroke-width="2"/>')
        sx, sy = pts[0]
        ex, ey = pts[-1]
        parts.append(f'<circle cx="{wx(sx):.1f}" cy="{wy(sy):.1f}" r="3.2" fill="#f8fafc"/>')
        parts.append(f'<circle cx="{wx(ex):.1f}" cy="{wy(ey):.1f}" r="4.0" fill="{col}" stroke="#0f172a" stroke-width="1"/>')

    # Canonical objects
    for obj in world.objects:
        r, g, b = obj.rgb
        fill = f"rgb({r},{g},{b})"
        if isinstance(obj, BoxObject):
            x0 = wx(obj.min_x)
            y0 = wy(obj.max_y)
            pw = obj.size_x * scale
            ph = obj.size_y * scale
            parts.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{pw:.1f}" height="{ph:.1f}" fill="{fill}" stroke="#f8fafc" stroke-width="1.2" rx="3"/>')
        else:
            parts.append(f'<circle cx="{wx(obj.x):.1f}" cy="{wy(obj.y):.1f}" r="{obj.radius*scale:.1f}" fill="{fill}" stroke="#f8fafc" stroke-width="1.2"/>')
        parts.append(f'<text x="{wx(obj.x):.1f}" y="{wy(obj.y)+4:.1f}" fill="#f8fafc" font-size="9.5" font-weight="600" text-anchor="middle">{_esc(obj.name)}</text>')

    # Legend
    ly = size + 16
    parts.append(f'<circle cx="145" cy="{ly}" r="4" fill="#f8fafc"/><text x="155" y="{ly+4}" fill="#cbd5e1" font-size="11">Start</text>')
    parts.append(f'<line x1="210" y1="{ly}" x2="232" y2="{ly}" stroke="#38bdf8" stroke-width="2.5"/><text x="238" y="{ly+4}" fill="#cbd5e1" font-size="11">Passed trial</text>')
    parts.append(f'<line x1="330" y1="{ly}" x2="352" y2="{ly}" stroke="#ef4444" stroke-width="2.5"/><text x="358" y="{ly+4}" fill="#cbd5e1" font-size="11">Failed trial</text>')
    parts.append(f'<line x1="448" y1="{ly}" x2="470" y2="{ly}" stroke="#a78bfa" stroke-width="2.5"/><text x="476" y="{ly+4}" fill="#cbd5e1" font-size="11">Negative control</text>')
    parts.append("</svg>")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(parts) + "\n", encoding="utf-8")
    return out_path
