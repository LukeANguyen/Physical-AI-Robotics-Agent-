"""Natural-language task parser turning prompts into structured navigation goals."""

from __future__ import annotations

from dataclasses import dataclass
import re

KNOWN_COLORS = ("red", "blue", "green", "yellow", "orange", "purple")
KNOWN_OBJECTS = ("box", "pallet", "crate", "barrel", "cone", "pillar", "object", "sphere", "cube")

_DIST_RE = re.compile(r"(\d+(?:\.\d+)?)\s*(cm|centimeters?|m|meters?)\b", re.IGNORECASE)


@dataclass(frozen=True)
class ParsedTask:
    raw_prompt: str
    target_color: str
    target_object: str
    stop_distance_m: float
    tolerance_m: float = 0.15
    max_steps: int = 160


def parse_task(
    prompt: str,
    default_stop_distance_m: float = 1.0,
    tolerance_m: float = 0.15,
    max_steps: int = 160,
) -> ParsedTask:
    """Parse prompts like 'Find the red box and stop 1m away' into a ParsedTask."""
    low = prompt.strip().lower()
    if not low:
        raise ValueError("Task prompt cannot be empty")

    color = next((c for c in KNOWN_COLORS if re.search(rf"\b{c}\b", low)), None)
    if color is None:
        raise ValueError(
            f"Could not identify target color in {prompt!r}. Supported: {', '.join(KNOWN_COLORS)}"
        )

    obj = next((o for o in KNOWN_OBJECTS if re.search(rf"\b{o}\b", low)), "object")

    stop_dist = default_stop_distance_m
    match = _DIST_RE.search(low)
    if match:
        val = float(match.group(1))
        unit = match.group(2).lower()
        stop_dist = val / 100.0 if unit.startswith("c") else val
    stop_dist = max(0.35, min(3.5, stop_dist))

    return ParsedTask(
        raw_prompt=prompt,
        target_color=color,
        target_object=obj,
        stop_distance_m=round(stop_dist, 3),
        tolerance_m=tolerance_m,
        max_steps=max_steps,
    )
