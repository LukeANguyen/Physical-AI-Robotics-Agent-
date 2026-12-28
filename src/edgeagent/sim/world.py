"""Shared warehouse arena definition used by both raycast sim and Gazebo SDF."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Literal, Union

RGB = tuple[int, int, int]


@dataclass(frozen=True)
class BoxObject:
    """Axis-aligned box obstacle/target in the warehouse floor frame (meters)."""

    name: str
    color_name: str
    x: float
    y: float
    size_x: float
    size_y: float
    height: float
    rgb: RGB
    semantic_class: str = "box"

    @property
    def shape(self) -> Literal["box"]:
        return "box"

    @property
    def min_x(self) -> float:
        return self.x - self.size_x * 0.5

    @property
    def max_x(self) -> float:
        return self.x + self.size_x * 0.5

    @property
    def min_y(self) -> float:
        return self.y - self.size_y * 0.5

    @property
    def max_y(self) -> float:
        return self.y + self.size_y * 0.5

    @property
    def approx_radius(self) -> float:
        return 0.5 * math.hypot(self.size_x, self.size_y)


@dataclass(frozen=True)
class CylinderObject:
    """Vertical cylindrical obstacle/target in the warehouse floor frame (meters)."""

    name: str
    color_name: str
    x: float
    y: float
    radius: float
    height: float
    rgb: RGB
    semantic_class: str = "cylinder"

    @property
    def shape(self) -> Literal["cylinder"]:
        return "cylinder"

    @property
    def approx_radius(self) -> float:
        return self.radius


WorldObject = Union[BoxObject, CylinderObject]


@dataclass
class WarehouseWorld:
    """Enclosed rectangular warehouse/room containing labeled objects."""

    name: str = "edgeagent_warehouse"
    width_m: float = 8.0
    height_m: float = 8.0
    wall_height_m: float = 1.8
    objects: list[WorldObject] = field(default_factory=list)

    @property
    def half_w(self) -> float:
        return self.width_m * 0.5

    @property
    def half_h(self) -> float:
        return self.height_m * 0.5

    def get_object(self, name: str) -> WorldObject:
        for obj in self.objects:
            if obj.name == name:
                return obj
        raise KeyError(f"Unknown world object: {name!r}")

    def collides_with_circle(self, x: float, y: float, radius: float) -> bool:
        """Return True if a circular footprint intersects any wall or object."""
        if abs(x) + radius >= self.half_w or abs(y) + radius >= self.half_h:
            return True
        for obj in self.objects:
            if isinstance(obj, BoxObject):
                cx = max(obj.min_x, min(x, obj.max_x))
                cy = max(obj.min_y, min(y, obj.max_y))
                if math.hypot(x - cx, y - cy) < radius:
                    return True
            else:
                if math.hypot(x - obj.x, y - obj.y) < (obj.radius + radius):
                    return True
        return False


def default_warehouse_world() -> WarehouseWorld:
    """Return the canonical warehouse world matching ros2_ws/.../warehouse_room.sdf."""
    return WarehouseWorld(
        name="edgeagent_warehouse",
        width_m=8.0,
        height_m=8.0,
        wall_height_m=1.8,
        objects=[
            BoxObject(
                name="red_box",
                color_name="red",
                x=2.2,
                y=0.6,
                size_x=0.55,
                size_y=0.55,
                height=0.55,
                rgb=(220, 42, 42),
                semantic_class="box",
            ),
            BoxObject(
                name="blue_pallet",
                color_name="blue",
                x=1.4,
                y=-1.8,
                size_x=0.90,
                size_y=0.65,
                height=0.35,
                rgb=(38, 102, 214),
                semantic_class="pallet",
            ),
            BoxObject(
                name="green_crate",
                color_name="green",
                x=-1.6,
                y=1.9,
                size_x=0.60,
                size_y=0.60,
                height=0.60,
                rgb=(42, 170, 76),
                semantic_class="crate",
            ),
            CylinderObject(
                name="yellow_barrel",
                color_name="yellow",
                x=0.3,
                y=1.6,
                radius=0.26,
                height=0.85,
                rgb=(230, 190, 34),
                semantic_class="barrel",
            ),
            CylinderObject(
                name="gray_pillar",
                color_name="gray",
                x=0.9,
                y=0.1,
                radius=0.22,
                height=1.60,
                rgb=(130, 134, 140),
                semantic_class="pillar",
            ),
            CylinderObject(
                name="orange_cone",
                color_name="orange",
                x=-1.2,
                y=-1.1,
                radius=0.18,
                height=0.55,
                rgb=(235, 118, 30),
                semantic_class="cone",
            ),
        ],
    )
