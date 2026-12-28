"""Twenty scripted navigation, perception, safety, and negative-control trials."""

from __future__ import annotations

from dataclasses import dataclass
import math

from edgeagent.sim import BoxObject, CylinderObject, Pose2D, WarehouseWorld, default_warehouse_world


@dataclass(frozen=True)
class BenchmarkTrial:
    trial_id: int
    category: str  # clear_approach | search_turn | safety_hazard | clutter | edge_close | negative_control
    prompt: str
    initial_pose: Pose2D
    expect_found: bool = True
    seed: int = 42
    max_steps: int = 180
    extra_objects: tuple = ()
    remove_objects: tuple[str, ...] = ()

    def build_world(self) -> WarehouseWorld:
        world = default_warehouse_world()
        if self.remove_objects:
            world.objects = [obj for obj in world.objects if obj.name not in self.remove_objects]
        if self.extra_objects:
            world.objects.extend(self.extra_objects)
        return world


def build_20_trials() -> list[BenchmarkTrial]:
    """Return 20 deterministic, varied EdgeAgent-Sim benchmark trials."""
    return [
        # --- Clear approach (6 trials) ---
        BenchmarkTrial(1, "clear_approach", "Find the red box and stop 1m away", Pose2D(-0.4, 0.9, 0.10), seed=101),
        BenchmarkTrial(2, "clear_approach", "Find the blue pallet and stop 1.2m away", Pose2D(-0.2, -1.6, -0.05), seed=102),
        BenchmarkTrial(3, "clear_approach", "Find the green crate and stop 0.9m away", Pose2D(-0.2, 1.8, math.pi), seed=103),
        BenchmarkTrial(4, "clear_approach", "Find the yellow barrel and stop 1m away", Pose2D(-1.3, 1.4, 0.15), seed=104),
        BenchmarkTrial(5, "clear_approach", "Find the orange cone and stop 0.8m away", Pose2D(-2.6, -1.1, 0.0), seed=105),
        BenchmarkTrial(6, "clear_approach", "Find the red box and stop 0.8m away", Pose2D(1.8, -0.9, 1.35), seed=106),
        # --- Search & turn from non-aligned initial headings (5 trials) ---
        BenchmarkTrial(7, "search_turn", "Find the red box and stop 1m away", Pose2D(0.4, 1.2, -2.5), seed=107, max_steps=200),
        BenchmarkTrial(8, "search_turn", "Find the blue pallet and stop 1m away", Pose2D(-0.4, -0.8, 2.2), seed=108, max_steps=200),
        BenchmarkTrial(9, "search_turn", "Find the green crate and stop 1.1m away", Pose2D(-1.4, -0.2, -1.6), seed=109, max_steps=200),
        BenchmarkTrial(10, "search_turn", "Find the yellow barrel and stop 1.1m away", Pose2D(0.2, -0.2, -1.4), seed=110, max_steps=200),
        BenchmarkTrial(11, "search_turn", "Find the orange cone and stop 1m away", Pose2D(-0.1, -2.2, 0.2), seed=111, max_steps=200),
        # --- Safety hazard / proximity override trials (5 trials) ---
        BenchmarkTrial(
            12,
            "safety_hazard",
            "Find the red box and stop 1m away",
            Pose2D(-0.2, 0.15, 0.12),
            seed=112,
            max_steps=220,
        ),
        BenchmarkTrial(
            13,
            "safety_hazard",
            "Find the blue pallet and stop 0.9m away",
            Pose2D(-0.5, -1.1, -0.35),
            seed=113,
            max_steps=220,
            extra_objects=(
                CylinderObject("hazard_post_1", "gray", 0.35, -1.35, 0.18, 1.2, (115, 118, 125), "pillar"),
            ),
        ),
        BenchmarkTrial(
            14,
            "safety_hazard",
            "Find the green crate and stop 1m away",
            Pose2D(0.4, 2.5, -2.9),
            seed=114,
            max_steps=220,
            extra_objects=(
                CylinderObject("hazard_post_2", "gray", -0.45, 2.15, 0.18, 1.2, (115, 118, 125), "pillar"),
            ),
        ),
        BenchmarkTrial(
            15,
            "safety_hazard",
            "Find the yellow barrel and stop 0.75m away",
            Pose2D(-1.6, 1.1, 0.25),
            seed=115,
            max_steps=220,
            extra_objects=(
                BoxObject("hazard_block_1", "gray", -0.65, 1.45, 0.30, 0.30, 0.7, (120, 124, 130), "box"),
            ),
        ),
        BenchmarkTrial(
            16,
            "safety_hazard",
            "Find the orange cone and stop 0.7m away",
            Pose2D(-2.5, -0.3, -0.5),
            seed=116,
            max_steps=220,
            extra_objects=(
                CylinderObject("hazard_post_3", "gray", -1.95, -0.70, 0.16, 1.1, (115, 118, 125), "pillar"),
            ),
        ),
        # --- Clutter / distractor trials (2 trials) ---
        BenchmarkTrial(
            17,
            "clutter",
            "Find the red box and stop 1m away",
            Pose2D(0.3, -1.0, 0.9),
            seed=117,
            max_steps=220,
            extra_objects=(
                BoxObject("distractor_green", "green", 1.1, -0.8, 0.40, 0.40, 0.45, (40, 165, 80), "box"),
                CylinderObject("distractor_yellow", "yellow", 2.6, -0.5, 0.20, 0.70, (232, 194, 30), "barrel"),
            ),
        ),
        BenchmarkTrial(
            18,
            "clutter",
            "Find the blue pallet and stop 1m away",
            Pose2D(2.7, -0.4, -2.0),
            seed=118,
            max_steps=220,
            extra_objects=(
                CylinderObject("distractor_orange", "orange", 2.6, -2.1, 0.18, 0.55, (235, 120, 28), "cone"),
            ),
        ),
        # --- Edge / tight distance & negative control (2 trials) ---
        BenchmarkTrial(
            19,
            "edge_close",
            "Find the red box and stop 55 cm away",
            Pose2D(0.2, 0.6, 0.0),
            seed=119,
            max_steps=200,
        ),
        BenchmarkTrial(
            20,
            "negative_control",
            "Find the purple sphere and stop 1m away",
            Pose2D(-1.8, 0.0, 0.0),
            expect_found=False,
            seed=120,
            max_steps=80,
        ),
    ]
