"""Deterministic pure-Python/NumPy raycast RGB camera, 2D LiDAR, and diff-drive sim."""

from __future__ import annotations

import base64
import copy
import io
import math
from pathlib import Path

import numpy as np
from PIL import Image

from edgeagent.config import EdgeAgentConfig, load_config
from edgeagent.sim.backend import (
    CameraFrame,
    LidarScan,
    Pose2D,
    RobotState,
    VelocityCmd,
    wrap_angle,
)
from edgeagent.sim.world import BoxObject, CylinderObject, WarehouseWorld, WorldObject, default_warehouse_world


def _ray_aabb_intersect(
    ox: float,
    oy: float,
    dx: np.ndarray,
    dy: np.ndarray,
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
) -> np.ndarray:
    """Vectorized 2D slab ray-AABB intersection; returns hit distances (inf if miss)."""
    eps = 1e-12
    inv_x = np.where(np.abs(dx) > eps, 1.0 / np.where(np.abs(dx) > eps, dx, eps), np.copysign(1e12, dx))
    inv_y = np.where(np.abs(dy) > eps, 1.0 / np.where(np.abs(dy) > eps, dy, eps), np.copysign(1e12, dy))

    tx1 = (min_x - ox) * inv_x
    tx2 = (max_x - ox) * inv_x
    tmin_x = np.minimum(tx1, tx2)
    tmax_x = np.maximum(tx1, tx2)

    ty1 = (min_y - oy) * inv_y
    ty2 = (max_y - oy) * inv_y
    tmin_y = np.minimum(ty1, ty2)
    tmax_y = np.maximum(ty1, ty2)

    t_enter = np.maximum(tmin_x, tmin_y)
    t_exit = np.minimum(tmax_x, tmax_y)
    hit = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter > 1e-5)
    return np.where(hit, t_enter, np.inf)


def _ray_circle_intersect(
    ox: float,
    oy: float,
    dx: np.ndarray,
    dy: np.ndarray,
    cx: float,
    cy: float,
    radius: float,
) -> np.ndarray:
    """Vectorized 2D ray-circle intersection; returns nearest positive distance (inf if miss)."""
    fx = ox - cx
    fy = oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - c
    valid = disc >= 0.0
    sqrt_d = np.sqrt(np.maximum(disc, 0.0))
    t1 = -b - sqrt_d
    t2 = -b + sqrt_d
    t = np.where(t1 > 1e-5, t1, np.where(t2 > 1e-5, t2, np.inf))
    return np.where(valid, t, np.inf)


class RaycastSimBackend:
    """Zero-dependency simulation backend compatible with Windows, Linux, and CI."""

    backend_name: str = "raycast_sim"

    def __init__(
        self,
        config: EdgeAgentConfig | None = None,
        world: WarehouseWorld | None = None,
        initial_pose: Pose2D | None = None,
        seed: int = 42,
    ) -> None:
        self.config = config or load_config()
        self.world = copy.deepcopy(world) if world is not None else default_warehouse_world()
        self._default_objects = copy.deepcopy(self.world.objects)
        self._rng = np.random.default_rng(seed)
        self._seed = seed
        self._pose = initial_pose or Pose2D(x=-2.2, y=0.0, yaw=0.0)
        self._velocity = VelocityCmd(0.0, 0.0)
        self._time_s = 0.0
        self._frame_id = 0
        self._collision_count = 0
        self._emergency_stopped = False
        self._trajectory: list[tuple[float, float]] = [(self._pose.x, self._pose.y)]
        self._camera_height_m = 0.28

    def get_state(self) -> RobotState:
        return RobotState(
            pose=self._pose,
            velocity=self._velocity,
            timestamp_s=self._time_s,
            collision_count=self._collision_count,
            emergency_stopped=self._emergency_stopped,
            trajectory=list(self._trajectory),
        )

    def _raycast_scene(self, angles_world: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Cast rays in world frame; returns (distances, hit_heights, hit_rgb[N,3])."""
        ox, oy = self._pose.x, self._pose.y
        dx = np.cos(angles_world)
        dy = np.sin(angles_world)
        n = angles_world.shape[0]
        eps = 1e-12

        # Outer room walls
        t_pos_x = np.where(dx > eps, (self.world.half_w - ox) / np.where(dx > eps, dx, eps), np.inf)
        t_neg_x = np.where(dx < -eps, (-self.world.half_w - ox) / np.where(dx < -eps, dx, -eps), np.inf)
        t_pos_y = np.where(dy > eps, (self.world.half_h - oy) / np.where(dy > eps, dy, eps), np.inf)
        t_neg_y = np.where(dy < -eps, (-self.world.half_h - oy) / np.where(dy < -eps, dy, -eps), np.inf)

        best_t = np.minimum(np.minimum(t_pos_x, t_neg_x), np.minimum(t_pos_y, t_neg_y))
        best_h = np.full(n, self.world.wall_height_m, dtype=np.float64)
        best_rgb = np.empty((n, 3), dtype=np.float64)

        # Alternate north/south vs east/west wall tones for clear spatial edges
        is_x_wall = np.minimum(t_pos_x, t_neg_x) <= np.minimum(t_pos_y, t_neg_y)
        best_rgb[is_x_wall] = np.array([186.0, 192.0, 198.0])
        best_rgb[~is_x_wall] = np.array([162.0, 169.0, 178.0])

        # Vertical stripe seam every 1.0m on walls to aid visual depth & Sobel testing
        hit_wx = ox + dx * best_t
        hit_wy = oy + dy * best_t
        wall_coord = np.where(is_x_wall, hit_wy, hit_wx)
        seam = np.abs((wall_coord + 100.0) % 1.0 - 0.5) > 0.475
        best_rgb[seam] *= 0.78

        for obj in self.world.objects:
            if isinstance(obj, BoxObject):
                t_obj = _ray_aabb_intersect(
                    ox, oy, dx, dy, obj.min_x, obj.max_x, obj.min_y, obj.max_y
                )
            else:
                t_obj = _ray_circle_intersect(ox, oy, dx, dy, obj.x, obj.y, obj.radius)

            closer = t_obj < best_t
            if np.any(closer):
                best_t = np.where(closer, t_obj, best_t)
                best_h = np.where(closer, obj.height, best_h)
                # Subtle side shading for box faces vs cylinders
                obj_rgb = np.array(obj.rgb, dtype=np.float64)
                if isinstance(obj, BoxObject):
                    hx = ox + dx[closer] * t_obj[closer]
                    hy = oy + dy[closer] * t_obj[closer]
                    dist_x = np.minimum(np.abs(hx - obj.min_x), np.abs(hx - obj.max_x))
                    dist_y = np.minimum(np.abs(hy - obj.min_y), np.abs(hy - obj.max_y))
                    shade = np.where(dist_x < dist_y, 1.0, 0.80)[:, None]
                    best_rgb[closer] = obj_rgb * shade
                else:
                    hx = ox + dx[closer] * t_obj[closer] - obj.x
                    hy = oy + dy[closer] * t_obj[closer] - obj.y
                    norm = np.maximum(np.hypot(hx, hy), 1e-6)
                    nx, ny = hx / norm, hy / norm
                    lambert = np.clip(0.55 + 0.45 * (nx * 0.6 + ny * 0.8), 0.45, 1.0)[:, None]
                    best_rgb[closer] = obj_rgb * lambert

        return best_t, best_h, best_rgb

    def get_lidar_scan(self) -> LidarScan:
        cfg = self.config.sensors.lidar
        n = cfg.num_beams
        angle_min = -math.pi
        angle_increment = (2.0 * math.pi) / n
        angle_max = angle_min + angle_increment * (n - 1)
        rel_angles = angle_min + np.arange(n, dtype=np.float64) * angle_increment
        world_angles = self._pose.yaw + rel_angles

        dists, _, _ = self._raycast_scene(world_angles)
        if cfg.noise_std_m > 0.0:
            dists = dists + self._rng.normal(0.0, cfg.noise_std_m, size=n)
        ranges = np.clip(dists, cfg.range_min_m, cfg.range_max_m).astype(np.float32)

        return LidarScan(
            ranges=ranges,
            angle_min=angle_min,
            angle_max=angle_max,
            angle_increment=angle_increment,
            range_min=cfg.range_min_m,
            range_max=cfg.range_max_m,
            timestamp_s=self._time_s,
        )

    def get_camera_frame(self) -> CameraFrame:
        cfg = self.config.sensors.camera
        w, h = cfg.width, cfg.height
        hfov = math.radians(cfg.hfov_deg)
        focal = (0.5 * w) / math.tan(0.5 * hfov)

        # Column offsets (left -> positive yaw offset in ROS right-handed frame)
        u = np.arange(w, dtype=np.float64) - (w - 1) * 0.5
        col_angles = -np.arctan(u / focal)
        world_angles = self._pose.yaw + col_angles
        cos_corr = np.cos(col_angles)

        raw_t, hit_h, hit_rgb = self._raycast_scene(world_angles)
        # Perpendicular depth prevents fisheye bowing
        perp_d = np.maximum(raw_t * cos_corr, cfg.near_clip_m)

        # Background sky/ceiling & floor
        horizon = h * 0.5
        v = np.arange(h, dtype=np.float64)[:, None]
        img = np.empty((h, w, 3), dtype=np.float64)

        ceil_t = np.clip((horizon - v) / horizon, 0.0, 1.0)
        ceil_color = np.array([216.0, 224.0, 232.0]) * (0.85 + 0.15 * ceil_t[:, :, None])
        floor_t = np.clip((v - horizon) / horizon, 0.0, 1.0)
        floor_color = np.array([108.0, 114.0, 120.0]) * (0.72 + 0.28 * floor_t[:, :, None])

        # Simple floor grid projection for crisp ground context
        is_floor = v >= horizon
        img[:] = np.where(is_floor[:, :, None], floor_color, ceil_color)
        dy_floor = np.maximum(v - horizon, 0.5)
        floor_dist = (self._camera_height_m * focal) / dy_floor
        fx_world = self._pose.x + floor_dist * (np.cos(world_angles)[None, :] / cos_corr[None, :])
        fy_world = self._pose.y + floor_dist * (np.sin(world_angles)[None, :] / cos_corr[None, :])
        tile = ((np.floor(fx_world * 1.0).astype(np.int64) + np.floor(fy_world * 1.0).astype(np.int64)) & 1) == 1
        tile_mask = is_floor & tile
        img[tile_mask] *= 0.88

        # Draw fog-attenuated room walls first so shorter objects never reveal a flat band behind them
        wall_t, wall_rgb = self._raycast_walls_only(world_angles)
        wall_perp_d = np.maximum(wall_t * cos_corr, cfg.near_clip_m)
        wall_fog = np.clip(1.0 / (1.0 + 0.09 * wall_perp_d), 0.38, 1.0)
        wall_shaded = wall_rgb * wall_fog[:, None]
        wall_top = horizon - ((self.world.wall_height_m - self._camera_height_m) * focal) / wall_perp_d
        wall_bottom = horizon + (self._camera_height_m * focal) / wall_perp_d
        wall_mask = (v >= wall_top[None, :]) & (v <= wall_bottom[None, :])
        img = np.where(wall_mask[:, :, None], wall_shaded[None, :, :], img)

        # Overlay foreground hit column (objects/walls) with distance attenuation
        fog = np.clip(1.0 / (1.0 + 0.09 * perp_d), 0.38, 1.0)
        shaded_rgb = hit_rgb * fog[:, None]
        y_bottom = horizon + (self._camera_height_m * focal) / perp_d
        y_top = horizon - ((hit_h - self._camera_height_m) * focal) / perp_d
        obj_mask = (v >= y_top[None, :]) & (v <= y_bottom[None, :])
        img = np.where(obj_mask[:, :, None], shaded_rgb[None, :, :], img)

        self._frame_id += 1
        return CameraFrame(
            rgb=np.clip(img, 0, 255).astype(np.uint8),
            hfov_deg=cfg.hfov_deg,
            timestamp_s=self._time_s,
            frame_id=self._frame_id,
        )

    def _raycast_walls_only(self, world_angles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ox, oy = self._pose.x, self._pose.y
        dx = np.cos(world_angles)
        dy = np.sin(world_angles)
        n = world_angles.shape[0]
        eps = 1e-12
        txp = np.where(dx > eps, (self.world.half_w - ox) / np.where(dx > eps, dx, eps), np.inf)
        txn = np.where(dx < -eps, (-self.world.half_w - ox) / np.where(dx < -eps, dx, -eps), np.inf)
        typ = np.where(dy > eps, (self.world.half_h - oy) / np.where(dy > eps, dy, eps), np.inf)
        tyn = np.where(dy < -eps, (-self.world.half_h - oy) / np.where(dy < -eps, dy, -eps), np.inf)
        best_t = np.minimum(np.minimum(txp, txn), np.minimum(typ, tyn))
        is_x_wall = np.minimum(txp, txn) <= np.minimum(typ, tyn)
        rgb = np.empty((n, 3), dtype=np.float64)
        rgb[is_x_wall] = np.array([186.0, 192.0, 198.0])
        rgb[~is_x_wall] = np.array([162.0, 169.0, 178.0])
        hit_wx = ox + dx * best_t
        hit_wy = oy + dy * best_t
        wall_coord = np.where(is_x_wall, hit_wy, hit_wx)
        seam = np.abs((wall_coord + 100.0) % 1.0 - 0.5) > 0.475
        rgb[seam] *= 0.78
        return best_t, rgb

    def apply_velocity(self, cmd: VelocityCmd, duration_s: float) -> RobotState:
        """Advance differential-drive kinematics using fixed sub-steps."""
        if duration_s <= 0.0:
            return self.get_state()
        self._emergency_stopped = False
        dt_max = self.config.robot.control_dt_s
        steps = max(1, int(math.ceil(duration_s / dt_max)))
        dt = duration_s / steps
        radius = self.config.robot.radius_m
        self._velocity = cmd

        for _ in range(steps):
            new_yaw = wrap_angle(self._pose.yaw + cmd.angular_rps * dt)
            mid_yaw = wrap_angle(self._pose.yaw + 0.5 * cmd.angular_rps * dt)
            nx = self._pose.x + cmd.linear_mps * math.cos(mid_yaw) * dt
            ny = self._pose.y + cmd.linear_mps * math.sin(mid_yaw) * dt
            if self.world.collides_with_circle(nx, ny, radius):
                self._collision_count += 1
                self._pose = Pose2D(self._pose.x, self._pose.y, new_yaw)
                self._velocity = VelocityCmd(0.0, cmd.angular_rps)
            else:
                self._pose = Pose2D(nx, ny, new_yaw)
            self._time_s += dt
            self._trajectory.append((self._pose.x, self._pose.y))

        return self.get_state()

    def stop(self) -> RobotState:
        self._velocity = VelocityCmd(0.0, 0.0)
        self._emergency_stopped = True
        return self.get_state()

    def reset(
        self,
        pose: Pose2D | None = None,
        world_objects: list[WorldObject] | None = None,
    ) -> RobotState:
        self._rng = np.random.default_rng(self._seed)
        if world_objects is not None:
            self.world.objects = copy.deepcopy(world_objects)
        else:
            self.world.objects = copy.deepcopy(self._default_objects)
        self._pose = pose or Pose2D(x=-2.2, y=0.0, yaw=0.0)
        self._velocity = VelocityCmd(0.0, 0.0)
        self._time_s = 0.0
        self._frame_id = 0
        self._collision_count = 0
        self._emergency_stopped = False
        self._trajectory = [(self._pose.x, self._pose.y)]
        return self.get_state()

    @staticmethod
    def encode_frame_png_base64(frame: CameraFrame) -> str:
        buf = io.BytesIO()
        Image.fromarray(frame.rgb, mode="RGB").save(buf, format="PNG")
        return base64.b64encode(buf.getvalue()).decode("ascii")

    @staticmethod
    def save_frame_png(frame: CameraFrame, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(frame.rgb, mode="RGB").save(out, format="PNG")
        return out
