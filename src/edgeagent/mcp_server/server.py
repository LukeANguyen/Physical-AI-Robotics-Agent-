"""Stdio JSON-RPC 2.0 MCP server exposing safety-guarded EdgeAgent robot tools."""

from __future__ import annotations

import json
import math
import sys
from typing import Any, TextIO

from jsonschema import ValidationError as JsonSchemaValidationError
from pydantic import ValidationError as PydanticValidationError

from edgeagent import __version__
from edgeagent.config import EdgeAgentConfig, load_config
from edgeagent.mcp_server.safety import SafetyGuard
from edgeagent.mcp_server.schemas import (
    EmergencyStopArgs,
    GetCameraFrameArgs,
    GetLidarScanArgs,
    NavToPoseArgs,
    SetVelocityArgs,
    TOOL_SCHEMAS,
    validate_tool_args,
)
from edgeagent.sim.backend import RobotBackend, VelocityCmd, wrap_angle
from edgeagent.sim.raycast_sim import RaycastSimBackend

MCP_PROTOCOL_VERSION = "2024-11-05"


class EdgeAgentToolExecutor:
    """Executes structured MCP robot tools through SafetyGuard onto any RobotBackend."""

    def __init__(self, backend: RobotBackend, config: EdgeAgentConfig | None = None) -> None:
        self.backend = backend
        self.config = config or load_config()
        self.safety = SafetyGuard(self.config.safety)
        self.tool_call_count = 0

    def list_tools(self) -> list[dict[str, Any]]:
        return TOOL_SCHEMAS

    def call_tool(self, name: str, raw_args: dict[str, Any] | None = None) -> dict[str, Any]:
        """Validate args, run tool, and return MCP tools/call result dictionary."""
        self.tool_call_count += 1
        try:
            args = validate_tool_args(name, raw_args)
        except (KeyError, ValueError, JsonSchemaValidationError, PydanticValidationError) as exc:
            return {
                "content": [{"type": "text", "text": f"Validation error: {exc}"}],
                "isError": True,
            }

        try:
            if name == "get_camera_frame":
                assert isinstance(args, GetCameraFrameArgs)
                return self._tool_get_camera_frame(args)
            if name == "get_lidar_scan":
                assert isinstance(args, GetLidarScanArgs)
                return self._tool_get_lidar_scan(args)
            if name == "nav_to_pose":
                assert isinstance(args, NavToPoseArgs)
                return self._tool_nav_to_pose(args)
            if name == "set_velocity":
                assert isinstance(args, SetVelocityArgs)
                return self._tool_set_velocity(args)
            if name == "emergency_stop":
                assert isinstance(args, EmergencyStopArgs)
                return self._tool_emergency_stop(args)
            if name == "get_robot_state":
                return self._tool_get_robot_state()
            raise KeyError(f"Unhandled tool: {name}")
        except Exception as exc:  # pragma: no cover - defensive RPC boundary
            return {
                "content": [{"type": "text", "text": f"Tool execution error: {exc}"}],
                "isError": True,
            }

    def _tool_get_camera_frame(self, args: GetCameraFrameArgs) -> dict[str, Any]:
        frame = self.backend.get_camera_frame()
        saved_path: str | None = None
        if args.save_path:
            out = RaycastSimBackend.save_frame_png(frame, args.save_path)
            saved_path = str(out)
        meta: dict[str, Any] = {
            "frame_id": frame.frame_id,
            "width": frame.width,
            "height": frame.height,
            "hfov_deg": frame.hfov_deg,
            "timestamp_s": round(frame.timestamp_s, 3),
            "saved_path": saved_path,
        }
        content: list[dict[str, Any]] = [{"type": "text", "text": json.dumps(meta)}]
        if args.include_base64:
            b64 = RaycastSimBackend.encode_frame_png_base64(frame)
            content.append({"type": "image", "data": b64, "mimeType": "image/png"})
        return {"content": content, "structuredContent": meta, "isError": False}

    def _tool_get_lidar_scan(self, args: GetLidarScanArgs) -> dict[str, Any]:
        scan = self.backend.get_lidar_scan()
        summary = scan.to_summary_dict(sectors=args.sectors)
        if args.include_ranges:
            summary["ranges_m"] = [round(float(v), 4) for v in scan.ranges.tolist()]
        return {
            "content": [{"type": "text", "text": json.dumps(summary)}],
            "structuredContent": summary,
            "isError": False,
        }

    def _tool_set_velocity(self, args: SetVelocityArgs) -> dict[str, Any]:
        scan = self.backend.get_lidar_scan()
        state_before = self.backend.get_state()
        safe_cmd, overrides = self.safety.filter_velocity(
            VelocityCmd(linear_mps=args.linear_mps, angular_rps=args.angular_rps),
            scan=scan,
            timestamp_s=state_before.timestamp_s,
        )
        state_after = self.backend.apply_velocity(safe_cmd, duration_s=args.duration_s)
        payload = {
            "applied_velocity": {
                "linear_mps": round(safe_cmd.linear_mps, 4),
                "angular_rps": round(safe_cmd.angular_rps, 4),
            },
            "pose": state_after.pose.to_dict(),
            "front_min_m": round(scan.min_distance_in_arc(self.config.safety.front_arc_half_angle_deg), 4),
            "safety_overrides": [ev.to_dict() for ev in overrides],
            "collision_count": state_after.collision_count,
            "timestamp_s": round(state_after.timestamp_s, 3),
        }
        return {
            "content": [{"type": "text", "text": json.dumps(payload)}],
            "structuredContent": payload,
            "isError": False,
        }

    def _tool_nav_to_pose(self, args: NavToPoseArgs) -> dict[str, Any]:
        st0 = self.backend.get_state()
        gx, gy, geofence_evs = self.safety.clamp_goal_pose(args.x, args.y, st0.timestamp_s)
        all_overrides = [ev.to_dict() for ev in geofence_evs]
        dt = self.config.robot.control_dt_s
        reached = False
        halted_by_safety = False
        steps_taken = 0

        for step in range(args.max_steps):
            steps_taken = step + 1
            st = self.backend.get_state()
            dx = gx - st.pose.x
            dy = gy - st.pose.y
            dist = math.hypot(dx, dy)
            if dist <= args.goal_tolerance_m:
                reached = True
                break

            target_yaw = math.atan2(dy, dx)
            yaw_err = wrap_angle(target_yaw - st.pose.yaw)
            ang = max(-args.angular_speed_rps, min(args.angular_speed_rps, 2.2 * yaw_err))
            # Rotate toward heading before driving quickly
            if abs(yaw_err) > math.radians(35.0):
                lin = 0.0
            else:
                lin = min(args.linear_speed_mps, max(0.05, 0.8 * dist))

            scan = self.backend.get_lidar_scan()
            safe_cmd, evs = self.safety.filter_velocity(
                VelocityCmd(linear_mps=lin, angular_rps=ang),
                scan=scan,
                timestamp_s=st.timestamp_s,
            )
            all_overrides.extend(ev.to_dict() for ev in evs)
            if lin > 0.0 and safe_cmd.linear_mps == 0.0:
                self.backend.stop()
                halted_by_safety = True
                break
            self.backend.apply_velocity(safe_cmd, duration_s=dt)

        if reached and args.yaw is not None:
            for _ in range(80):
                st = self.backend.get_state()
                err = wrap_angle(args.yaw - st.pose.yaw)
                if abs(err) <= math.radians(4.0):
                    break
                ang = max(-args.angular_speed_rps, min(args.angular_speed_rps, 2.4 * err))
                scan = self.backend.get_lidar_scan()
                safe_cmd, evs = self.safety.filter_velocity(
                    VelocityCmd(0.0, ang), scan=scan, timestamp_s=st.timestamp_s
                )
                all_overrides.extend(ev.to_dict() for ev in evs)
                self.backend.apply_velocity(safe_cmd, duration_s=dt)

        final_state = self.backend.get_state()
        final_dist = math.hypot(gx - final_state.pose.x, gy - final_state.pose.y)
        status = "reached" if reached else ("safety_stopped" if halted_by_safety else "max_steps_reached")
        payload = {
            "status": status,
            "reached": reached,
            "halted_by_safety": halted_by_safety,
            "target_pose": {"x": round(gx, 4), "y": round(gy, 4), "yaw": args.yaw},
            "final_pose": final_state.pose.to_dict(),
            "distance_error_m": round(final_dist, 4),
            "steps_taken": steps_taken,
            "collision_count": final_state.collision_count,
            "override_count": len(all_overrides),
            "safety_overrides": all_overrides[-10:],
        }
        return {
            "content": [{"type": "text", "text": json.dumps(payload)}],
            "structuredContent": payload,
            "isError": False,
        }

    def _tool_emergency_stop(self, args: EmergencyStopArgs) -> dict[str, Any]:
        st = self.backend.stop()
        ev = self.safety.record_emergency_stop(st.timestamp_s, args.reason)
        payload = {
            "stopped": True,
            "reason": args.reason,
            "pose": st.pose.to_dict(),
            "timestamp_s": round(st.timestamp_s, 3),
            "event": ev.to_dict(),
        }
        return {
            "content": [{"type": "text", "text": json.dumps(payload)}],
            "structuredContent": payload,
            "isError": False,
        }

    def _tool_get_robot_state(self) -> dict[str, Any]:
        st = self.backend.get_state()
        payload = {
            "backend": self.backend.backend_name,
            "pose": st.pose.to_dict(),
            "velocity": {
                "linear_mps": round(st.velocity.linear_mps, 4),
                "angular_rps": round(st.velocity.angular_rps, 4),
            },
            "collision_count": st.collision_count,
            "emergency_stopped": st.emergency_stopped,
            "timestamp_s": round(st.timestamp_s, 3),
            "tool_call_count": self.tool_call_count,
            "safety": self.safety.summary_dict(),
        }
        return {
            "content": [{"type": "text", "text": json.dumps(payload)}],
            "structuredContent": payload,
            "isError": False,
        }


class EdgeAgentMCPServer:
    """Line-delimited JSON-RPC 2.0 MCP server over stdin/stdout."""

    def __init__(self, executor: EdgeAgentToolExecutor) -> None:
        self.executor = executor

    def handle_message(self, msg: dict[str, Any]) -> dict[str, Any] | None:
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0" or "method" not in msg:
            return self._error(msg.get("id") if isinstance(msg, dict) else None, -32600, "Invalid Request")

        req_id = msg.get("id")
        method = msg["method"]
        params = msg.get("params") or {}

        # Notifications carry no id and expect no reply
        if method.startswith("notifications/"):
            return None

        if method == "initialize":
            return self._result(
                req_id,
                {
                    "protocolVersion": MCP_PROTOCOL_VERSION,
                    "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": {"name": "edgeagent-sim", "version": __version__},
                },
            )
        if method == "ping":
            return self._result(req_id, {})
        if method == "tools/list":
            return self._result(req_id, {"tools": self.executor.list_tools()})
        if method == "tools/call":
            if not isinstance(params, dict) or "name" not in params:
                return self._error(req_id, -32602, "tools/call requires 'name'")
            name = str(params["name"])
            arguments = params.get("arguments")
            return self._result(req_id, self.executor.call_tool(name, arguments))

        return self._error(req_id, -32601, f"Method not found: {method}")

    def serve_stdio(self, stdin: TextIO = sys.stdin, stdout: TextIO = sys.stdout) -> None:
        for raw_line in stdin:
            line = raw_line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError as exc:
                resp = self._error(None, -32700, f"Parse error: {exc.msg}")
                stdout.write(json.dumps(resp) + "\n")
                stdout.flush()
                continue
            resp = self.handle_message(msg)
            if resp is not None:
                stdout.write(json.dumps(resp) + "\n")
                stdout.flush()

    @staticmethod
    def _result(req_id: Any, result: dict[str, Any]) -> dict[str, Any]:
        return {"jsonrpc": "2.0", "id": req_id, "result": result}

    @staticmethod
    def _error(req_id: Any, code: int, message: str) -> dict[str, Any]:
        return {"jsonrpc": "2.0", "id": req_id, "error": {"code": code, "message": message}}
