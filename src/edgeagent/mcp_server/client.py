"""Minimal stdio JSON-RPC 2.0 client for talking to the EdgeAgent-Sim MCP server."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Any


class StdioMCPClient:
    """Spawns and communicates with `python -m edgeagent.mcp_server` over stdio."""

    def __init__(self, backend: str = "sim", seed: int = 42, extra_env: dict[str, str] | None = None) -> None:
        self.backend = backend
        self.seed = seed
        self._extra_env = extra_env or {}
        self._proc: subprocess.Popen[str] | None = None
        self._next_id = 1
        self.server_info: dict[str, Any] = {}

    def __enter__(self) -> StdioMCPClient:
        env = os.environ.copy()
        src_dir = str(Path(__file__).resolve().parents[2])
        existing = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = f"{src_dir}{os.pathsep}{existing}" if existing else src_dir
        env.update(self._extra_env)

        self._proc = subprocess.Popen(
            [sys.executable, "-m", "edgeagent.mcp_server", "--backend", self.backend, "--seed", str(self.seed)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            env=env,
        )
        init = self.request(
            "initialize",
            {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "edgeagent-client", "version": "0.1.0"},
            },
        )
        self.server_info = init.get("serverInfo", {})
        self.notify("notifications/initialized", {})
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        if self._proc is not None:
            if self._proc.stdin and not self._proc.stdin.closed:
                self._proc.stdin.close()
            try:
                self._proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=1.0)
            if self._proc.stdout and not self._proc.stdout.closed:
                self._proc.stdout.close()
            if self._proc.stderr and not self._proc.stderr.closed:
                self._proc.stderr.close()
            self._proc = None

    def send_raw(self, raw_line: str) -> dict[str, Any]:
        assert self._proc and self._proc.stdin and self._proc.stdout
        self._proc.stdin.write(raw_line.rstrip("\n") + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            stderr_out = self._proc.stderr.read() if self._proc.stderr else ""
            raise RuntimeError(f"MCP server closed stdout unexpectedly. stderr={stderr_out}")
        return json.loads(line)

    def notify(self, method: str, params: dict[str, Any] | None = None) -> None:
        assert self._proc and self._proc.stdin
        payload = {"jsonrpc": "2.0", "method": method, "params": params or {}}
        self._proc.stdin.write(json.dumps(payload) + "\n")
        self._proc.stdin.flush()

    def request(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        req_id = self._next_id
        self._next_id += 1
        msg = {"jsonrpc": "2.0", "id": req_id, "method": method, "params": params or {}}
        resp = self.send_raw(json.dumps(msg))
        if "error" in resp:
            raise RuntimeError(f"MCP error {resp['error']['code']}: {resp['error']['message']}")
        return resp["result"]

    def ping(self) -> dict[str, Any]:
        return self.request("ping", {})

    def list_tools(self) -> list[dict[str, Any]]:
        return self.request("tools/list", {})["tools"]

    def call_tool(self, name: str, arguments: dict[str, Any] | None = None) -> dict[str, Any]:
        return self.request("tools/call", {"name": name, "arguments": arguments or {}})
