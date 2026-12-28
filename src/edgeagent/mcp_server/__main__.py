"""CLI entry point for launching the EdgeAgent-Sim MCP stdio server."""

from __future__ import annotations

import argparse

from edgeagent.config import load_config
from edgeagent.mcp_server.server import EdgeAgentMCPServer, EdgeAgentToolExecutor
from edgeagent.sim.raycast_sim import RaycastSimBackend
from edgeagent.sim.ros2_backend import Ros2GazeboBackend


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="EdgeAgent-Sim MCP stdio JSON-RPC 2.0 server")
    parser.add_argument("--backend", choices=["sim", "ros2"], default="sim")
    parser.add_argument("--config", default=None, help="Path to robot_safety.yaml")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    backend = RaycastSimBackend(config=cfg, seed=args.seed) if args.backend == "sim" else Ros2GazeboBackend(config=cfg)
    executor = EdgeAgentToolExecutor(backend=backend, config=cfg)
    EdgeAgentMCPServer(executor).serve_stdio()


if __name__ == "__main__":
    main()
