# EdgeAgent-Sim — Physical AI Robotics Agent (MCP + VLM) & SystemVerilog Accelerator

A full-stack portfolio project combining **ROS 2 / Gazebo simulation**, a **safety-guarded Model Context Protocol (MCP) robot tool server**, **pluggable CNN / VLM perception** for natural-language tasks, and a **verified SystemVerilog streaming 3×3 Sobel edge-AI hardware accelerator**.

## Status

Work in progress — Wave 7 (bit-exact Python golden model, self-checking SystemVerilog testbenches, real `iverilog`/`vvp` verification, GTKWave layout, and VCD waveform preview).

| Component | Target | Status |
|---|---|---|
| Environment setup & WSL2 ROS 2 script | `scripts/setup_wsl_ros2.sh`, `scripts/check_env.py` | Ready |
| Config & safety policy | `configs/robot_safety.yaml`, `src/edgeagent/config.py` | Ready |
| Gazebo warehouse world & simulator backend | `ros2_ws/`, `src/edgeagent/sim/` | Ready |
| MCP server & safety guardrails | `src/edgeagent/mcp_server/` | Ready |
| Perception loop (Color+Sobel / YOLOv8n / SmolVLM) | `src/edgeagent/perception/`, `docker/`, `scripts/` | Ready |
| 20-trial benchmark harness | `benchmarks/` | Ready |
| SystemVerilog FIFO + 3×3 Sobel RTL | `rtl/src/`, `rtl/Makefile` | Ready |
| Golden model & self-checking verification | `rtl/tb/`, `rtl/scripts/`, `rtl/results/`, `rtl/waveforms/` | Ready |
| CI, walkthrough tutorial & 2-min demo script | `.github/`, `docs/` | Planned |
| CI, walkthrough tutorial & 2-min demo script | `.github/`, `docs/` | Planned |

## Quick Start

### 1. Check local tools

```bash
python scripts/check_env.py
```

### 2. Inspect validated robot/safety config

```bash
python -m pip install -e .
edgeagent-env
```

### 3. WSL2 (Ubuntu 22.04 or 24.04) ROS 2 + Gazebo + RTL tools

On Windows, install Ubuntu in WSL2 (`wsl --install -d Ubuntu-22.04`), then inside Ubuntu run:

```bash
chmod +x scripts/setup_wsl_ros2.sh
./scripts/setup_wsl_ros2.sh
```

See [docs/architecture.md](docs/architecture.md) for the full system diagram and design decisions.

## License

MIT — see [LICENSE](LICENSE).
