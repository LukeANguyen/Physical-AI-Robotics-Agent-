# EdgeAgent-Sim — Physical AI Robotics Agent (MCP + VLM) & SystemVerilog Accelerator

[![CI](https://github.com/LukeANguyen/Physical-AI-Robotics-Agent-/actions/workflows/ci.yml/badge.svg)](https://github.com/LukeANguyen/Physical-AI-Robotics-Agent-/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-3776AB.svg)](pyproject.toml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](ros2_ws/src/edgeagent_bringup)
[![SystemVerilog](https://img.shields.io/badge/RTL-SystemVerilog%20%7C%20iverilog%2012-00ADD8.svg)](rtl/)

An end-to-end **Physical AI robotics & edge-hardware portfolio project** combining:
1. **Dual-Mode Robotics Simulation** — ROS 2 + Gazebo TurtleBot3 warehouse world (`edgeagent_bringup`) *plus* a deterministic pure-Python raycast RGB + 360° LiDAR backend for Windows/CI.
2. **Safety-Guarded MCP Tool Server** — Stdio JSON-RPC 2.0 server exposing `get_camera_frame`, `get_lidar_scan`, `nav_to_pose`, `set_velocity`, `emergency_stop`, and `get_robot_state` with Draft 2020-12 JSON Schemas, Pydantic v2 validation, velocity clamping, geofencing, and LiDAR proximity slow/stop.
3. **Pluggable CNN / VLM Perception** — `ColorEdgeDetector` (CPU NumPy + RTL-matched 3×3 Sobel), `YOLOv8nDetector` (PyTorch + Jetson ONNX/TensorRT export), and `SmolVLMDetector` (open-weight VLM grounding) driving natural-language tasks (*"Find the red box and stop 1m away"*).
4. **Verified SystemVerilog Streaming Accelerator** — Parameterized `streaming_fifo` (with immediate assertions + `USE_SVA` concurrent SVAs), `line_buffer_3x3`, `sobel_filter_3x3` (Sobel / Gaussian blur / Laplacian sharpen + threshold), and `edge_accel_top` verified **0/3,600 mismatches** against a bit-exact Python golden model in Icarus Verilog 12.0.

## Architecture

```mermaid
flowchart LR
    subgraph Sim["Dual Simulation Backend"]
        GZ["Gazebo + TurtleBot3 (WSL2 ROS 2)"]
        PY["RaycastSimBackend (Windows / CI)"]
    end

    subgraph MCP["MCP Stdio JSON-RPC 2.0 Server"]
        SAFE["SafetyGuard (Clamp / Geofence / Proximity Stop)"]
        TOOLS["get_camera_frame | get_lidar_scan | nav_to_pose | set_velocity | emergency_stop"]
    end

    subgraph AI["Perception & Agent Loop"]
        DET["Color+Sobel / YOLOv8n / SmolVLM"]
        AGENT["Sense-Think-Act-Verify Planner"]
    end

    subgraph RTL["SystemVerilog Accelerator (iverilog / Verilator)"]
        F1["streaming_fifo (in)"] --> LB["line_buffer_3x3"] --> SOB["sobel_filter_3x3"] --> F2["streaming_fifo (out)"]
    end

    Sim <-->|"RGB + 360° LiDAR + cmd_vel"| SAFE
    SAFE <--> TOOLS
    TOOLS <-->|"JSON Schema Tool Calls"| AGENT
    AGENT --> DET
    PY -->|"HIL Bridge (hex / vvp)"| F1
    F2 -->|"Bit-exact Scoreboard vs Python Golden"| DET
```

## Measured Results

> **Transparency note:** All metrics below were actually executed on Windows 11 (AMD Radeon 760M, Python 3.13.3, Icarus Verilog 12.0) using `RaycastSimBackend` + `ColorEdgeDetector` and live `iverilog`/`vvp` RTL simulation. Live Gazebo physics (`--backend ros2`) and GPU `YOLOv8n`/`SmolVLM` runs are supported via the included WSL2 setup script and Jetson Dockerfile.

### 20-Trial Robotics & Perception Benchmark ([full report](benchmarks/results/report.md))

| Metric | Measured Value |
|---|---|
| Positive task success rate | **16 / 19 (84.2%)** |
| Negative control rejection | **1 / 1** (`purple sphere` → `target_not_found`) |
| Overall pass rate | **17 / 20 (85.0%)** |
| Mean / p95 perception latency | **2.333 ms / 5.702 ms** (CPU NumPy + Sobel) |
| Total MCP safety overrides | **394** (`69 proximity_slow`, `307 proximity_stop`, `18 emergency_stop`) |
| Collisions across 2,138 MCP calls | **0** |

![Benchmark Dashboard](benchmarks/results/benchmark_dashboard.svg)

![Warehouse Trajectories](benchmarks/results/warehouse_trajectories.svg)

### SystemVerilog Accelerator Verification ([full report](rtl/results/verification_report.md))

| Check | Result |
|---|---|
| Compile (`iverilog -g2012 -Wall`) | **0 errors, 0 warnings** |
| Standalone `streaming_fifo` TB | **382 / 382 checks, 0 mismatches** (`overflow`/`underflow` guards OK) |
| `edge_accel_top` scoreboard (4 tests) | **3,600 / 3,600 pixels, 0 mismatches (100.00%)** |
| Clean frame throughput (`32×32 → 30×30`) | **1,029 cycles** (`0` stalls, **0.8746 px/cyc** effective) |
| Mid-stream reset recovery | **PASS** (`110` aborted pixels, FIFOs cleared cleanly) |
| Python NumPy hex cross-check | **0 mismatches** (Sobel & thresholded outputs) |

![Warehouse Gray vs RTL Sobel Output](rtl/results/sobel_comparison.png)

![Real Icarus Verilog VCD Waveform Preview](rtl/results/waveform_preview.svg)

## Quick Start

### 1. Probe environment & run all tests

```bash
python scripts/check_env.py
python -m pip install -e .
python -m unittest discover -s tests -v
```

### 2. Launch the MCP stdio server

```bash
edgeagent-mcp --backend sim        # Zero-install deterministic simulator
edgeagent-mcp --backend ros2       # Live ROS 2 / Gazebo (inside WSL2 Ubuntu)
```

### 3. Reproduce benchmark & RTL verification

```bash
python benchmarks/run_benchmark.py
python rtl/scripts/run_verification.py
python -m edgeagent.hil.rtl_sobel_bridge --mode 0 --thresh 60 --save rtl_edge.png
gtkwave rtl/build/edge_accel.vcd rtl/waveforms/edge_accel.gtkw
```

### 4. Optional WSL2 (ROS 2 + Gazebo) & Jetson Orin

```bash
# Inside WSL2 Ubuntu 22.04 / 24.04:
./scripts/setup_wsl_ros2.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch edgeagent_bringup sim_warehouse.launch.py

# Jetson Orin TensorRT export:
python scripts/export_onnx_jetson.py --weights yolov8n.pt --imgsz 320
```

## Documentation

- [Architecture & Design Decisions](docs/architecture.md)
- [Step-by-Step Developer Walkthrough](docs/tutorial.md)
- [2-Minute Demo Video Recording Script](docs/demo_script.md)
- [20-Trial Benchmark Report](benchmarks/results/report.md)
- [RTL Verification Report](rtl/results/verification_report.md)

## Repository Layout

```text
configs/       Robot, sensor, arena & safety guard defaults (robot_safety.yaml)
docker/        Jetson Orin JetPack 6 container (Dockerfile.jetson)
docs/          Architecture diagram, tutorial blog post, 2-min demo script
ros2_ws/       ROS 2 ament_python package, warehouse SDF, launch & safety watchdog
src/edgeagent/ Config, dual sim backends, MCP server/client, perception, HIL bridge
benchmarks/    20 scripted trials, runner, SVG chart generator, measured results
rtl/           SystemVerilog RTL, Makefile, golden model, TBs, GTKWave, VCD SVG
scripts/       Environment probe, WSL2 ROS 2 installer, Jetson ONNX/TRT exporter
tests/         Unit, stdio MCP, benchmark smoke, RTL & HIL integration tests
```

## License

MIT — see [LICENSE](LICENSE).
