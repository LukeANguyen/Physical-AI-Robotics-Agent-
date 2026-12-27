# EdgeAgent-Sim Architecture

EdgeAgent-Sim pairs a **Physical AI robotics control stack** (ROS 2 + Gazebo / deterministic raycast sim + MCP tool server + CNN/VLM perception) with a **verified SystemVerilog streaming image-processing accelerator** (parameterized FIFO + 3×3 line buffer + Sobel/convolution kernel).

## High-Level Dataflow

```mermaid
flowchart LR
    subgraph Sim["Simulation Backend (Dual-Mode)"]
        GZ["Gazebo + TurtleBot3 (WSL2 ROS 2)"]
        PY["Deterministic Raycast Sim (Windows/CI)"]
    end

    subgraph MCP["MCP Server (stdio JSON-RPC 2.0)"]
        TOOLS["get_camera_frame / get_lidar_scan / nav_to_pose / emergency_stop"]
        SAFE["Safety Gate: Velocity Clamp + Proximity E-Stop + Geofence"]
    end

    subgraph AI["Perception & Agent Loop"]
        PERC["Detector: Color+Sobel / YOLOv8n / SmolVLM"]
        AGENT["Natural-Language Task Planner"]
    end

    subgraph RTL["SystemVerilog Accelerator (iverilog / Verilator)"]
        FIFO1["streaming_fifo (in)"]
        LB["line_buffer_3x3"]
        SOB["sobel_filter_3x3"]
        FIFO2["streaming_fifo (out)"]
    end

    Sim <-->|"RGB Frame + 360° LiDAR + cmd_vel"| SAFE
    SAFE <--> TOOLS
    TOOLS <-->|"JSON Schema Tool Calls"| AGENT
    AGENT --> PERC
    PY -.->|"Hex/PGM Camera Frame"| FIFO1
    FIFO1 --> LB --> SOB --> FIFO2
    FIFO2 -.->|"Scoreboard vs Golden Python Model"| PERC
```

## Key Design Decisions

1. **Dual simulation backends behind one interface**: `RobotBackend` lets identical MCP tool calls, safety checks, perception detectors, and benchmark trials run either inside live ROS 2 + Gazebo (WSL2 Ubuntu) or inside a zero-install deterministic Python raycast simulator (Windows/CI).
2. **Safety enforcement at the MCP boundary**: The LLM agent never publishes raw `cmd_vel` commands directly. Every `nav_to_pose` request passes through velocity clamping (`max_linear_clamp_mps`, `max_angular_clamp_rps`), front-arc LiDAR proximity slowing/stopping (`obstacle_stop_distance_m`), and arena geofencing (`arena_half_extent_m`), with every override logged.
3. **Pluggable edge perception**: Detectors share a common `BaseDetector` protocol so CPU-only CI runs use the deterministic color + Sobel feature detector while Jetson/RTX hosts swap in `YOLOv8n` or `SmolVLM` via a single flag.
4. **Streaming RTL verified end-to-end**: The SystemVerilog accelerator accepts camera frames over a ready/valid interface, buffers pixels through parameterized FIFOs and a 3-line shift window, computes 3×3 Sobel gradients (plus optional blur/sharpen kernels), and is checked cycle-by-cycle against a bit-exact Python golden reference model using `iverilog -g2012` / `vvp` (plus Verilator-compatible concurrent SVAs).

## Roadmap by Milestone

- **Milestone 1 (Complete):** Project scaffold, safety/sensor config, WSL2 ROS 2 bootstrap script, environment probe, architecture docs.
- **Milestone 2:** Gazebo SDF warehouse world, TurtleBot3 ROS 2 bringup package, deterministic raycast simulator backend.
- **Milestone 3:** MCP stdio JSON-RPC 2.0 server with strict JSON schemas and safety guardrails.
- **Milestone 4:** Perception backends (Color+Sobel, YOLOv8n, SmolVLM), natural-language task parser, Jetson export/Dockerfile.
- **Milestone 5:** 20-trial scripted benchmark suite, telemetry CSV/JSON, SVG visualization plots.
- **Milestone 6:** Parameterized SystemVerilog streaming FIFO, 3×3 line buffer, Sobel/convolution engine, top-level wrapper.
- **Milestone 7:** Python golden reference model, self-checking testbenches, VCD waveforms & GTKWave preset.
- **Milestone 8:** RTL-in-the-loop bridge, GitHub Actions CI, developer walkthrough tutorial, 2-minute demo script.
