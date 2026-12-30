# Building EdgeAgent-Sim: Connecting MCP Robotics Agents to Verified SystemVerilog Hardware

This walkthrough walks step-by-step through how **EdgeAgent-Sim** connects a natural-language robotics agent (ROS 2 / Gazebo + MCP + CNN/VLM perception) with a bit-exact verified SystemVerilog streaming 3×3 Sobel edge-AI accelerator — all runnable on a laptop without a physical Jetson or FPGA board.

---

## 1. Why Put Safety Guardrails at the MCP Boundary?

When connecting an LLM or Vision-Language Model to a mobile robot, the model should never publish raw `/cmd_vel` twists straight to motor controllers. EdgeAgent-Sim places every robot capability behind a **Model Context Protocol (MCP)** stdio JSON-RPC 2.0 server (`src/edgeagent/mcp_server/`):

- `get_camera_frame` — RGB image capture (optional PNG base64 + metadata)
- `get_lidar_scan` — 360° 2D LiDAR sector summary + optional raw ranges
- `nav_to_pose` — geofenced closed-loop waypoint navigation
- `set_velocity` — clamped velocity step with front-arc LiDAR slow/stop
- `emergency_stop` — immediate latched zero-velocity halt
- `get_robot_state` — pose, velocity, collision count, and safety audit counters

Every tool call passes **Draft 2020-12 JSON Schema + Pydantic v2 validation** (rejecting `NaN`, `Inf`, and unknown fields), then passes `SafetyGuard`:

1. Hard linear/angular velocity clamp (`±0.20 m/s`, `±1.50 rad/s`)
2. Arena geofence clamp (`±3.65 m` inside the `8 m × 8 m` warehouse)
3. Front-arc LiDAR proximity slow zone (`< 0.85 m`) and hard stop (`< 0.42 m`, still permitting reverse and turning in place)

---

## 2. Environment Setup (Windows, WSL2 Ubuntu, or Linux)

Probe your machine first:

```bash
python scripts/check_env.py
```

- **Windows / macOS / CI zero-install mode:** Works immediately using `RaycastSimBackend` (deterministic NumPy raycast camera + 360° LiDAR + diff-drive collisions) and `iverilog`/`vvp` for RTL simulation.
- **Full ROS 2 + Gazebo mode (WSL2 Ubuntu 22.04 or 24.04):**

```bash
# Run inside PowerShell on Windows once:
wsl --install -d Ubuntu-22.04

# Then inside Ubuntu:
chmod +x scripts/setup_wsl_ros2.sh
./scripts/setup_wsl_ros2.sh
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
```

Build and launch the synchronized warehouse world (`ros2_ws/src/edgeagent_bringup/worlds/warehouse_room.sdf`):

```bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch edgeagent_bringup sim_warehouse.launch.py
```

Then switch the MCP server backend flag from `--backend sim` to `--backend ros2`.

---

## 3. Running Perception & Natural-Language Tasks

All perception backends implement `BaseDetector`:

| Backend | Dependencies | Notes |
|---|---|---|
| `color_edge` | NumPy + Pillow (default) | HSV segmentation + exact RTL-matched 3×3 Sobel L1 edge density; runs in ~2.3 ms on CPU |
| `yolov8n` | `pip install -e ".[vision-yolo]"` | Lightweight PyTorch CNN; Jetson ONNX/TensorRT export via `scripts/export_onnx_jetson.py` |
| `smolvlm` | `pip install -e ".[vision-vlm]"` | Open-weight Vision-Language Model grounding (`HuggingFaceTB/SmolVLM-256M-Instruct`) |

A natural-language prompt such as `"Find the red box and stop 1m away"` is parsed into a structured target (`color="red"`, `object="box"`, `stop_distance_m=1.0`), then executed through the Sense-Think-Act-Verify loop calling only MCP tools (`get_camera_frame`, `get_lidar_scan`, `set_velocity`, `emergency_stop`).

---

## 4. Benchmarking 20 Scripted Trials (Including Failure Modes)

Run the full 20-trial benchmark harness:

```bash
python benchmarks/run_benchmark.py
```

Measured results (`raycast_sim` + `color_edge`):

- **Positive tasks passed:** `16 / 19` (`84.2%`)
- **Negative control rejected:** `1 / 1` (`"Find the purple sphere and stop 1m away"` → `target_not_found`)
- **Overall pass rate:** `17 / 20` (`85.0%`)
- **Mean / p95 inference latency:** `2.333 ms` / `5.702 ms`
- **Safety overrides:** `394` (`69 proximity_slow`, `307 proximity_stop`, `18 emergency_stop`)
- **Collisions:** **`0`** across **`2,138`** MCP tool calls

### Honest Failure Analysis

Rather than hiding failures, keeping hard hazard trials exposed two real robotics bottlenecks:

1. **Trial 16 (`safety_hazard`, orange cone):** `hazard_post_3` completely occluded the cone along the initial sightline; the agent swept 360° and cleanly reported `target_not_found` instead of hallucinating.
2. **Trials 17 & 19 (`clutter` / `edge_close`, red box):** Reactive steering hit a local-minimum deadlock behind `gray_pillar` with `proximity_stop` firing repeatedly (`160` and `184` overrides, `0` collisions) — clear motivation for adding a global A* / Nav2 costmap planner on top of the MCP safety gate.

---

## 5. SystemVerilog Streaming Sobel Accelerator & Verification

The hardware block (`rtl/src/`) implements a parameterized, ready/valid streaming image pipeline:

```text
s_data (8-bit gray) → streaming_fifo → line_buffer_3x3 → sobel_filter_3x3 → streaming_fifo → m_data (+ m_sof, m_eof)
```

- **`streaming_fifo.sv`:** FWFT synchronous FIFO with occupancy, almost-full/empty thresholds, immediate assertions for `iverilog`, and concurrent SVAs under `` `ifdef USE_SVA `` for Verilator/formal tools.
- **`line_buffer_3x3.sv`:** Dual line-buffer shift register producing `(IMG_W - 2) × (IMG_H - 2)` interior 3×3 windows with full stall preservation.
- **`sobel_filter_3x3.sv`:** 2-stage pipelined convolution engine supporting Sobel L1 (`mode=0`), Gaussian 3×3 blur (`mode=1`), and Laplacian sharpen (`mode=2`) plus optional threshold binarization.
- **`edge_accel_top.sv`:** Integrates all stages plus hardware cycle, active, stall, and pixel counters.

Run the complete self-checking simulation against the bit-exact Python golden model:

```bash
python rtl/scripts/run_verification.py
```

And open the real captured VCD trace in GTKWave:

```bash
gtkwave rtl/build/edge_accel.vcd rtl/waveforms/edge_accel.gtkw
```

### Real Bugs Caught by Self-Checking Verification

Two classic hardware bugs were caught and fixed during Wave 7 verification:

1. **Testbench NBA sampling race:** Driving `s_valid`/`s_data` and sampling `m_data` directly on `@(posedge clk)` caused delta-cycle races with `always_ff`. Switching to `negedge clk` driving with `#1`-settled pre-clock snapshots eliminated every race across all 4 tests.
2. **AXI-Stream idle vs. error flag:** Asserting `m_ready=1` on an empty FIFO during pipeline fill is completely legal under AXI-Stream ready/valid. Tightening `overflow_err`/`underflow_err` to fire only on impossible `wr_fire && full` / `rd_fire && empty` cleared every false alarm while preserving strict ready/valid blocking.

Final verified result (`iverilog 12.0 -g2012 -Wall` + `vvp`): **0 compile warnings**, **382/382 FIFO checks (0 mismatches)**, **3,600/3,600 accelerator pixels (0 mismatches, 100.00% pass rate)**, **1,029 cycles** for a `32×32 → 30×30` clean streaming frame (`0.8746 px/cyc` effective including fill/drain).

---

## 6. Hardware-in-the-Loop Bridge

Stream a live warehouse camera frame directly through `edge_accel_top.sv` using `vvp`:

```bash
python -m edgeagent.hil.rtl_sobel_bridge --mode 0 --thresh 60 --save rtl_edge_preview.png
```

## 7. Next Steps

- Swap `Gazebo` for **NVIDIA Isaac Sim** when running on an RTX workstation.
- Export `YOLOv8n` to TensorRT FP16 via `scripts/export_onnx_jetson.py` on **Jetson Orin**.
- Layer a **Nav2 / A*** global planner above `set_velocity` to clear Trial 17 & 19 pillar deadlocks.
- Synthesize `edge_accel_top.sv` with Yosys or Vivado for LUT/BRAM/Fmax numbers on real FPGA fabric.
