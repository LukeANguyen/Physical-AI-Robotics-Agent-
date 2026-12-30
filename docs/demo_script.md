# 2-Minute Demo Video Recording Script — EdgeAgent-Sim

Use OBS Studio (1080p, 30 fps) with a split layout: terminal on the left, Gazebo / GTKWave / browser on the right.

## Pre-Recording Checklist

- [ ] Run `python -m unittest discover -s tests -v` once beforehand to confirm 22/22 green.
- [ ] Run `python rtl/scripts/run_verification.py` so `rtl/build/edge_accel.vcd` is ready.
- [ ] Open `gtkwave rtl/build/edge_accel.vcd rtl/waveforms/edge_accel.gtkw` zoomed around `675 ns – 935 ns`.
- [ ] (Optional WSL2) Have Gazebo warehouse world running via `ros2 launch edgeagent_bringup sim_warehouse.launch.py`.
- [ ] Open `benchmarks/results/warehouse_trajectories.svg` and `rtl/results/sobel_comparison.png` in a browser tab.

---

## Timed Shot List (2:00 total)

### `0:00 – 0:20` | Hook & Architecture
- **Show:** Repo `README.md` Mermaid diagram.
- **Say:** *"EdgeAgent-Sim connects a natural-language robotics agent—ROS 2, Gazebo, MCP tool-calling, and pluggable CNN/VLM perception—to a verified SystemVerilog streaming 3×3 Sobel accelerator. Everything runs both in WSL2 Gazebo and in a zero-install deterministic sim."*

### `0:20 – 0:55` | MCP Tool-Calling & Safety Guardrails
- **Run live:**
  ```bash
  python -c "import sys; sys.path.insert(0,'src'); from edgeagent.mcp_server import StdioMCPClient; c=StdioMCPClient('sim').__enter__(); print([t['name'] for t in c.list_tools()]); print(c.call_tool('get_lidar_scan')['structuredContent']['front_min_m']); print(c.call_tool('set_velocity', {'linear_mps': 1.5, 'angular_rps': 0.0})['structuredContent']['safety_overrides']); c.__exit__(None,None,None)"
  ```
- **Show (if WSL2 active):** Gazebo TurtleBot3 stopping short of `gray_pillar` when `safety_watchdog` intercepts `/cmd_vel_raw`.
- **Say:** *"Every robot action goes through JSON Schema and Pydantic validation plus our MCP SafetyGuard. Here a 1.5 m/s request is clamped to 0.20 m/s automatically, with proximity slowing and emergency stopping backed by 360-degree LiDAR."*

### `0:55 – 1:25` | 20-Trial Benchmark Results
- **Show:** `benchmarks/results/benchmark_dashboard.svg` then `warehouse_trajectories.svg`.
- **Say:** *"Across 20 scripted trials—clear approaches, 180-degree searches, clutter, occluded hazards, and a missing-object negative control—the agent completed 16 of 19 positive tasks, rejected the purple sphere control, logged 394 safety overrides, ran at 2.33 ms mean latency, and had zero collisions. You can also see two local-minimum deadlocks behind the central pillar motivating a global Nav2 planner."*

### `1:25 – 1:50` | SystemVerilog RTL Simulation & GTKWave
- **Run / show:** `python rtl/scripts/run_verification.py`, switch to **GTKWave** showing `clk`, `s_valid`, `s_ready`, `s_data`, `m_valid`, `m_ready`, `m_sof`, `m_data`, and flash `rtl/results/sobel_comparison.png`.
- **Say:** *"On the hardware side, the same warehouse camera frame streams through a parameterized SystemVerilog FIFO, 3×3 line buffer, and pipelined Sobel/Gaussian/Sharpen engine. Verified against a bit-exact Python golden model under randomized bubbles, backpressure, and mid-stream reset, it passes 3,600 of 3,600 pixels and 382 of 382 FIFO checks with zero mismatches and zero warnings in Icarus Verilog."*

### `1:50 – 2:00` | Close
- **Show:** GitHub repo URL + passing Actions CI badge.
- **Say:** *"Full code, reproducible WSL2/Jetson scripts, RTL testbenches, and verification reports are open-source at github.com/LukeANguyen/Physical-AI-Robotics-Agent-. Thanks for watching."*
