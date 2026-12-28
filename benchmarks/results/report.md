# EdgeAgent-Sim — 20-Trial Benchmark Report

- **Simulator backend:** `raycast_sim` (deterministic pure-Python raycast RGB + 360° LiDAR)
- **Perception backend:** `color_edge`
- **Positive trials passed:** `16/19` (`84.2%`)
- **Negative control rejected:** `1/1`
- **Overall pass rate:** `17/20` (`85.0%`)
- **Mean / p95 inference latency:** `2.333 ms` / `5.702 ms`
- **Mean / max stop distance error:** `0.2061` m / `0.9422` m
- **Total MCP safety overrides:** `394` (`{'proximity_slow': 69, 'emergency_stop': 18, 'proximity_stop': 307}`)
- **Total collisions:** `0`
- **Total MCP tool calls:** `2138`

![Benchmark Dashboard](benchmark_dashboard.svg)

![Warehouse Trajectories](warehouse_trajectories.svg)

## Per-Trial Results

| ID | Category | Prompt | Pass | Status | Dist (m) | Err (m) | Latency (ms) | Overrides | Collisions |
|---:|---|---|---:|---|---:|---:|---:|---:|---:|
| 1 | `clear_approach` | Find the red box and stop 1m away | YES | `goal_reached` | 1.146 | 0.146 | 2.12 | 26 | 0 |
| 2 | `clear_approach` | Find the blue pallet and stop 1.2m away | YES | `goal_reached` | 1.132 | 0.068 | 2.13 | 1 | 0 |
| 3 | `clear_approach` | Find the green crate and stop 0.9m away | YES | `goal_reached` | 1.047 | 0.147 | 3.34 | 1 | 0 |
| 4 | `clear_approach` | Find the yellow barrel and stop 1m away | YES | `goal_reached` | 1.147 | 0.147 | 2.91 | 1 | 0 |
| 5 | `clear_approach` | Find the orange cone and stop 0.8m away | YES | `goal_reached` | 0.932 | 0.133 | 2.46 | 1 | 0 |
| 6 | `clear_approach` | Find the red box and stop 0.8m away | YES | `goal_reached` | 0.945 | 0.145 | 3.91 | 1 | 0 |
| 7 | `search_turn` | Find the red box and stop 1m away | YES | `goal_reached` | 1.140 | 0.140 | 3.31 | 1 | 0 |
| 8 | `search_turn` | Find the blue pallet and stop 1m away | YES | `goal_reached` | 1.143 | 0.143 | 2.48 | 1 | 0 |
| 9 | `search_turn` | Find the green crate and stop 1.1m away | YES | `goal_reached` | 1.233 | 0.133 | 3.89 | 1 | 0 |
| 10 | `search_turn` | Find the yellow barrel and stop 1.1m away | YES | `goal_reached` | 1.212 | 0.112 | 2.62 | 8 | 0 |
| 11 | `search_turn` | Find the orange cone and stop 1m away | YES | `goal_reached` | 1.144 | 0.144 | 1.88 | 1 | 0 |
| 12 | `safety_hazard` | Find the red box and stop 1m away | YES | `goal_reached` | 1.009 | 0.009 | 2.18 | 1 | 0 |
| 13 | `safety_hazard` | Find the blue pallet and stop 0.9m away | YES | `goal_reached` | 0.766 | 0.134 | 1.45 | 1 | 0 |
| 14 | `safety_hazard` | Find the green crate and stop 1m away | YES | `goal_reached` | 0.868 | 0.132 | 1.52 | 1 | 0 |
| 15 | `safety_hazard` | Find the yellow barrel and stop 0.75m away | YES | `goal_reached` | 0.858 | 0.107 | 1.89 | 1 | 0 |
| 16 | `safety_hazard` | Find the orange cone and stop 0.7m away | NO | `target_not_found` | — | — | 1.30 | 1 | 0 |
| 17 | `clutter` | Find the red box and stop 1m away | NO | `max_steps_reached` | 1.788 | 0.788 | 1.51 | 160 | 0 |
| 18 | `clutter` | Find the blue pallet and stop 1m away | YES | `goal_reached` | 1.139 | 0.139 | 2.39 | 1 | 0 |
| 19 | `edge_close` | Find the red box and stop 55 cm away | NO | `max_steps_reached` | 1.492 | 0.942 | 1.98 | 184 | 0 |
| 20 | `negative_control` | Find the purple sphere and stop 1m away | YES | `target_not_found` | — | — | 1.40 | 1 | 0 |

> Executed end-to-end on Windows CPU using RaycastSimBackend + EdgeAgentToolExecutor + color_edge. Swap --detector yolov8n/smolvlm and --backend ros2 inside WSL2/Jetson for GPU VLM and live Gazebo physics metrics.
