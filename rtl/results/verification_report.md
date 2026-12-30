# SystemVerilog Edge-AI Accelerator — Verification Report

- **Simulator:** `Icarus Verilog 12.0 (-g2012 -Wall)` (0 compile errors, 0 compile warnings)
- **Overall pipeline scoreboard:** `3600` pixels checked, **`0` mismatches** (`100.00%` pass rate)
- **Standalone FIFO TB:** `382` transactions checked, **`0` mismatches**, overflow & underflow guards verified
- **Mid-stream reset recovery:** `RESET_RECOVERY: PASS aborted_pixels=110 fifo_cleared=1`
- **Python NumPy cross-check:** sobel diff = `0`, threshold diff = `0`

## Per-Test Cycle & Throughput Metrics

| Test Case | Checked | Mismatches | Total Cycles | Stall Cycles | Throughput (px/cyc) | SOF/EOF | FIFO Err |
|---|---:|---:|---:|---:|---:|---:|---:|
| `warehouse_sobel_clean` | 900 | 0 | 1029 | 0 | 0.8746 | OK | 0 |
| `warehouse_thresh_stall` | 900 | 0 | 1522 | 528 | 0.5913 | OK | 0 |
| `gaussian_blur_stall` | 900 | 0 | 1716 | 722 | 0.5245 | OK | 0 |
| `sharpen_rand_stall` | 900 | 0 | 1614 | 622 | 0.5576 | OK | 0 |

## Real Simulator Outputs

![Warehouse Gray vs RTL Sobel Output](sobel_comparison.png)

![VCD Timing Waveform around first m_sof](waveform_preview.svg)

> Immediate assertions run natively in Icarus Verilog 12.0; concurrent SVA properties are guarded under `ifdef USE_SVA for Verilator (--assert) and commercial simulators.
