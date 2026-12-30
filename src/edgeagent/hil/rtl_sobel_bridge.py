"""Stream simulated or Gazebo RGB camera frames through edge_accel_top.sv via iverilog/vvp."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[3]
RTL_SCRIPTS_DIR = REPO_ROOT / "rtl" / "scripts"
RTL_SRC_DIR = REPO_ROOT / "rtl" / "src"

if str(RTL_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(RTL_SCRIPTS_DIR))

from golden_sobel import golden_convolve_3x3, read_hex, rgb_to_gray_rtl, write_hex  # noqa: E402


@dataclass(frozen=True)
class RTLFrameResult:
    input_gray: np.ndarray  # (size, size) uint8
    rtl_output: np.ndarray  # (size-2, size-2) uint8
    golden_output: np.ndarray  # (size-2, size-2) uint8
    golden_diff_count: int
    total_cycles: int
    throughput_px_per_cycle: float


_DRIVER_SV = """`timescale 1ns/1ps
module hil_driver;
    localparam int IMG_W = {img_w};
    localparam int IMG_H = {img_h};
    localparam int IN_PX = IMG_W * IMG_H;
    localparam int OUT_PX = (IMG_W - 2) * (IMG_H - 2);

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic rst_n, s_valid, s_ready, m_valid, m_ready, m_sof, m_eof, fifo_error;
    logic [7:0] s_data, m_data;
    logic [4:0] in_occ, out_occ;
    logic [31:0] total_cyc, active_in, active_out, stalls, in_cnt, out_cnt;

    edge_accel_top #(.DATA_W(8), .IMG_W(IMG_W), .IMG_H(IMG_H), .FIFO_DEPTH(16)) dut (
        .clk(clk), .rst_n(rst_n),
        .mode(2'd{mode}), .thresh_en(1'b{thresh_en}), .thresh_val(8'd{thresh_val}),
        .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
        .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data),
        .m_sof(m_sof), .m_eof(m_eof),
        .in_fifo_occ(in_occ), .out_fifo_occ(out_occ), .fifo_error(fifo_error),
        .perf_total_cycles(total_cyc), .perf_active_in_cycles(active_in),
        .perf_active_out_cycles(active_out), .perf_stall_cycles(stalls),
        .perf_input_pixels(in_cnt), .perf_output_pixels(out_cnt)
    );

    logic [7:0] stim [0:IN_PX-1];
    logic [7:0] cap  [0:OUT_PX-1];
    int tx = 0, rx = 0, cyc = 0, fd = 0, k = 0;
    logic in_fire, out_fire;
    logic [7:0] cap_byte;

    initial begin
        $readmemh("{in_hex}", stim);
        rst_n = 1'b0; s_valid = 1'b0; s_data = 8'd0; m_ready = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        while (rx < OUT_PX && cyc < (IN_PX * 4 + 200)) begin
            cyc = cyc + 1;
            @(negedge clk);
            s_valid = (tx < IN_PX);
            s_data  = (tx < IN_PX) ? stim[tx] : 8'd0;
            m_ready = 1'b1;
            #1;
            in_fire  = s_valid && s_ready;
            out_fire = m_valid && m_ready;
            cap_byte = m_data;
            @(posedge clk);
            #1;
            if (in_fire) tx = tx + 1;
            if (out_fire) begin
                cap[rx] = cap_byte;
                rx = rx + 1;
            end
        end

        fd = $fopen("{out_hex}", "w");
        for (k = 0; k < OUT_PX; k = k + 1) $fwrite(fd, "%02x\\n", cap[k]);
        $fclose(fd);
        $display("HIL_DONE rx=%0d total_cycles=%0d fifo_error=%0d", rx, total_cyc, fifo_error);
        $finish;
    end
endmodule
"""


class RTLSobelBridge:
    """Runs real iverilog/vvp inference through edge_accel_top.sv for a camera frame."""

    def __init__(self, img_size: int = 32) -> None:
        if shutil.which("iverilog") is None or shutil.which("vvp") is None:
            raise RuntimeError("RTLSobelBridge requires iverilog and vvp on PATH.")
        self.img_size = img_size

    def process_rgb(
        self,
        rgb: np.ndarray,
        mode: int = 0,
        thresh_en: bool = False,
        thresh_val: int = 60,
    ) -> RTLFrameResult:
        pil = Image.fromarray(rgb, mode="RGB").resize((self.img_size, self.img_size), Image.Resampling.BILINEAR)
        gray = rgb_to_gray_rtl(np.asarray(pil, dtype=np.uint8))
        golden = golden_convolve_3x3(gray, mode=mode, thresh_en=thresh_en, thresh_val=thresh_val)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            in_hex = tmp_dir / "in.hex"
            out_hex = tmp_dir / "out.hex"
            drv_sv = tmp_dir / "hil_driver.sv"
            vvp_out = tmp_dir / "hil_driver.vvp"
            write_hex(gray, in_hex)

            sv_text = _DRIVER_SV.format(
                img_w=self.img_size,
                img_h=self.img_size,
                mode=mode,
                thresh_en=1 if thresh_en else 0,
                thresh_val=thresh_val,
                in_hex=in_hex.as_posix(),
                out_hex=out_hex.as_posix(),
            )
            drv_sv.write_text(sv_text, encoding="utf-8")

            rtl_srcs = [
                str(RTL_SRC_DIR / "streaming_fifo.sv"),
                str(RTL_SRC_DIR / "line_buffer_3x3.sv"),
                str(RTL_SRC_DIR / "sobel_filter_3x3.sv"),
                str(RTL_SRC_DIR / "edge_accel_top.sv"),
            ]
            subprocess.run(
                ["iverilog", "-g2012", "-o", str(vvp_out), *rtl_srcs, str(drv_sv)],
                check=True,
                capture_output=True,
                text=True,
            )
            proc = subprocess.run(["vvp", str(vvp_out)], check=True, capture_output=True, text=True)
            match = re.search(r"HIL_DONE rx=(\d+) total_cycles=(\d+) fifo_error=(\d+)", proc.stdout)
            if not match:
                raise RuntimeError(f"Unexpected vvp output: {proc.stdout}")
            rx_count = int(match.group(1))
            total_cycles = int(match.group(2))
            fifo_err = int(match.group(3))
            if fifo_err != 0:
                raise RuntimeError("Hardware FIFO error flag asserted during HIL run")

            rtl_out = read_hex(out_hex, (self.img_size - 2, self.img_size - 2))
            diff_count = int(np.count_nonzero(rtl_out != golden))
            tput = round(rx_count / max(1, total_cycles), 4)
            return RTLFrameResult(
                input_gray=gray,
                rtl_output=rtl_out,
                golden_output=golden,
                golden_diff_count=diff_count,
                total_cycles=total_cycles,
                throughput_px_per_cycle=tput,
            )


def main() -> None:
    parser = argparse.ArgumentParser(description="Run a simulated camera frame through the RTL Sobel accelerator")
    parser.add_argument("--mode", type=int, choices=[0, 1, 2], default=0, help="0=Sobel, 1=Gaussian, 2=Sharpen")
    parser.add_argument("--thresh", type=int, default=None, help="Optional binary edge threshold (0..255)")
    parser.add_argument("--save", default=None, help="Optional PNG path to save the RTL output map")
    args = parser.parse_args()

    from edgeagent.sim import Pose2D, RaycastSimBackend

    sim = RaycastSimBackend(initial_pose=Pose2D(-1.2, 0.2, 0.12))
    frame = sim.get_camera_frame()
    bridge = RTLSobelBridge(img_size=32)
    res = bridge.process_rgb(
        frame.rgb,
        mode=args.mode,
        thresh_en=(args.thresh is not None),
        thresh_val=(args.thresh if args.thresh is not None else 60),
    )
    print(
        f"HIL RTL run complete: shape={res.rtl_output.shape} cycles={res.total_cycles} "
        f"throughput={res.throughput_px_per_cycle:.4f} px/cyc golden_diff={res.golden_diff_count}"
    )
    if args.save:
        out_path = Path(args.save)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(res.rtl_output, mode="L").resize((240, 240), Image.Resampling.NEAREST).save(out_path)
        print(f"Saved RTL preview to {out_path}")


if __name__ == "__main__":
    main()
