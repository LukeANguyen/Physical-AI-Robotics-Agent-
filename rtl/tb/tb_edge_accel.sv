// Self-checking full-pipeline testbench for edge_accel_top.sv.
// Compares every RTL output pixel against Python golden reference hex files across:
//   1. Warehouse camera frame -> Sobel L1 edge magnitude (clean streaming)
//   2. Warehouse camera frame -> Sobel + threshold=60 (random bubbles + backpressure)
//   3. Checkerboard/ramp frame -> Gaussian 3x3 blur (random bubbles + heavy backpressure)
//   4. Mid-stream reset recovery + Random texture -> Laplacian sharpen (random stalls)
`timescale 1ns/1ps

module tb_edge_accel;
    localparam int DATA_W     = 8;
    localparam int IMG_W      = 32;
    localparam int IMG_H      = 32;
    localparam int FIFO_DEPTH = 16;
    localparam int IN_PIXELS  = IMG_W * IMG_H;
    localparam int OUT_PIXELS = (IMG_W - 2) * (IMG_H - 2);

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic                         rst_n;
    logic [1:0]                   mode;
    logic                         thresh_en;
    logic [DATA_W-1:0]            thresh_val;
    logic                         s_valid;
    logic                         s_ready;
    logic [DATA_W-1:0]            s_data;
    logic                         m_valid;
    logic                         m_ready;
    logic [DATA_W-1:0]            m_data;
    logic                         m_sof;
    logic                         m_eof;
    logic [$clog2(FIFO_DEPTH+1)-1:0] in_fifo_occ;
    logic [$clog2(FIFO_DEPTH+1)-1:0] out_fifo_occ;
    logic                         fifo_error;
    logic [31:0]                  perf_total_cycles;
    logic [31:0]                  perf_active_in_cycles;
    logic [31:0]                  perf_active_out_cycles;
    logic [31:0]                  perf_stall_cycles;
    logic [31:0]                  perf_input_pixels;
    logic [31:0]                  perf_output_pixels;

    edge_accel_top #(
        .DATA_W    (DATA_W),
        .IMG_W     (IMG_W),
        .IMG_H     (IMG_H),
        .FIFO_DEPTH(FIFO_DEPTH)
    ) dut (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .mode                  (mode),
        .thresh_en             (thresh_en),
        .thresh_val            (thresh_val),
        .s_valid               (s_valid),
        .s_ready               (s_ready),
        .s_data                (s_data),
        .m_valid               (m_valid),
        .m_ready               (m_ready),
        .m_data                (m_data),
        .m_sof                 (m_sof),
        .m_eof                 (m_eof),
        .in_fifo_occ           (in_fifo_occ),
        .out_fifo_occ          (out_fifo_occ),
        .fifo_error            (fifo_error),
        .perf_total_cycles     (perf_total_cycles),
        .perf_active_in_cycles (perf_active_in_cycles),
        .perf_active_out_cycles(perf_active_out_cycles),
        .perf_stall_cycles     (perf_stall_cycles),
        .perf_input_pixels     (perf_input_pixels),
        .perf_output_pixels    (perf_output_pixels)
    );

    logic [7:0] stim_mem [0:IN_PIXELS-1];
    logic [7:0] exp_mem  [0:OUT_PIXELS-1];
    logic [7:0] cap_mem  [0:OUT_PIXELS-1];

    int total_checked    = 0;
    int total_mismatches = 0;
    int rng_seed         = 32'hCAFE_BABE;

    task automatic apply_reset();
        rst_n      = 1'b0;
        s_valid    = 1'b0;
        s_data     = 8'd0;
        m_ready    = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);
    endtask

    task automatic run_frame_test(
        input [255:0] test_name,
        input [1:0]   cfg_mode,
        input logic   cfg_thresh_en,
        input [7:0]   cfg_thresh_val,
        input int     in_pct,
        input int     out_pct,
        input logic   dump_out,
        input int     dump_id
    );
        int tx_idx;
        int rx_idx;
        int guard_cycles;
        int local_err;
        int sof_ok;
        int eof_ok;
        int r_in;
        int r_out;
        int fd;
        int k;
        logic in_fire;
        logic out_fire;
        logic [7:0] cap_byte;
        logic cap_sof;
        logic cap_eof;

        apply_reset();
        mode       = cfg_mode;
        thresh_en  = cfg_thresh_en;
        thresh_val = cfg_thresh_val;

        tx_idx       = 0;
        rx_idx       = 0;
        guard_cycles = 0;
        local_err    = 0;
        sof_ok       = 1;
        eof_ok       = 1;

        while (rx_idx < OUT_PIXELS && guard_cycles < 20000) begin
            guard_cycles = guard_cycles + 1;

            // Drive stimulus on negedge clk so DUT sees settled inputs before posedge clk
            @(negedge clk);
            if (in_pct >= 100) begin
                s_valid = (tx_idx < IN_PIXELS);
            end else begin
                r_in = $random(rng_seed) % 100;
                if (r_in < 0) r_in = -r_in;
                s_valid = (tx_idx < IN_PIXELS) && (r_in < in_pct);
            end
            s_data = (tx_idx < IN_PIXELS) ? stim_mem[tx_idx] : 8'd0;

            if (out_pct >= 100) begin
                m_ready = 1'b1;
            end else begin
                r_out = $random(rng_seed) % 100;
                if (r_out < 0) r_out = -r_out;
                m_ready = (r_out < out_pct);
            end

            // Let combinational ready/valid/FWFT data settle, then snapshot pre-clock handshake
            #1;
            in_fire  = s_valid && s_ready;
            out_fire = m_valid && m_ready;
            cap_byte = m_data;
            cap_sof  = m_sof;
            cap_eof  = m_eof;

            @(posedge clk);
            #1; // Wait for all DUT NBA updates (including perf counters) before next cycle

            if (in_fire) begin
                tx_idx = tx_idx + 1;
            end
            if (out_fire) begin
                cap_mem[rx_idx] = cap_byte;
                if (rx_idx == 0 && !cap_sof) sof_ok = 0;
                if (rx_idx != 0 &&  cap_sof) sof_ok = 0;
                if (rx_idx == (OUT_PIXELS - 1) && !cap_eof) eof_ok = 0;
                if (rx_idx != (OUT_PIXELS - 1) &&  cap_eof) eof_ok = 0;
                if (cap_byte !== exp_mem[rx_idx]) begin
                    if (local_err < 10) begin
                        $display("  MISMATCH [%0s] px=%0d got=%02h exp=%02h",
                                 test_name, rx_idx, cap_byte, exp_mem[rx_idx]);
                    end
                    local_err = local_err + 1;
                end
                rx_idx = rx_idx + 1;
            end
        end

        @(negedge clk);
        s_valid = 1'b0;
        m_ready = 1'b0;

        if (rx_idx != OUT_PIXELS) begin
            $display("  TIMEOUT [%0s] rx_idx=%0d expected=%0d", test_name, rx_idx, OUT_PIXELS);
            local_err = local_err + (OUT_PIXELS - rx_idx);
        end

        total_checked    = total_checked + rx_idx;
        total_mismatches = total_mismatches + local_err;

        $display(
            "TEST name=%0s checked=%0d mismatches=%0d total_cycles=%0d active_in=%0d active_out=%0d stall_cycles=%0d sof_ok=%0d eof_ok=%0d fifo_err=%0d",
            test_name, rx_idx, local_err, perf_total_cycles,
            perf_active_in_cycles, perf_active_out_cycles,
            perf_stall_cycles, sof_ok, eof_ok, fifo_error
        );

        if (!sof_ok || !eof_ok || fifo_error) begin
            total_mismatches = total_mismatches + 1;
        end

        if (dump_out) begin
            if (dump_id == 0) fd = $fopen("build/rtl_out_warehouse_sobel.hex", "w");
            else              fd = $fopen("build/rtl_out_warehouse_thresh.hex", "w");
            for (k = 0; k < OUT_PIXELS; k = k + 1) begin
                $fwrite(fd, "%02x\n", cap_mem[k]);
            end
            $fclose(fd);
        end
    endtask

    // Mid-stream abort/reset recovery sanity check
    task automatic test_midstream_reset();
        int k;
        apply_reset();
        mode      = 2'd0;
        thresh_en = 1'b0;
        m_ready   = 1'b1;
        for (k = 0; k < 110; k = k + 1) begin
            s_valid = 1'b1;
            s_data  = k[7:0];
            @(posedge clk);
        end
        rst_n   = 1'b0;
        s_valid = 1'b0;
        repeat (3) @(posedge clk);
        #1;
        if (m_valid || in_fifo_occ !== 0 || out_fifo_occ !== 0 || fifo_error) begin
            $display("RESET_RECOVERY: FAIL");
            total_mismatches = total_mismatches + 1;
        end else begin
            $display("RESET_RECOVERY: PASS aborted_pixels=110 fifo_cleared=1");
        end
        rst_n = 1'b1;
        @(posedge clk);
    endtask

    initial begin
        $dumpfile("build/edge_accel.vcd");
        $dumpvars(0, tb_edge_accel);

        // Test 1: Real warehouse frame, Sobel L1, full speed (no bubbles, no backpressure)
        $readmemh("tb/stimulus_warehouse.hex", stim_mem);
        $readmemh("tb/expected_sobel.hex",     exp_mem);
        run_frame_test("warehouse_sobel_clean", 2'd0, 1'b0, 8'd0, 100, 100, 1'b1, 0);

        // Test 2: Real warehouse frame, Sobel + threshold=60, random bubbles + backpressure
        $readmemh("tb/stimulus_warehouse.hex", stim_mem);
        $readmemh("tb/expected_thresh.hex",    exp_mem);
        run_frame_test("warehouse_thresh_stall", 2'd0, 1'b1, 8'd60, 72, 65, 1'b1, 1);

        // Test 3: Checkerboard/ramp, Gaussian 3x3 blur, random bubbles + heavy backpressure
        $readmemh("tb/stimulus_gauss.hex",    stim_mem);
        $readmemh("tb/expected_gauss.hex",    exp_mem);
        run_frame_test("gaussian_blur_stall", 2'd1, 1'b0, 8'd0, 75, 55, 1'b0, 0);

        // Test 4: Mid-stream reset abort recovery + Random texture Laplacian sharpen
        test_midstream_reset();
        $readmemh("tb/stimulus_rand.hex",    stim_mem);
        $readmemh("tb/expected_sharp.hex",   exp_mem);
        run_frame_test("sharpen_rand_stall", 2'd2, 1'b0, 8'd0, 70, 60, 1'b0, 0);

        if (total_mismatches == 0) begin
            $display("SUMMARY total_checked=%0d total_mismatches=0 pass_rate_pct=100.00 STATUS=PASS", total_checked);
            $finish;
        end else begin
            $display("SUMMARY total_checked=%0d total_mismatches=%0d STATUS=FAIL", total_checked, total_mismatches);
            $fatal(1, "edge_accel_top verification failed");
        end
    end
endmodule
