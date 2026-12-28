// Parameterized streaming 3x3 sliding-window line buffer with ready/valid backpressure.
// Produces one valid interior 3x3 window for every center pixel (IMG_W-2) x (IMG_H-2) per frame.
`timescale 1ns/1ps

module line_buffer_3x3 #(
    parameter int DATA_W = 8,
    parameter int IMG_W  = 32,
    parameter int IMG_H  = 32
) (
    input  logic              clk,
    input  logic              rst_n,

    // Raster-order pixel stream input
    input  logic              in_valid,
    output logic              in_ready,
    input  logic [DATA_W-1:0] in_pixel,

    // 3x3 window stream output (valid interior neighborhoods only)
    output logic              out_valid,
    input  logic              out_ready,
    output logic [DATA_W-1:0] p00,
    output logic [DATA_W-1:0] p01,
    output logic [DATA_W-1:0] p02,
    output logic [DATA_W-1:0] p10,
    output logic [DATA_W-1:0] p11,
    output logic [DATA_W-1:0] p12,
    output logic [DATA_W-1:0] p20,
    output logic [DATA_W-1:0] p21,
    output logic [DATA_W-1:0] p22,
    output logic              out_sof,
    output logic              out_eof
);
    localparam int COL_W = (IMG_W <= 1) ? 1 : $clog2(IMG_W);
    localparam int ROW_W = (IMG_H <= 1) ? 1 : $clog2(IMG_H);

    // Two full-row memories: line0 = 1 row ago, line1 = 2 rows ago
    logic [DATA_W-1:0] line0 [0:IMG_W-1];
    logic [DATA_W-1:0] line1 [0:IMG_W-1];

    // Rolling 2-tap horizontal shift registers per row
    logic [DATA_W-1:0] r0_1, r0_2;
    logic [DATA_W-1:0] r1_1, r1_2;
    logic [DATA_W-1:0] r2_1, r2_2;

    logic [COL_W-1:0] col;
    logic [ROW_W-1:0] row;

    logic advance;
    integer idx;

    assign in_ready = !out_valid || out_ready;
    assign advance  = in_valid && in_ready;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            col       <= '0;
            row       <= '0;
            r0_1      <= '0;
            r0_2      <= '0;
            r1_1      <= '0;
            r1_2      <= '0;
            r2_1      <= '0;
            r2_2      <= '0;
            out_valid <= 1'b0;
            out_sof   <= 1'b0;
            out_eof   <= 1'b0;
            p00       <= '0;
            p01       <= '0;
            p02       <= '0;
            p10       <= '0;
            p11       <= '0;
            p12       <= '0;
            p20       <= '0;
            p21       <= '0;
            p22       <= '0;
            for (idx = 0; idx < IMG_W; idx = idx + 1) begin
                line0[idx] <= '0;
                line1[idx] <= '0;
            end
        end else if (advance) begin
            // Capture completed 3x3 neighborhood ending at current (row, col)
            p00 <= r0_1;
            p01 <= r0_2;
            p02 <= line1[col];
            p10 <= r1_1;
            p11 <= r1_2;
            p12 <= line0[col];
            p20 <= r2_1;
            p21 <= r2_2;
            p22 <= in_pixel;

            // Advance horizontal shift taps
            r0_1 <= r0_2;
            r0_2 <= line1[col];
            r1_1 <= r1_2;
            r1_2 <= line0[col];
            r2_1 <= r2_2;
            r2_2 <= in_pixel;

            // Update line buffers (non-blocking preserves prior row reads above)
            line1[col] <= line0[col];
            line0[col] <= in_pixel;

            // Interior window is valid once at least 3 rows and 3 cols have arrived
            out_valid <= (row >= 2) && (col >= 2);
            out_sof   <= (row == 2) && (col == 2);
            out_eof   <= (row == (IMG_H - 1)) && (col == (IMG_W - 1));

            if (col == (IMG_W - 1)) begin
                col <= '0;
                if (row == (IMG_H - 1)) begin
                    row <= '0;
                end else begin
                    row <= row + 1'b1;
                end
            end else begin
                col <= col + 1'b1;
            end
        end else if (out_valid && out_ready) begin
            out_valid <= 1'b0;
            out_sof   <= 1'b0;
            out_eof   <= 1'b0;
        end
    end

`ifdef USE_SVA
    property p_window_stable_under_stall;
        @(posedge clk) disable iff (!rst_n)
            (out_valid && !out_ready) |=> (out_valid && $stable(p11) && $stable(p22));
    endproperty
    assert property (p_window_stable_under_stall);
`endif
endmodule
