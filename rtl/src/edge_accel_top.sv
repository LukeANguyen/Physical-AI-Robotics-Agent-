// Top-level EdgeAgent-Sim streaming edge-AI hardware accelerator:
//   input streaming_fifo -> line_buffer_3x3 -> sobel_filter_3x3 -> output streaming_fifo
// Includes frame markers (m_sof/m_eof), sticky error flags, and hardware performance counters.
`timescale 1ns/1ps

module edge_accel_top #(
    parameter int DATA_W     = 8,
    parameter int IMG_W      = 32,
    parameter int IMG_H      = 32,
    parameter int FIFO_DEPTH = 16
) (
    input  logic              clk,
    input  logic              rst_n,

    // Filter configuration
    input  logic [1:0]        mode,
    input  logic              thresh_en,
    input  logic [DATA_W-1:0] thresh_val,

    // Input pixel stream (AXI-Stream-style ready/valid)
    input  logic              s_valid,
    output logic              s_ready,
    input  logic [DATA_W-1:0] s_data,

    // Output edge/filtered pixel stream
    output logic              m_valid,
    input  logic              m_ready,
    output logic [DATA_W-1:0] m_data,
    output logic              m_sof,
    output logic              m_eof,

    // Diagnostics & performance counters
    output logic [$clog2(FIFO_DEPTH+1)-1:0] in_fifo_occ,
    output logic [$clog2(FIFO_DEPTH+1)-1:0] out_fifo_occ,
    output logic              fifo_error,
    output logic [31:0]       perf_total_cycles,
    output logic [31:0]       perf_active_in_cycles,
    output logic [31:0]       perf_active_out_cycles,
    output logic [31:0]       perf_stall_cycles,
    output logic [31:0]       perf_input_pixels,
    output logic [31:0]       perf_output_pixels
);
    // Input FIFO -> Line Buffer
    logic              in_f_valid, in_f_ready;
    logic [DATA_W-1:0] in_f_data;
    logic              in_f_full, in_f_empty, in_f_af, in_f_ae;
    logic              in_f_ovf, in_f_udf;

    // Line Buffer -> Sobel
    logic              lb_valid, lb_ready;
    logic [DATA_W-1:0] w00, w01, w02, w10, w11, w12, w20, w21, w22;
    logic              lb_sof, lb_eof;

    // Sobel -> Output FIFO
    logic              sf_valid, sf_ready;
    logic [DATA_W-1:0] sf_pixel;
    logic              sf_sof, sf_eof;

    // Output FIFO packed with {eof, sof, pixel}
    logic [DATA_W+1:0] out_f_in, out_f_out;
    logic              out_f_full, out_f_empty, out_f_af, out_f_ae;
    logic              out_f_ovf, out_f_udf;

    assign out_f_in   = {sf_eof, sf_sof, sf_pixel};
    assign m_data     = out_f_out[DATA_W-1:0];
    assign m_sof      = out_f_out[DATA_W];
    assign m_eof      = out_f_out[DATA_W+1];
    assign fifo_error = in_f_ovf || in_f_udf || out_f_ovf || out_f_udf;

    streaming_fifo #(
        .DATA_W(DATA_W),
        .DEPTH (FIFO_DEPTH)
    ) u_in_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_valid      (s_valid),
        .s_ready      (s_ready),
        .s_data       (s_data),
        .m_valid      (in_f_valid),
        .m_ready      (in_f_ready),
        .m_data       (in_f_data),
        .full         (in_f_full),
        .empty        (in_f_empty),
        .almost_full  (in_f_af),
        .almost_empty (in_f_ae),
        .occupancy    (in_fifo_occ),
        .overflow_err (in_f_ovf),
        .underflow_err(in_f_udf)
    );

    line_buffer_3x3 #(
        .DATA_W(DATA_W),
        .IMG_W (IMG_W),
        .IMG_H (IMG_H)
    ) u_line_buf (
        .clk      (clk),
        .rst_n    (rst_n),
        .in_valid (in_f_valid),
        .in_ready (in_f_ready),
        .in_pixel (in_f_data),
        .out_valid(lb_valid),
        .out_ready(lb_ready),
        .p00(w00), .p01(w01), .p02(w02),
        .p10(w10), .p11(w11), .p12(w12),
        .p20(w20), .p21(w21), .p22(w22),
        .out_sof  (lb_sof),
        .out_eof  (lb_eof)
    );

    sobel_filter_3x3 #(
        .DATA_W(DATA_W)
    ) u_sobel (
        .clk       (clk),
        .rst_n     (rst_n),
        .mode      (mode),
        .thresh_en (thresh_en),
        .thresh_val(thresh_val),
        .in_valid  (lb_valid),
        .in_ready  (lb_ready),
        .p00(w00), .p01(w01), .p02(w02),
        .p10(w10), .p11(w11), .p12(w12),
        .p20(w20), .p21(w21), .p22(w22),
        .in_sof    (lb_sof),
        .in_eof    (lb_eof),
        .out_valid (sf_valid),
        .out_ready (sf_ready),
        .out_pixel (sf_pixel),
        .out_sof   (sf_sof),
        .out_eof   (sf_eof)
    );

    streaming_fifo #(
        .DATA_W(DATA_W + 2),
        .DEPTH (FIFO_DEPTH)
    ) u_out_fifo (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_valid      (sf_valid),
        .s_ready      (sf_ready),
        .s_data       (out_f_in),
        .m_valid      (m_valid),
        .m_ready      (m_ready),
        .m_data       (out_f_out),
        .full         (out_f_full),
        .empty        (out_f_empty),
        .almost_full  (out_f_af),
        .almost_empty (out_f_ae),
        .occupancy    (out_fifo_occ),
        .overflow_err (out_f_ovf),
        .underflow_err(out_f_udf)
    );

    // Performance counters
    logic frame_active;
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            frame_active           <= 1'b0;
            perf_total_cycles      <= 32'd0;
            perf_active_in_cycles  <= 32'd0;
            perf_active_out_cycles <= 32'd0;
            perf_stall_cycles      <= 32'd0;
            perf_input_pixels      <= 32'd0;
            perf_output_pixels     <= 32'd0;
        end else begin
            if (!frame_active && s_valid && s_ready) begin
                frame_active <= 1'b1;
            end
            if (frame_active || (s_valid && s_ready)) begin
                perf_total_cycles <= perf_total_cycles + 32'd1;
            end
            if (s_valid && s_ready) begin
                perf_active_in_cycles <= perf_active_in_cycles + 32'd1;
                perf_input_pixels     <= perf_input_pixels + 32'd1;
            end
            if (m_valid && m_ready) begin
                perf_active_out_cycles <= perf_active_out_cycles + 32'd1;
                perf_output_pixels     <= perf_output_pixels + 32'd1;
            end
            if (m_valid && !m_ready) begin
                perf_stall_cycles <= perf_stall_cycles + 32'd1;
            end
        end
    end
endmodule
