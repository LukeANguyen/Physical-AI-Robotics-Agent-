// Pipelined 2-stage 3x3 convolution engine supporting:
//   mode == 2'd0 : Sobel L1 edge gradient |Gx| + |Gy| (clamped to 0..255)
//   mode == 2'd1 : Gaussian 3x3 blur ([1 2 1; 2 4 2; 1 2 1] >> 4)
//   mode == 2'd2 : Laplacian 3x3 sharpen (5*c - n - s - e - w, clamped 0..255)
// Optional threshold binarization maps pixels >= thresh_val to 255, else 0.
`timescale 1ns/1ps

module sobel_filter_3x3 #(
    parameter int DATA_W = 8
) (
    input  logic              clk,
    input  logic              rst_n,

    // Control configuration
    input  logic [1:0]        mode,
    input  logic              thresh_en,
    input  logic [DATA_W-1:0] thresh_val,

    // Window input stream
    input  logic              in_valid,
    output logic              in_ready,
    input  logic [DATA_W-1:0] p00,
    input  logic [DATA_W-1:0] p01,
    input  logic [DATA_W-1:0] p02,
    input  logic [DATA_W-1:0] p10,
    input  logic [DATA_W-1:0] p11,
    input  logic [DATA_W-1:0] p12,
    input  logic [DATA_W-1:0] p20,
    input  logic [DATA_W-1:0] p21,
    input  logic [DATA_W-1:0] p22,
    input  logic              in_sof,
    input  logic              in_eof,

    // Filtered pixel output stream
    output logic              out_valid,
    input  logic              out_ready,
    output logic [DATA_W-1:0] out_pixel,
    output logic              out_sof,
    output logic              out_eof
);
    // Stage 1 registers (mac/gradient intermediate sums)
    logic               s1_valid;
    logic               s1_sof, s1_eof;
    logic [1:0]         s1_mode;
    logic               s1_thresh_en;
    logic [DATA_W-1:0]  s1_thresh_val;
    logic signed [11:0] s1_gx;
    logic signed [11:0] s1_gy;
    logic [11:0]        s1_gauss;
    logic signed [12:0] s1_sharp;

    // Stage 2 registers (output pixel + frame markers)
    logic               s2_valid;
    logic               s2_sof, s2_eof;
    logic [DATA_W-1:0]  s2_pixel;

    logic s2_ready;

    assign s2_ready  = !s2_valid || out_ready;
    assign in_ready  = !s1_valid || s2_ready;
    assign out_valid = s2_valid;
    assign out_pixel = s2_pixel;
    assign out_sof   = s2_sof;
    assign out_eof   = s2_eof;

    // Zero-extend inputs cleanly into signed/unsigned arithmetic lanes
    logic signed [11:0] z00, z01, z02, z10, z11, z12, z20, z21, z22;
    assign z00 = $signed({4'b0, p00});
    assign z01 = $signed({4'b0, p01});
    assign z02 = $signed({4'b0, p02});
    assign z10 = $signed({4'b0, p10});
    assign z11 = $signed({4'b0, p11});
    assign z12 = $signed({4'b0, p12});
    assign z20 = $signed({4'b0, p20});
    assign z21 = $signed({4'b0, p21});
    assign z22 = $signed({4'b0, p22});

    // Stage 1: Kernel MACs
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            s1_valid      <= 1'b0;
            s1_sof        <= 1'b0;
            s1_eof        <= 1'b0;
            s1_mode       <= 2'd0;
            s1_thresh_en  <= 1'b0;
            s1_thresh_val <= '0;
            s1_gx         <= '0;
            s1_gy         <= '0;
            s1_gauss      <= '0;
            s1_sharp      <= '0;
        end else if (in_ready) begin
            s1_valid <= in_valid;
            if (in_valid) begin
                s1_sof        <= in_sof;
                s1_eof        <= in_eof;
                s1_mode       <= mode;
                s1_thresh_en  <= thresh_en;
                s1_thresh_val <= thresh_val;

                s1_gx    <= -z00 + z02 - (z10 <<< 1) + (z12 <<< 1) - z20 + z22;
                s1_gy    <= -z00 - (z01 <<< 1) - z02 + z20 + (z21 <<< 1) + z22;
                s1_gauss <= {4'b0, p00} + ({3'b0, p01, 1'b0}) + {4'b0, p02}
                          + ({3'b0, p10, 1'b0}) + ({2'b0, p11, 2'b0}) + ({3'b0, p12, 1'b0})
                          + {4'b0, p20} + ({3'b0, p21, 1'b0}) + {4'b0, p22};
                s1_sharp <= ($signed({1'b0, z11}) * 13'sd5)
                          - $signed({1'b0, z01}) - $signed({1'b0, z10})
                          - $signed({1'b0, z12}) - $signed({1'b0, z21});
            end
        end
    end

    // Combinational Stage 2 math: abs, L1 sum, saturation, optional threshold
    logic [11:0]       abs_gx, abs_gy;
    logic [12:0]       sobel_sum;
    logic [DATA_W-1:0] sobel_byte;
    logic [DATA_W-1:0] gauss_byte;
    logic [DATA_W-1:0] sharp_byte;
    logic [DATA_W-1:0] raw_result;
    logic [DATA_W-1:0] final_result;

    assign abs_gx     = s1_gx[11] ? (~s1_gx + 12'd1) : s1_gx;
    assign abs_gy     = s1_gy[11] ? (~s1_gy + 12'd1) : s1_gy;
    assign sobel_sum  = {1'b0, abs_gx} + {1'b0, abs_gy};
    assign sobel_byte = (sobel_sum > 13'd255) ? 8'd255 : sobel_sum[7:0];
    assign gauss_byte = s1_gauss[11:4];
    assign sharp_byte = (s1_sharp < 13'sd0) ? 8'd0 :
                        ((s1_sharp > 13'sd255) ? 8'd255 : s1_sharp[7:0]);

    always_comb begin
        case (s1_mode)
            2'd0:    raw_result = sobel_byte;
            2'd1:    raw_result = gauss_byte;
            2'd2:    raw_result = sharp_byte;
            default: raw_result = sobel_byte;
        endcase

        if (s1_thresh_en) begin
            final_result = (raw_result >= s1_thresh_val) ? 8'd255 : 8'd0;
        end else begin
            final_result = raw_result;
        end
    end

    // Stage 2: Output register
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            s2_valid <= 1'b0;
            s2_sof   <= 1'b0;
            s2_eof   <= 1'b0;
            s2_pixel <= '0;
        end else if (s2_ready) begin
            s2_valid <= s1_valid;
            if (s1_valid) begin
                s2_sof   <= s1_sof;
                s2_eof   <= s1_eof;
                s2_pixel <= final_result;
            end
        end
    end

`ifdef USE_SVA
    property p_sobel_stable_under_stall;
        @(posedge clk) disable iff (!rst_n)
            (out_valid && !out_ready) |=> (out_valid && $stable(out_pixel));
    endproperty
    assert property (p_sobel_stable_under_stall);
`endif
endmodule
