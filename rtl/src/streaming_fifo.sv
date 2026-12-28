// Parameterized synchronous show-ahead (FWFT) streaming FIFO with assertions.
// Compatible with Icarus Verilog (-g2012), Verilator (--assert -DUSE_SVA), and synthesis tools.
`timescale 1ns/1ps

module streaming_fifo #(
    parameter int DATA_W             = 8,
    parameter int DEPTH              = 16,
    parameter int ALMOST_FULL_THRESH = DEPTH - 2,
    parameter int ALMOST_EMPTY_THRESH = 2
) (
    input  logic                          clk,
    input  logic                          rst_n,

    // Write stream interface
    input  logic                          s_valid,
    output logic                          s_ready,
    input  logic [DATA_W-1:0]             s_data,

    // Read stream interface (FWFT: m_data reflects head entry whenever m_valid=1)
    output logic                          m_valid,
    input  logic                          m_ready,
    output logic [DATA_W-1:0]             m_data,

    // Status & diagnostics
    output logic                          full,
    output logic                          empty,
    output logic                          almost_full,
    output logic                          almost_empty,
    output logic [$clog2(DEPTH+1)-1:0]    occupancy,
    output logic                          overflow_err,
    output logic                          underflow_err
);
    localparam int ADDR_W = (DEPTH <= 1) ? 1 : $clog2(DEPTH);

    logic [DATA_W-1:0] mem [0:DEPTH-1];
    logic [ADDR_W-1:0] wr_ptr;
    logic [ADDR_W-1:0] rd_ptr;
    logic [$clog2(DEPTH+1)-1:0] count;

    logic wr_fire;
    logic rd_fire;

    assign full         = (count == DEPTH[$clog2(DEPTH+1)-1:0]);
    assign empty        = (count == '0);
    assign almost_full  = (count >= ALMOST_FULL_THRESH[$clog2(DEPTH+1)-1:0]);
    assign almost_empty = (count <= ALMOST_EMPTY_THRESH[$clog2(DEPTH+1)-1:0]);
    assign occupancy    = count;

    assign s_ready = !full;
    assign m_valid = !empty;
    assign m_data  = mem[rd_ptr];

    assign wr_fire = s_valid && s_ready;
    assign rd_fire = m_valid && m_ready;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr        <= '0;
            rd_ptr        <= '0;
            count         <= '0;
            overflow_err  <= 1'b0;
            underflow_err <= 1'b0;
        end else begin
            if (wr_fire) begin
                mem[wr_ptr] <= s_data;
                if (wr_ptr == (DEPTH - 1)) begin
                    wr_ptr <= '0;
                end else begin
                    wr_ptr <= wr_ptr + 1'b1;
                end
            end

            if (rd_fire) begin
                if (rd_ptr == (DEPTH - 1)) begin
                    rd_ptr <= '0;
                end else begin
                    rd_ptr <= rd_ptr + 1'b1;
                end
            end

            case ({wr_fire, rd_fire})
                2'b10:   count <= count + 1'b1;
                2'b01:   count <= count - 1'b1;
                default: count <= count;
            endcase

            // Sticky diagnostic flags if downstream violates ready/valid protocol externally
            if (s_valid && full && !rd_fire) begin
                overflow_err <= 1'b1;
            end
            if (m_ready && empty && !wr_fire) begin
                underflow_err <= 1'b1;
            end
        end
    end

`ifndef SYNTHESIS
    // Immediate assertions supported natively by Icarus Verilog 12.0 (-g2012)
    always @(posedge clk) begin
        if (rst_n) begin
            assert (count <= DEPTH[$clog2(DEPTH+1)-1:0])
                else $error("streaming_fifo: occupancy (%0d) exceeded DEPTH (%0d)", count, DEPTH);
            assert (s_ready == (count < DEPTH[$clog2(DEPTH+1)-1:0]))
                else $error("streaming_fifo: s_ready mismatch with occupancy");
            assert (m_valid == (count > 0))
                else $error("streaming_fifo: m_valid mismatch with occupancy");
        end
    end
`endif

`ifdef USE_SVA
    // Concurrent SystemVerilog Assertions for Verilator (--assert) / commercial formal & sim tools
    property p_count_bounds;
        @(posedge clk) disable iff (!rst_n)
            (count <= DEPTH[$clog2(DEPTH+1)-1:0]);
    endproperty
    assert property (p_count_bounds);

    property p_full_blocks_write;
        @(posedge clk) disable iff (!rst_n)
            full |-> !s_ready;
    endproperty
    assert property (p_full_blocks_write);

    property p_empty_blocks_read;
        @(posedge clk) disable iff (!rst_n)
            empty |-> !m_valid;
    endproperty
    assert property (p_empty_blocks_read);

    property p_stable_data_under_stall;
        @(posedge clk) disable iff (!rst_n)
            (m_valid && !m_ready) |=> (m_valid && $stable(m_data));
    endproperty
    assert property (p_stable_data_under_stall);

    property p_no_count_wrap_on_write;
        @(posedge clk) disable iff (!rst_n)
            (wr_fire && !rd_fire) |=> (count == ($past(count) + 1'b1));
    endproperty
    assert property (p_no_count_wrap_on_write);
`endif
endmodule
