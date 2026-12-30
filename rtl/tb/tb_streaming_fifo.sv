// Self-checking testbench for parameterized streaming_fifo.sv
// Covers reset, fill-to-full, overflow/underflow guard flags, simultaneous R/W, and 500-cycle random stress.
`timescale 1ns/1ps

module tb_streaming_fifo;
    localparam int DATA_W = 8;
    localparam int DEPTH  = 8;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic                       rst_n;
    logic                       s_valid;
    logic                       s_ready;
    logic [DATA_W-1:0]          s_data;
    logic                       m_valid;
    logic                       m_ready;
    logic [DATA_W-1:0]          m_data;
    logic                       full;
    logic                       empty;
    logic                       almost_full;
    logic                       almost_empty;
    logic [$clog2(DEPTH+1)-1:0] occupancy;
    logic                       overflow_err;
    logic                       underflow_err;

    streaming_fifo #(
        .DATA_W(DATA_W),
        .DEPTH (DEPTH)
    ) dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_valid      (s_valid),
        .s_ready      (s_ready),
        .s_data       (s_data),
        .m_valid      (m_valid),
        .m_ready      (m_ready),
        .m_data       (m_data),
        .full         (full),
        .empty        (empty),
        .almost_full  (almost_full),
        .almost_empty (almost_empty),
        .occupancy    (occupancy),
        .overflow_err (overflow_err),
        .underflow_err(underflow_err)
    );

    // Reference behavioral queue
    logic [DATA_W-1:0] ref_q [0:1023];
    int ref_head = 0;
    int ref_tail = 0;
    int ref_cnt  = 0;
    int checked  = 0;
    int mismatches = 0;
    int seed = 32'h1357_2468;

    task automatic step_reset();
        rst_n   = 1'b0;
        s_valid = 1'b0;
        s_data  = '0;
        m_ready = 1'b0;
        ref_head = 0;
        ref_tail = 0;
        ref_cnt  = 0;
        repeat (3) @(posedge clk);
        #1;
        if (!empty || full || occupancy !== 0 || m_valid || !s_ready) begin
            $display("FAIL: bad post-reset state");
            mismatches++;
        end
        rst_n = 1'b1;
        @(posedge clk);
        #1;
    endtask

    integer i;
    logic do_wr, do_rd;
    logic [DATA_W-1:0] next_val, got_val, exp_val;

    initial begin
        step_reset();

        // 1. Fill to exact DEPTH
        for (i = 0; i < DEPTH; i = i + 1) begin
            s_valid = 1'b1;
            s_data  = i[7:0] + 8'hA0;
            m_ready = 1'b0;
            @(posedge clk);
            ref_q[ref_tail] = s_data;
            ref_tail = ref_tail + 1;
            ref_cnt  = ref_cnt + 1;
            #1;
        end
        if (!full || s_ready || occupancy !== DEPTH) begin
            $display("FAIL: FIFO did not assert full cleanly (occ=%0d)", occupancy);
            mismatches++;
        end

        // 2. Attempt write while full -> s_ready=0 must block corruption and keep overflow_err=0
        s_valid = 1'b1;
        s_data  = 8'hEE;
        m_ready = 1'b0;
        @(posedge clk);
        #1;
        if (!full || s_ready || occupancy !== DEPTH || overflow_err) begin
            $display("FAIL: full backpressure guard failed (occ=%0d s_ready=%b ovf=%b)", occupancy, s_ready, overflow_err);
            mismatches++;
        end

        // 3. Pop 1 entry while s_valid=1 & full=1 -> read succeeds, write blocked (no comb loop)
        s_valid = 1'b1;
        s_data  = 8'h55;
        m_ready = 1'b1;
        got_val = m_data;
        exp_val = ref_q[ref_head];
        checked++;
        if (got_val !== exp_val || s_ready !== 1'b0) begin
            $display("FAIL: full R/W guard got=%02h exp=%02h s_ready=%b", got_val, exp_val, s_ready);
            mismatches++;
        end
        @(posedge clk);
        ref_head = ref_head + 1;
        ref_cnt  = ref_cnt - 1;
        #1;

        // 3b. Simultaneous read + write at steady non-full occupancy (DEPTH-1)
        s_valid = 1'b1;
        s_data  = 8'h55;
        m_ready = 1'b1;
        got_val = m_data;
        exp_val = ref_q[ref_head];
        checked++;
        if (!s_ready || !m_valid || got_val !== exp_val) begin
            $display("FAIL: simultaneous R/W mismatch got=%02h exp=%02h", got_val, exp_val);
            mismatches++;
        end
        @(posedge clk);
        ref_head = ref_head + 1;
        ref_q[ref_tail] = 8'h55;
        ref_tail = ref_tail + 1;
        #1;

        // 4. Drain remaining DEPTH-1 entries
        s_valid = 1'b0;
        for (i = 0; i < (DEPTH - 1); i = i + 1) begin
            m_ready = 1'b1;
            got_val = m_data;
            exp_val = ref_q[ref_head];
            checked++;
            if (!m_valid || got_val !== exp_val) begin
                $display("FAIL: drain[%0d] got=%02h exp=%02h", i, got_val, exp_val);
                mismatches++;
            end
            @(posedge clk);
            ref_head = ref_head + 1;
            ref_cnt  = ref_cnt - 1;
            #1;
        end
        if (!empty || m_valid || occupancy !== 0) begin
            $display("FAIL: FIFO did not drain to empty");
            mismatches++;
        end

        // 5. Read request while empty -> m_valid=0 must prevent underflow and keep underflow_err=0
        m_ready = 1'b1;
        @(posedge clk);
        #1;
        if (!empty || m_valid || occupancy !== 0 || underflow_err) begin
            $display("FAIL: empty backpressure guard failed (occ=%0d m_valid=%b udf=%b)", occupancy, m_valid, underflow_err);
            mismatches++;
        end

        // 6. Reset preserves clean error flags and state
        step_reset();
        if (overflow_err || underflow_err) begin
            $display("FAIL: reset did not clear sticky error flags");
            mismatches++;
        end

        // 7. 500-cycle randomized R/W stress test
        for (i = 0; i < 500; i = i + 1) begin
            next_val = $random(seed);
            do_wr    = (($random(seed) & 3) != 0); // ~75% write intent
            do_rd    = (($random(seed) & 3) != 0); // ~75% read intent

            s_valid = do_wr && !full;
            s_data  = next_val;
            m_ready = do_rd && !empty;

            if (m_valid && m_ready) begin
                got_val = m_data;
                exp_val = ref_q[ref_head];
                checked++;
                if (got_val !== exp_val) begin
                    $display("FAIL: rand[%0d] got=%02h exp=%02h", i, got_val, exp_val);
                    mismatches++;
                end
            end

            @(posedge clk);
            if (s_valid && s_ready) begin
                ref_q[ref_tail] = next_val;
                ref_tail = ref_tail + 1;
                ref_cnt  = ref_cnt + 1;
            end
            if (m_valid && m_ready) begin
                ref_head = ref_head + 1;
                ref_cnt  = ref_cnt - 1;
            end
            #1;
            if (occupancy !== ref_cnt[$clog2(DEPTH+1)-1:0]) begin
                $display("FAIL: occ mismatch dut=%0d ref=%0d", occupancy, ref_cnt);
                mismatches++;
            end
        end

        // Drain remaining items cleanly
        s_valid = 1'b0;
        while (ref_cnt > 0) begin
            m_ready = 1'b1;
            got_val = m_data;
            exp_val = ref_q[ref_head];
            checked++;
            if (!m_valid || got_val !== exp_val) begin
                $display("FAIL: tail drain got=%02h exp=%02h", got_val, exp_val);
                mismatches++;
            end
            @(posedge clk);
            ref_head = ref_head + 1;
            ref_cnt  = ref_cnt - 1;
            #1;
        end

        if (mismatches == 0) begin
            $display("FIFO_RESULT: PASS checked=%0d mismatches=0 overflow_guard=1 underflow_guard=1", checked);
            $finish;
        end else begin
            $display("FIFO_RESULT: FAIL checked=%0d mismatches=%0d", checked, mismatches);
            $fatal(1, "streaming_fifo verification failed");
        end
    end
endmodule
