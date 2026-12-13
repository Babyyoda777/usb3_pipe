`timescale 1ns/1ps

// Testbench: async_fifo with unrelated clocks, random write/read stalls, data and order checked, and the
// occupancy seen by the writer never exceeding the depth.

module tb_async_fifo;

    localparam AW = 4;
    localparam DEPTH = 1 << AW;

    logic wclk = 1'b0; always #11.111 wclk = ~wclk;   // 45MHz.
    logic rclk = 1'b0; always #8       rclk = ~rclk;   // 62.5MHz.
    logic wrst = 1'b1, rrst = 1'b1;

    logic        wr_en = 1'b0;
    logic [71:0] wr_data = '0;
    wire  [AW:0] wr_used;
    logic        rd_en = 1'b0;
    wire         rd_valid;
    wire  [71:0] rd_data;

    async_fifo #(.WIDTH(72), .AW(AW)) dut (.wclk(wclk), .wrst(wrst), .wr_en(wr_en), .wr_data(wr_data), .wr_used(wr_used),
        .rclk(rclk), .rrst(rrst), .rd_en(rd_en), .rd_valid(rd_valid), .rd_data(rd_data));

    int errors = 0;
    int wr_n = 0, rd_n = 0, max_used = 0, overflow_attempts = 0;

    function automatic logic [71:0] pattern(input int n);
        return {n[7:0] ^ 8'h5a, 8'(n), 16'(n * 7), 32'(n * 32'h9e3779b1)};
    endfunction

    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    // Producer: writes when it believes there is room (as the real writer does), with random idle cycles.
    int p_write = 70;   // %.
    always_ff @(posedge wclk) begin
        wr_en <= 1'b0;
        if (!wrst && ($urandom % 100) < p_write && wr_n < 4000) begin
            if (wr_used + 2 < DEPTH) begin     // Margin: wr_en is registered, used lags.
                wr_en   <= 1'b1;
                wr_data <= pattern(wr_n);
                wr_n    <= wr_n + 1;
            end else overflow_attempts <= overflow_attempts + 1;
        end
        if (wr_used > max_used) max_used <= wr_used;
    end

    // Consumer: pops with random stalls.
    int p_read = 60;
    always_ff @(posedge rclk) begin
        rd_en <= 1'b0;
        if (!rrst && rd_valid && ($urandom % 100) < p_read && !rd_en) rd_en <= 1'b1;
    end
    // Check at the pop: rd_en is high for one cycle with rd_valid, the head is consumed on that edge.
    always_ff @(posedge rclk) begin
        if (!rrst && rd_en && rd_valid) begin
            check(rd_data === pattern(rd_n), $sformatf("word %0d: got %018x expected %018x", rd_n, rd_data, pattern(rd_n)));
            rd_n <= rd_n + 1;
        end
    end

    initial begin
        repeat (6) @(posedge rclk); rrst = 1'b0;     // The reader first: its reset flushes what was written.
        repeat (6) @(posedge wclk); wrst = 1'b0;
        // Phase 1: producer faster than consumer (fills up), phase 2: the opposite.
        p_write = 90; p_read = 30;
        wait (wr_n >= 1500 || rd_n >= 3999);
        p_write = 30; p_read = 90;
        wait (rd_n >= 4000);
        repeat (50) @(posedge rclk);
        check(rd_n == 4000, $sformatf("4000 words read, got %0d", rd_n));
        check(max_used >= DEPTH - 4, $sformatf("FIFO was driven near full (max used %0d of %0d)", max_used, DEPTH));
        check(max_used <= DEPTH, "occupancy never above depth");
        check(overflow_attempts > 0, "producer was held back by wr_used at least once");
        check(!rd_valid, "empty at the end");
        if (errors == 0) $display("PASS: tb_async_fifo (max used %0d/%0d, %0d held back)", max_used, DEPTH, overflow_attempts);
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #50_000_000; $display("FAIL: timeout (wr %0d rd %0d)", wr_n, rd_n); $finish; end

endmodule
