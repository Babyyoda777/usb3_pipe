`timescale 1ns/1ps

// Testbench: async_fifo flush (read-side reset = jump to the write pointer), also with the write clock stopped.

module tb_async_fifo_flush;

    logic wclk = 1'b0; logic wclk_run = 1'b1;
    always #11.111 if (wclk_run) wclk = ~wclk;
    logic rclk = 1'b0; always #8 rclk = ~rclk;

    logic        wr_en = 1'b0;
    logic [71:0] wr_data = '0;
    wire  [4:0]  wr_used;
    logic        rd_en = 1'b0, rrst = 1'b0;
    wire         rd_valid;
    wire  [71:0] rd_data;

    async_fifo #(.WIDTH(72), .AW(4)) dut (.wclk(wclk), .wrst(1'b0), .wr_en(wr_en), .wr_data(wr_data), .wr_used(wr_used),
        .rclk(rclk), .rrst(rrst), .rd_en(rd_en), .rd_valid(rd_valid), .rd_data(rd_data));

    int errors = 0;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    task automatic write_words(input int first, input int n);
        for (int i = 0; i < n; i++) begin
            @(posedge wclk); wr_en <= 1'b1; wr_data <= 72'(first + i);
        end
        @(posedge wclk); wr_en <= 1'b0;
    endtask

    task automatic pop(input int expect_word);
        @(posedge rclk);
        while (!rd_valid) @(posedge rclk);
        check(rd_data == 72'(expect_word), $sformatf("expected %0d got %0d", expect_word, rd_data));
        rd_en <= 1'b1; @(posedge rclk); rd_en <= 1'b0;
    endtask

    initial begin
        repeat (10) @(posedge rclk);

        // 1. Words written and never read are discarded by the flush; the following ones come out.
        write_words(100, 7);
        repeat (10) @(posedge rclk);
        check(rd_valid, "data waiting");
        @(posedge rclk); rrst <= 1'b1; @(posedge rclk); rrst <= 1'b0;
        repeat (6) @(posedge rclk);
        check(!rd_valid, "flushed: nothing left");
        write_words(200, 3);
        pop(200); pop(201); pop(202);
        repeat (6) @(posedge rclk);
        check(!rd_valid, "empty again");

        // 2. Flush with the write clock stopped (sensor off): still works, then the clock restarts.
        write_words(300, 5);
        repeat (10) @(posedge rclk);
        wclk_run = 1'b0;
        @(posedge rclk); rrst <= 1'b1; @(posedge rclk); rrst <= 1'b0;
        repeat (6) @(posedge rclk);
        check(!rd_valid, "flushed with the write clock stopped");
        wclk_run = 1'b1;
        repeat (4) @(posedge wclk);
        write_words(400, 2);
        pop(400); pop(401);

        // 3. A flush while there is nothing to flush does not lose the next word.
        @(posedge rclk); rrst <= 1'b1; @(posedge rclk); rrst <= 1'b0;
        repeat (4) @(posedge rclk);
        write_words(500, 1);
        pop(500);

        if (errors == 0) $display("PASS: tb_async_fifo_flush");
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #2_000_000; $display("FAIL: timeout"); $finish; end

endmodule
