`timescale 1ns/1ps

// Testbench: mDRP_Controller transcription against the timing in UG296 (Figures 6-2 and 6-3) with a
// behavioural register file written from the same description.

module tb_mdrp;

    logic clk = 1'b0;
    always #8 clk = ~clk;

    logic       rst_n = 1'b0;
    logic       wr = 1'b0, rd = 1'b0;
    logic [7:0] addr = 8'd0, wdata = 8'd0;
    wire  [7:0] rdata, mdrp_wdata;
    wire        config_done, mdrp_inc;
    wire  [1:0] mdrp_op;
    logic [7:0] mdrp_rdata;

    mDRP_Controller dut (.mdrp_inc(mdrp_inc), .mdrp_op(mdrp_op), .mdrp_wdata(mdrp_wdata), .rdata(rdata),
        .config_done(config_done), .clk(clk), .rst_n(rst_n), .wr(wr), .rd(rd), .addr(addr), .wdata(wdata),
        .mdrp_rdata(mdrp_rdata));

    // Slave: the address is the number of cycles of ma_inc; a write is opcode 1.
    logic [7:0] regs [0:255];
    logic [7:0] a_cnt = 8'd0, a_lat = 8'd0;
    logic       inc_d = 1'b0;
    always_ff @(posedge clk) begin
        inc_d <= mdrp_inc;
        if (mdrp_inc) a_cnt <= a_cnt + 8'd1;
        if (inc_d && !mdrp_inc) a_lat <= a_cnt;
        if (!mdrp_inc && !inc_d) a_cnt <= 8'd0;
        if (mdrp_op == 2'b01) regs[a_cnt] <= mdrp_wdata;   // The write opcode comes as mdrp_inc falls: a_cnt is the address.
    end
    assign mdrp_rdata = regs[a_lat];

    int errors = 0, inc_cycles, inc_delay, t;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    task automatic access(input bit is_wr, input [7:0] a, input [7:0] d);
        int cyc, first_inc;
        @(posedge clk);
        addr <= a; wdata <= d;
        @(posedge clk);
        if (is_wr) wr <= 1'b1; else rd <= 1'b1;
        cyc = 0; first_inc = -1; inc_cycles = 0;
        @(posedge clk);
        wr <= 1'b0; rd <= 1'b0;
        while (!config_done) begin
            @(posedge clk);
            cyc++;
            if (mdrp_inc) begin inc_cycles++; if (first_inc < 0) first_inc = cyc; end
        end
        inc_delay = first_inc;
    endtask

    initial begin
        for (int i = 0; i < 256; i++) regs[i] = 8'h00;
        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (4) @(posedge clk);

        access(1, 8'h07, 8'h4c);
        check(inc_cycles == 7, $sformatf("write 0x07: mdrp_inc high %0d cycles", inc_cycles));
        access(0, 8'h07, 8'h00);
        check(rdata == 8'h4c, $sformatf("read 0x07 = %02x", rdata));
        check(inc_cycles == 7, $sformatf("read 0x07: mdrp_inc high %0d cycles", inc_cycles));

        access(1, 8'h5f, 8'ha5);
        access(0, 8'h5f, 8'h00);
        check(rdata == 8'ha5, $sformatf("read 0x5f = %02x", rdata));
        access(0, 8'h07, 8'h00);
        check(rdata == 8'h4c, "register 0x07 intact");

        // Address 0: inc high for one cycle (UG296 note).
        access(1, 8'h00, 8'h93);
        check(inc_cycles == 1, $sformatf("write 0x00: mdrp_inc high %0d cycles", inc_cycles));
        check(regs[8'h00] == 8'h93, "write 0x00 reached register 0 (read of address 0 is not modelled)");

        // Status area: 0x5e..0x60.
        regs[8'h5f] = 8'h44; regs[8'h60] = 8'h40; regs[8'h5e] = 8'h00;
        access(0, 8'h5f, 8'h00); check(rdata == 8'h44, "status 0x5f");
        access(0, 8'h60, 8'h00); check(rdata == 8'h40, "status 0x60");

        if (errors == 0) $display("PASS: tb_mdrp");
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #5_000_000; $display("FAIL: timeout"); $finish; end

endmodule
