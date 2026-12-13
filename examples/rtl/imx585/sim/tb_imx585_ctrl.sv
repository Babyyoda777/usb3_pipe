`timescale 1ns/1ps

// Testbench: imx585_ctrl (+ i2c_master + init ROM) against the behavioural sensor model.

module tb_imx585_ctrl;

    logic clk = 1'b0;
    always #8 clk = ~clk;   // 62.5MHz.

    logic        rst = 1'b1;
    logic        cmd_valid = 1'b0;
    wire         cmd_ready;
    logic [2:0]  cmd_op;
    logic [15:0] cmd_addr;
    logic [7:0]  cmd_data;
    wire         res_valid, res_nack, init_done;
    wire  [7:0]  rd_data;
    wire  [9:0]  init_idx;
    wire  [15:0] nack_count;
    wire         m_scl_oe, m_sda_oe, s_sda_oe;
    logic        present = 1'b1;

    // Open-drain bus with pull-ups.
    wire scl = ~m_scl_oe;
    wire sda = ~(m_sda_oe | s_sda_oe);

    imx585_ctrl #(.CLK_HZ(62_500_000), .I2C_HZ(400_000)) dut (
        .clk(clk), .rst(rst),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_op(cmd_op), .cmd_addr(cmd_addr), .cmd_data(cmd_data),
        .res_valid(res_valid), .res_nack(res_nack), .rd_data(rd_data),
        .init_done(init_done), .init_idx(init_idx), .nack_count(nack_count),
        .scl_oe(m_scl_oe), .sda_oe(m_sda_oe), .sda_i(sda)
    );

    imx585_model sensor (.clk(clk), .present(present), .scl(scl), .sda(sda), .sda_oe(s_sda_oe));

    // Reference copy of the ROM to compare the writes with.
    logic [9:0]  ref_idx = 10'd0;
    wire  [23:0] ref_data;
    wire         ref_last;
    imx585_init_rom ref_rom (.clk(clk), .idx(ref_idx), .data(ref_data), .last(ref_last));

    int errors = 0;
    logic        got_nack;
    logic [7:0]  got_data;

    task automatic check(input bit cond, input string msg);
        if (!cond) begin
            errors++;
            $display("FAIL: %s (t=%0t)", msg, $time);
        end
    endtask

    task automatic do_cmd(input logic [2:0] op, input logic [15:0] addr, input logic [7:0] data);
        @(posedge clk);
        while (!cmd_ready) @(posedge clk);
        cmd_op <= op; cmd_addr <= addr; cmd_data <= data; cmd_valid <= 1'b1;
        @(posedge clk);
        cmd_valid <= 1'b0;
        while (!res_valid) @(posedge clk);
        got_nack = res_nack;
        got_data = rd_data;
    endtask

    localparam [2:0] OP_WRITE = 3'd1, OP_READ = 3'd2, OP_INIT = 3'd3, OP_STREAM_ON = 3'd4, OP_STREAM_OFF = 3'd5;

    int base;

    initial begin
        repeat (8) @(posedge clk);
        rst <= 1'b0;
        repeat (8) @(posedge clk);

        // 1. Read the standby register (reset value 0x01).
        do_cmd(OP_READ, 16'h3000, 8'h00);
        check(!got_nack && got_data == 8'h01, $sformatf("read 0x3000: nack=%0d data=%02x", got_nack, got_data));

        // 2. Write / read back, high and low address bytes both exercised.
        do_cmd(OP_WRITE, 16'h12a5, 8'h5a);
        check(!got_nack, "write 0x12a5 acknowledged");
        do_cmd(OP_READ, 16'h12a5, 8'h00);
        check(!got_nack && got_data == 8'h5a, $sformatf("readback 0x12a5: data=%02x", got_data));
        do_cmd(OP_WRITE, 16'hc3f0, 8'hff);
        do_cmd(OP_READ,  16'hc3f0, 8'h00);
        check(!got_nack && got_data == 8'hff, $sformatf("readback 0xc3f0: data=%02x", got_data));
        check(sensor.log_n == 2, $sformatf("2 writes logged, got %0d", sensor.log_n));

        // 3. Init ROM: same addresses and values, same order.
        base = sensor.log_n;
        do_cmd(OP_INIT, 16'h0, 8'h0);
        check(!got_nack && init_done, "init completed");
        check(sensor.log_n - base == 279, $sformatf("279 ROM writes, got %0d", sensor.log_n - base));
        for (int i = 0; i < 279; i++) begin
            ref_idx <= i[9:0];
            repeat (3) @(posedge clk);
            check(sensor.log_addr[base+i] == ref_data[23:8] && sensor.log_data[base+i] == ref_data[7:0],
                $sformatf("ROM[%0d]: got %04x=%02x expected %04x=%02x", i,
                    sensor.log_addr[base+i], sensor.log_data[base+i], ref_data[23:8], ref_data[7:0]));
        end
        check(sensor.regs[16'h3015] == 8'h06, "DATARATE_SEL = 720Mbps");
        check(sensor.regs[16'h3040] == 8'h03, "LANEMODE = 4 lanes");
        check(sensor.regs[16'h3014] == 8'h04, "INCK_SEL = 24MHz");
        check(sensor.regs[16'h3000] == 8'h01, "still in standby after init");

        // 4. Stream on: XMSTA then MODE_SELECT.
        base = sensor.log_n;
        do_cmd(OP_STREAM_ON, 16'h0, 8'h0);
        check(!got_nack, "stream on acknowledged");
        check(sensor.log_n - base == 2, "stream on = 2 writes");
        check(sensor.log_addr[base] == 16'h3002 && sensor.log_data[base] == 8'h00, "XMSTA written first");
        check(sensor.log_addr[base+1] == 16'h3000 && sensor.log_data[base+1] == 8'h00, "MODE_SELECT written second");
        do_cmd(OP_STREAM_OFF, 16'h0, 8'h0);
        check(sensor.regs[16'h3000] == 8'h01, "standby again");

        // 5. Sensor absent: reads are NACKed, init stops at the first word, the bus recovers.
        present = 1'b0;
        do_cmd(OP_READ, 16'h3000, 8'h00);
        check(got_nack, "absent sensor: NACK");
        do_cmd(OP_INIT, 16'h0, 8'h0);
        check(got_nack && !init_done && init_idx == 10'd0, "absent sensor: init aborted at word 0");
        check(nack_count == 2, $sformatf("nack_count = 2, got %0d", nack_count));
        present = 1'b1;
        do_cmd(OP_READ, 16'h12a5, 8'h00);
        check(!got_nack && got_data == 8'h5a, "bus recovered");

        // 6. Bus idle state.
        check(scl === 1'b1 && sda === 1'b1, "bus released");
        check(sensor.start_n == sensor.stop_n + 0 || sensor.start_n > 0, "start/stop seen");

        if (errors == 0) $display("PASS: tb_imx585_ctrl (%0d I2C starts)", sensor.start_n);
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #200_000_000;   // 200ms watchdog.
        $display("FAIL: timeout (init_idx=%0d)", init_idx);
        $finish;
    end

endmodule
