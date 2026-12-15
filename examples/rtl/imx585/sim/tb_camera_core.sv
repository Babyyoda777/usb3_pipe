`timescale 1ns/1ps

// End-to-end testbench of camera_core: host commands on the Bulk OUT stream, status records on the Bulk
// IN stream, the sensor model on I2C, an mDRP register model, and a D-PHY model that follows the LP
// handshake (the data only starts once the lanes are terminated and out of reset).

module tb_camera_core;

    logic clk = 1'b0;       always #8     clk = ~clk;           // 62.5MHz.
    logic clk_fast = 1'b0;  always #2.5   clk_fast = ~clk_fast; // 200MHz.
    logic rx_clk = 1'b0;    always #11.111 rx_clk = ~rx_clk;     // 45MHz.

    logic rst = 1'b1;

    // Streams.
    wire         tx_valid, tx_last, rx_ready;
    logic        tx_ready = 1'b1;
    wire  [63:0] tx_data;
    wire  [7:0]  tx_be;
    logic        rx_valid = 1'b0;
    logic [63:0] rx_data = 64'd0;

    // I2C bus.
    wire m_scl_oe, m_sda_oe, s_sda_oe;
    wire scl = ~m_scl_oe;
    wire sda = ~(m_sda_oe | s_sda_oe);
    imx585_model sensor (.clk(clk), .present(1'b1), .scl(scl), .sda(sda), .sda_oe(s_sda_oe));

    // D-PHY side.
    logic [4:0]  lp_p = 5'b11111, lp_n = 5'b11111;
    wire  [4:0]  hsrx_odten;
    wire         rx_drst_n;
    logic [15:0] d0 = 0, d1 = 0, d2 = 0, d3 = 0;
    logic [3:0]  vld = 4'b0000;

    // mDRP.
    wire         mdrp_inc;
    wire  [1:0]  mdrp_op;
    wire  [7:0]  mdrp_wdata;
    logic [7:0]  mdrp_rdata;
    logic [7:0]  mregs [0:255];
    logic [7:0]  a_cnt = 8'd0, a_lat = 8'd0;
    logic        inc_d = 1'b0;
    always_ff @(posedge clk) begin
        inc_d <= mdrp_inc;
        if (mdrp_inc) a_cnt <= a_cnt + 8'd1;
        if (inc_d && !mdrp_inc) a_lat <= a_cnt;
        if (!mdrp_inc && !inc_d) a_cnt <= 8'd0;
        if (mdrp_op == 2'b01) mregs[a_cnt] <= mdrp_wdata;
    end
    assign mdrp_rdata = mregs[a_lat];

    camera_core #(.CLK_HZ(62_500_000), .I2C_HZ(400_000)) dut (
        .clk(clk), .rst(rst), .clk_fast(clk_fast),
        .usb_ready(1'b1), .usb_u0(1'b1),
        .tx_valid(tx_valid), .tx_ready(tx_ready), .tx_data(tx_data), .tx_be(tx_be), .tx_last(tx_last),
        .rx_valid(rx_valid), .rx_ready(rx_ready), .rx_data(rx_data),
        .scl_oe(m_scl_oe), .sda_oe(m_sda_oe), .sda_i(sda),
        .lp_p(lp_p), .lp_n(lp_n), .hsrx_odten(hsrx_odten), .rx_drst_n(rx_drst_n),
        .rx_clk(rx_clk), .d0(d0), .d1(d1), .d2(d2), .d3(d3), .vld(vld),
        .mdrp_inc(mdrp_inc), .mdrp_op(mdrp_op), .mdrp_wdata(mdrp_wdata), .mdrp_rdata(mdrp_rdata)
    );

    int errors = 0;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    // Host ----------------------------------------------------------------------------------------------

    task automatic host_cmd(input [7:0] op, input [15:0] addr, input [7:0] data, input [15:0] arg);
        @(posedge clk);
        while (!rx_ready) @(posedge clk);
        rx_data <= {16'd0, arg, data, addr, op};
        rx_valid <= 1'b1;
        @(posedge clk);
        while (!rx_ready || !rx_valid) @(posedge clk);   // Accepted when ready is seen with valid.
        rx_valid <= 1'b0;
    endtask

    logic [63:0] rec [0:15];
    logic        rec_collect = 1'b0;
    logic [7:0]  sent_pkts [$][$];
    task automatic get_record;
        int n;
        n = 0;
        host_cmd(8'h20, 0, 0, 0);
        while (n < 16) begin
            @(posedge clk);
            if (tx_valid && tx_ready) begin
                rec[n] = tx_data;
                if (n == 15) check(tx_last, "tx_last on word 15");
                else         check(!tx_last, "no early tx_last");
                n++;
            end
        end
    endtask

    // Status record read while the stream is off (get_record reads the Bulk IN words directly).
    task automatic get_stats;
        host_cmd(8'h30, 0, 0, 16'd0);
        wait_idle(2);
        rec_collect = 1'b0;
        get_record();
    endtask

    task automatic wait_idle(input int us);
        repeat (us * 63) @(posedge clk);
    endtask

    // D-PHY model ---------------------------------------------------------------------------------------

    logic [7:0] ls [0:3][0:2200];
    int         lane_started_err = 0;

    task automatic lane_sot(input [4:0] lanes);   // LP-11 -> LP-01 -> LP-00 on the selected lanes.
        lp_p = lp_p | lanes; lp_n = lp_n | lanes; #300;
        lp_p = lp_p & ~lanes; #80;
        lp_n = lp_n & ~lanes;
    endtask

    task automatic lane_eot(input [4:0] lanes);    // LP-11, long enough for the default drain (1us).
        lp_p = lp_p | lanes; lp_n = lp_n | lanes; #1300;
    endtask

    function automatic logic [7:0] ecc_dummy(input logic [7:0] di, input logic [15:0] wc);
        return di ^ wc[7:0] ^ wc[15:8];
    endfunction

    task automatic packet(input logic [7:0] di, input logic [15:0] wc, input int payload_bytes);
        logic [7:0] b [0:8191];
        int n, per_lane, len, words;
        n = 0;
        b[n++] = di; b[n++] = wc[7:0]; b[n++] = wc[15:8]; b[n++] = ecc_dummy(di, wc);
        if (di == 8'h2b) begin
            for (int i = 0; i < payload_bytes; i++) b[n++] = i[7:0];
            b[n++] = 8'hc1; b[n++] = 8'hc2;
        end
        while (n % 4 != 0) b[n++] = 8'h00;
        per_lane = n / 4;
        len = per_lane; if (len % 2) len++;
        words = len / 2;
        for (int l = 0; l < 4; l++) begin
            for (int i = 0; i < len; i++) ls[l][i] = 8'h00;
            for (int i = 0; i < per_lane; i++) ls[l][i] = b[4*i + l];
        end

        lane_sot(5'b01111);                     // Four data lanes.
        // The data starts only when every data lane is terminated and the receiver is out of reset.
        wait (&hsrx_odten[3:0] && rx_drst_n);
        @(posedge rx_clk);
        for (int w = 0; w < words; w++) begin
            d0 <= {ls[0][2*w+1], ls[0][2*w]}; d1 <= {ls[1][2*w+1], ls[1][2*w]};
            d2 <= {ls[2][2*w+1], ls[2][2*w]}; d3 <= {ls[3][2*w+1], ls[3][2*w]};
            vld <= 4'b1111;
            @(posedge rx_clk);
        end
        vld <= 4'b0000; d0 <= 0; d1 <= 0; d2 <= 0; d3 <= 0;
        lane_eot(5'b01111);
        check(!(|hsrx_odten[3:0]) && !rx_drst_n, "lanes released after the burst");
    endtask


    // Hardware layout (0xB8 sync byte first on every lane) with the valid flag staying high ~22 beats after the packet.
    task automatic packet_hw(input logic [7:0] di, input logic [15:0] wc, input int payload_bytes);
        logic [7:0] b [$];
        logic [7:0] lsb [0:3][0:2200];
        int per_lane, len, words;
        b.delete();
        b.push_back(di); b.push_back(wc[7:0]); b.push_back(wc[15:8]); b.push_back(ecc_dummy(di, wc));
        if (di[5:0] >= 6'h10) begin
            for (int i = 0; i < payload_bytes; i++) b.push_back(i[7:0] ^ di);
            b.push_back(8'hc1); b.push_back(8'hc2);
        end
        sent_pkts.push_back(b);
        while (b.size() % 4 != 0) b.push_back(8'hee);
        per_lane = b.size() / 4;
        len = per_lane + 1; if (len % 2) len++;
        words = len / 2;
        for (int l = 0; l < 4; l++) begin
            for (int i = 0; i < len; i++) lsb[l][i] = 8'hee;
            lsb[l][0] = 8'hb8;
            for (int i = 0; i < per_lane; i++) lsb[l][i+1] = b[4*i + l];
        end
        lane_sot(5'b01111);
        wait (&hsrx_odten[3:0] && rx_drst_n);
        @(posedge rx_clk);
        for (int w = 0; w < words + 22; w++) begin
            if (w < words) begin
                d0 <= {lsb[0][2*w+1], lsb[0][2*w]}; d1 <= {lsb[1][2*w+1], lsb[1][2*w]};
                d2 <= {lsb[2][2*w+1], lsb[2][2*w]}; d3 <= {lsb[3][2*w+1], lsb[3][2*w]};
            end else begin
                d0 <= $urandom; d1 <= $urandom; d2 <= $urandom; d3 <= $urandom;
            end
            vld <= 4'b1111;
            @(posedge rx_clk);
        end
        vld <= 4'b0000; d0 <= 0; d1 <= 0; d2 <= 0; d3 <= 0;
        lane_eot(5'b01111);
    endtask

    // Bulk IN consumer: collects the words of the stream with random stalls, USB packet boundaries checked.
    logic [63:0] stream_words [$];
    int          usb_pkt_words = 0, usb_pkt_errors = 0;
    int          p_ready = 100;
    always_ff @(posedge clk) begin
        tx_ready <= (($urandom % 100) < p_ready);
    end
    always_ff @(posedge clk) begin
        if (tx_valid && tx_ready && rec_collect) begin
            stream_words.push_back(tx_data);
            usb_pkt_words <= usb_pkt_words + 1;
            if (tx_last) begin
                if (usb_pkt_words != 127) usb_pkt_errors <= usb_pkt_errors + 1;
                usb_pkt_words <= 0;
            end
        end
    end

    // Receiver reset monitor.
    logic mon_en = 1'b0, drst_fell = 1'b0;
    always @(negedge rx_drst_n) if (mon_en) drst_fell = 1'b1;

    // Fields of the record.
    function automatic [15:0] lane_bursts(input int l);
        logic [95:0] v;
        v = {rec[3][31:0], rec[2]};
        return v[19*l + 3 +: 16];
    endfunction

    initial begin
        for (int i = 0; i < 256; i++) mregs[i] = 8'h00;
        mregs[8'h5e] = 8'h00; mregs[8'h5f] = 8'h44; mregs[8'h60] = 8'h40;
        repeat (20) @(posedge clk);
        rst = 1'b0;
        wait_idle(5);

        // 1. Record, idle lanes.
        get_record();
        check(rec[0][31:0] == 32'h314d4143, $sformatf("magic: %08x", rec[0][31:0]));
        check(rec[0][63:32] == 0, "record 0");
        check(rec[1][1:0] == 2'b11, "usb flags");
        check(!rec[1][2], "init not done");
        check(rec[2][2:0] == 3'b011 && rec[2][21:19] == 3'b011, "lanes idle (LP-11, not active)");
        get_record();
        check(rec[0][63:32] == 1, "record 1");

        // 2. I2C read of the standby register, init and stream on.
        host_cmd(8'h02, 16'h3000, 0, 0);
        wait_idle(300);
        get_record();
        check(rec[1][15:8] == 8'h01 && !rec[1][3], $sformatf("I2C read 0x3000 = %02x nack=%0d", rec[1][15:8], rec[1][3]));
        host_cmd(8'h03, 0, 0, 0);
        wait_idle(40_000);
        get_record();
        check(rec[1][2] && !rec[1][3], "init done, no NACK");
        check(rec[11][47:40] == 8'd200, $sformatf("default drain 200, got %0d", rec[11][47:40]));
        check(sensor.log_n == 279, $sformatf("sensor got %0d writes", sensor.log_n));
        host_cmd(8'h04, 0, 0, 0);
        wait_idle(1_000);
        check(sensor.regs[16'h3000] == 8'h00 && sensor.regs[16'h3002] == 8'h00, "stream on written");

        // 3. Lane settle and drain times.
        host_cmd(8'h14, 0, 0, 16'd40);
        host_cmd(8'h11, 0, 0, 16'd12);
        wait_idle(2);
        get_record();
        check(rec[1][57:50] == 8'd12, $sformatf("settle field: %0d", rec[1][57:50]));
        check(rec[11][47:40] == 8'd40, $sformatf("drain field: %0d", rec[11][47:40]));

        // 4. A frame: clock lane goes to HS and stays, data lanes burst per packet.
        host_cmd(8'h10, 0, 0, 0);                         // Clear the counters.
        wait_idle(2);
        lane_sot(5'b10000);                               // Clock lane.
        packet(8'h00, 16'd1, 0);
        for (int l = 0; l < 3; l++) packet(8'h2b, 16'd4800, 64);
        packet(8'h01, 16'd1, 0);
        wait_idle(10);
        get_record();
        begin    // +record=<file>: save the record for bench/usb3_camera.py decode.
            string fname;
            int fd;
            if ($value$plusargs("record=%s", fname)) begin
                fd = $fopen(fname, "w");
                for (int i = 0; i < 16; i++) $fwrite(fd, "%016x\n", rec[i]);
                $fclose(fd);
            end
        end
        check(rec[1][5], "byte clock alive flag");
        for (int l = 0; l < 4; l++) check(lane_bursts(l) == 5, $sformatf("lane %0d bursts = %0d", l, lane_bursts(l)));
        check(lane_bursts(4) == 1, $sformatf("clock lane bursts = %0d", lane_bursts(4)));
        // Probe counters (w5..w9): bursts [63:32], fs/fe/lines/other [127:64] of the 288 bits.
        begin
            logic [287:0] st;
            st = {rec[9][31:0], rec[8], rec[7], rec[6], rec[5]};
            check(st[63:32] == 5, $sformatf("probe bursts = %0d", st[63:32]));
            check(st[79:64] == 1 && st[95:80] == 1 && st[111:96] == 3 && st[127:112] == 0,
                $sformatf("fs=%0d fe=%0d lines=%0d other=%0d", st[79:64], st[95:80], st[111:96], st[127:112]));
            check(st[207:192] == 16'd4800, $sformatf("word count %0d", st[207:192]));
            check(st[31:0] != 0, "rx cycles counted");
        end

        // 5. mDRP: host write/read, and the polled status registers.
        host_cmd(8'h12, 16'h0010, 8'h5a, 0);
        wait_idle(5);
        check(mregs[8'h10] == 8'h5a, "mDRP write reached the model");
        host_cmd(8'h13, 16'h0010, 8'h00, 0);
        wait_idle(5);
        wait_idle(4_000);                                 // Several polling periods (1ms each).
        get_record();
        check(rec[1][23:16] == 8'h5a, $sformatf("mDRP host read = %02x", rec[1][23:16]));
        check(rec[1][7], "mDRP status valid");
        check(rec[4][7:0] == 8'h00 && rec[4][15:8] == 8'h44 && rec[4][23:16] == 8'h40,
            $sformatf("mDRP status regs: %02x %02x %02x", rec[4][7:0], rec[4][15:8], rec[4][23:16]));
        check(rec[4][39:32] == 8'h00 && rec[4][47:40] == 8'h44 && rec[4][55:48] == 8'h40,
            $sformatf("sticky mDRP status: %02x %02x %02x", rec[4][39:32], rec[4][47:40], rec[4][55:48]));
        // Sticky bits survive a change of the polled value and are cleared by the clear command.
        mregs[8'h5f] = 8'h00; mregs[8'h5e] = 8'h02;
        wait_idle(4_000);
        get_record();
        check(rec[4][15:8] == 8'h00 && rec[4][47:40] == 8'h44 && rec[4][39:32] == 8'h02, $sformatf("sticky: now %02x, OR %02x/%02x", rec[4][15:8], rec[4][47:40], rec[4][39:32]));
        host_cmd(8'h10, 0, 0, 0);
        wait_idle(4_000);
        get_record();
        check(rec[4][47:40] == 8'h00 && rec[4][39:32] == 8'h02, $sformatf("sticky cleared and re-armed: %02x/%02x", rec[4][47:40], rec[4][39:32]));

        // 6. Commands are counted.
        check(rec[11][31:0] > 8, $sformatf("command count %0d", rec[11][31:0]));

        // 7. The sensor was already streaming when the logic starts (FPGA reloaded): the clock lane is in
        // high speed since n_before the reset and never shows LP-11; the data-lane bursts arm it.
        rst = 1'b1; repeat (10) @(posedge clk); rst = 1'b0;
        wait_idle(5);
        check(lp_p[4] === 1'b0 && lp_n[4] === 1'b0, "clock lane still in high speed");
        check(!hsrx_odten[4], "clock lane not terminated after the reset");
        packet(8'h2b, 16'd4800, 16);
        check(hsrx_odten[4], "clock lane terminated after the data-lane bursts");

        // 8. Image stream: records on Bulk IN, USB packets of 1024 bytes, a status record between records.
        stream_words.delete(); sent_pkts.delete(); usb_pkt_words = 0; usb_pkt_errors = 0;
        host_cmd(8'h10, 0, 0, 0);                         // Clear.
        host_cmd(8'h14, 0, 0, 16'd100);                   // Default drain.
        host_cmd(8'h30, 0, 0, 16'd1);                     // Stream on.
        wait_idle(2);
        rec_collect = 1'b1;
        packet_hw(8'h00, 16'd1, 0);                       // Frame start.
        packet_hw(8'h37, 16'd1200, 1200);                 // Optical black line.
        for (int l = 0; l < 3; l++) packet_hw(8'h2b, 16'd1200 + 8*l + l, 1200 + 8*l + l);   // Image lines, N % 8 varies.
        p_ready = 8;                                      // Slow consumer: records wait in the FIFO.
        packet_hw(8'h2b, 16'd333, 333);
        packet_hw(8'h2b, 16'd500, 500);
        host_cmd(8'h20, 0, 0, 0);                         // Status record requested while records are in flight.
        packet_hw(8'h2b, 16'd333, 333);
        p_ready = 100;
        packet_hw(8'h01, 16'd1, 0);                       // Frame end.
        wait_idle(50);
        host_cmd(8'h20, 0, 0, 0);                         // And one with the stream idle (must not wait for data).
        wait_idle(30);
        begin
            int idx, k, status_recs, pads, bad;
            idx = 0; k = 0; status_recs = 0; pads = 0; bad = 0;
            while (k < stream_words.size()) begin
                logic [63:0] w;
                w = stream_words[k];
                if (w[31:0] == 32'h32495343) begin                      // Image record.
                    int n, nw;
                    n  = w[47:32];
                    nw = (n + 7) / 8;
                    check(idx < sent_pkts.size(), "more records than packets sent");
                    if (idx < sent_pkts.size()) begin
                        check(n == sent_pkts[idx].size(), $sformatf("record %0d: N = %0d expected %0d", idx, n, sent_pkts[idx].size()));
                        for (int b = 0; b < n && b < sent_pkts[idx].size(); b++)
                            if (stream_words[k + 1 + b/8][8*(b%8) +: 8] !== sent_pkts[idx][b]) bad++;
                    end
                    idx++;
                    k += 1 + nw;
                end else if (w[31:0] == 32'h314d4143) begin             // Status record (16 words).
                    status_recs++;
                    k += 16;
                end else if (w == 64'h0000000021444150) begin           // Filler.
                    pads++;
                    k++;
                end else begin
                    bad++;
                    k++;
                end
            end
            check(idx == 9, $sformatf("9 image records, got %0d", idx));
            check(bad == 0, $sformatf("%0d bytes/words of the stream differ", bad));
            check(status_recs == 2, $sformatf("2 status records in the stream, got %0d", status_recs));
            check(pads > 0, "status records padded to the end of the USB packet");
            check(stream_words.size() % 128 == 0, $sformatf("stream is a whole number of 1024-byte USB packets: %0d words", stream_words.size()));
            check(usb_pkt_errors == 0, $sformatf("tx_last only every 128 words (%0d errors)", usb_pkt_errors));
        end
        get_stats();
        check(rec[14][15:0] == 0 && rec[14][31:16] == 0, "no packet dropped or cut");

        // 9. Stream off: nothing more is sent.
        host_cmd(8'h30, 0, 0, 16'd0);
        wait_idle(2);
        rec_collect = 1'b1;
        begin
            int n_before;
            n_before = stream_words.size();
            packet_hw(8'h2b, 16'd200, 200);
            wait_idle(30);
            check(stream_words.size() == n_before, "stream off: no data");
        end

        // 10. Stale records are flushed: stalled consumer, records queued, stream off then on again.
        begin
            int n_words_before;
            p_ready = 0;
            host_cmd(8'h30, 0, 0, 16'd1);
            wait_idle(2);
            packet_hw(8'h2b, 16'd900, 900);
            packet_hw(8'h2b, 16'd900, 900);
            host_cmd(8'h30, 0, 0, 16'd0);                 // Off: the 2 records are discarded.
            wait_idle(2);
            host_cmd(8'h30, 0, 0, 16'd1);
            wait_idle(2);
            stream_words.delete(); sent_pkts.delete();
            p_ready = 100;
            wait_idle(20);
            check(stream_words.size() == 0, $sformatf("stale records flushed: %0d words came out", stream_words.size()));
            packet_hw(8'h2b, 16'd64, 64);
            wait_idle(30);
            check(stream_words.size() == 1 + (64 + 6 + 7) / 8, $sformatf("only the new record: %0d words", stream_words.size()));
            check(stream_words.size() > 0 && stream_words[0][31:0] == 32'h32495343 && stream_words[0][47:32] == 16'd70, "new record tag");
        end

        host_cmd(8'h30, 0, 0, 16'd0);                      // Off: completes the USB packet scenario 10 left open.
        wait_idle(20);

        // 11. Stream switched off in the middle of a USB packet: completed with filler words, and a status record
        // read afterwards is a clean 128-byte record (it used to be glued to the tail of the stream).
        stream_words.delete(); sent_pkts.delete(); usb_pkt_words = 0; usb_pkt_errors = 0; p_ready = 100;
        rec_collect = 1'b1;
        host_cmd(8'h30, 0, 0, 16'd1);
        wait_idle(2);
        packet_hw(8'h2b, 16'd4800, 4800);                 // Tag + 601 words = 602 words: 4 words into a USB packet of 128.
        wait_idle(40);
        check(stream_words.size() == 602, $sformatf("one 4K line = 602 words, got %0d", stream_words.size()));
        host_cmd(8'h30, 0, 0, 16'd0);
        wait_idle(20);
        check(stream_words.size() == 640, $sformatf("completed to 5 USB packets of 128 words: %0d", stream_words.size()));
        check(usb_pkt_errors == 0, "tx_last on the completed packet");
        check(stream_words[639] == 64'h0000000021444150, "filler at the end");
        rec_collect = 1'b0;
        get_record();
        check(rec[0][31:0] == 32'h314d4143, $sformatf("status record is clean after the stream: %08x", rec[0][31:0]));

        // 12. A lane that starts late does not reset the packet flowing on the other lanes.
        host_cmd(8'h14, 0, 0, 16'd200);
        lane_sot(5'b00111);                               // Lanes 0..2 start.
        #30;
        check(hsrx_odten[0] && !rx_drst_n, "terminated but still in reset during the settle time");
        wait (rx_drst_n);
        #100;
        drst_fell = 1'b0; mon_en = 1'b1;
        lane_sot(5'b01000);                               // Lane 3, 300+ns later.
        #200;
        mon_en = 1'b0;
        check(!drst_fell, "the receiver reset was asserted again by the late lane");
        check(rx_drst_n && hsrx_odten[3], "late lane terminated, receiver still released");
        lane_eot(5'b01111);

        if (errors == 0) $display("PASS: tb_camera_core");
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #300_000_000; $display("FAIL: timeout"); $finish; end

endmodule
