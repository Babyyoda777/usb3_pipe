`timescale 1ns/1ps

// Testbench: csi2_stream + async_fifo. CSI-2 packets are spread over 4 lanes the way the hard block
// presents them (0xB8 sync byte kept as the first byte of each lane, the valid flag staying high for
// ~22 junk beats after the end of the packet), the records are read back on the 62.5MHz clock and every
// byte is compared. Lengths cover every remainder of N modulo 8.

module tb_csi2_stream;

    localparam AW = 9;

    logic rx_clk = 1'b0; always #11.111 rx_clk = ~rx_clk;   // 45MHz.
    logic clk    = 1'b0; always #8      clk    = ~clk;      // 62.5MHz.

    logic [15:0] d0 = 0, d1 = 0, d2 = 0, d3 = 0;
    logic [3:0]  vld = 4'b0000;
    logic        en = 1'b1, clr_toggle = 1'b0;

    wire          fifo_wr_en;
    wire  [71:0]  fifo_wr_data;
    wire  [AW:0]  fifo_used;
    wire  [191:0] sstat;
    logic         rd_en = 1'b0;
    wire          rd_valid;
    wire  [71:0]  rd_data;
    logic         rrst = 1'b1, wrst = 1'b1;
    logic         consumer_on = 1'b1;

    csi2_stream #(.AW(AW), .MIN_FREE(16)) dut (.rx_clk(rx_clk), .en(en), .clr_toggle(clr_toggle),
        .d0(d0), .d1(d1), .d2(d2), .d3(d3), .vld(vld),
        .fifo_wr_en(fifo_wr_en), .fifo_wr_data(fifo_wr_data), .fifo_used(fifo_used), .sstat(sstat));

    async_fifo #(.WIDTH(72), .AW(AW)) fifo (.wclk(rx_clk), .wrst(wrst), .wr_en(fifo_wr_en), .wr_data(fifo_wr_data), .wr_used(fifo_used),
        .rclk(clk), .rrst(rrst), .rd_en(rd_en), .rd_valid(rd_valid), .rd_data(rd_data));

    int errors = 0;
    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    // Expected packets (bytes, N) in order.
    logic [7:0] exp_bytes [$][$];
    int         exp_n;

    function automatic int field(input int lo, input int w);
        return (sstat >> lo) & ((1 << w) - 1);
    endfunction

    // Packet builder -> lanes ------------------------------------------------------------------------
    logic [7:0] ls [0:3][0:4200];

    task automatic send(input logic [7:0] di, input logic [15:0] wc, input bit expect_record, input int junk = 22, input int cut_word = -1);
        logic [7:0] b [$];
        int n, per_lane, len, words;
        b.delete();
        b.push_back(di); b.push_back(wc[7:0]); b.push_back(wc[15:8]); b.push_back(di ^ wc[7:0] ^ wc[15:8]);
        if (di[5:0] >= 6'h10) begin
            for (int i = 0; i < wc; i++) b.push_back(i[7:0] ^ di);
            b.push_back(8'hc1); b.push_back(8'hc2);
        end
        n = b.size();
        if (expect_record) exp_bytes.push_back(b);
        while (b.size() % 4 != 0) b.push_back(8'hee);     // Padding bytes after the packet: not zero.
        per_lane = b.size() / 4;
        len = per_lane + 1; if (len % 2) len++;
        words = len / 2;
        for (int l = 0; l < 4; l++) begin
            for (int i = 0; i < len; i++) ls[l][i] = 8'hee;
            ls[l][0] = 8'hb8;
            for (int i = 0; i < per_lane; i++) ls[l][i+1] = b[4*i + l];
        end
        for (int w = 0; w < words; w++) begin
            @(posedge rx_clk);
            if (w == cut_word) begin vld <= 4'b0000; break; end           // The hardware drops the valid flag here.
            d0 <= {ls[0][2*w+1], ls[0][2*w]}; d1 <= {ls[1][2*w+1], ls[1][2*w]};
            d2 <= {ls[2][2*w+1], ls[2][2*w]}; d3 <= {ls[3][2*w+1], ls[3][2*w]};
            vld <= 4'b1111;
        end
        for (int k = 0; k < ((cut_word >= 0) ? 0 : junk); k++) begin      // The valid flag stays up after the end of the packet.
            @(posedge rx_clk);
            d0 <= $urandom; d1 <= $urandom; d2 <= $urandom; d3 <= $urandom;
        end
        @(posedge rx_clk); vld <= 4'b0000;
        repeat (30) @(posedge rx_clk);            // LP-11 gap.
    endtask

    // Consumer: parses the records and compares them with the expectation -----------------------------
    int rec_idx = 0, rec_ok = 0;
    bit allow_trunc = 1'b0;
    typedef enum {C_TAG, C_DATA} cstate_t;
    cstate_t cst = C_TAG;
    logic [7:0] got [$];
    int words_left, got_n;
    logic [15:0] got_lost;

    always_ff @(posedge clk) begin
        rd_en <= 1'b0;
        if (!rrst && consumer_on && rd_valid && !rd_en) rd_en <= 1'b1;
        if (!rrst && rd_en && rd_valid) begin
            if (rd_data[64]) begin   // Tag word.
                check(rd_data[31:0] == 32'h32495343, "tag magic");
                check(cst == C_TAG || allow_trunc, "tag where data was expected");
                got_n      = rd_data[47:32];
                got_lost   = rd_data[63:48];
                words_left = (got_n + 7) / 8;
                got.delete();
                cst = C_DATA;
            end else begin
                for (int k = 0; k < 8; k++) got.push_back(rd_data[8*k +: 8]);
                words_left--;
                check(rd_data[65] == (words_left == 0), "eop on the last word only");
                if (words_left == 0) begin
                    cst = C_TAG;
                    if (rec_idx < exp_bytes.size()) begin
                        bit same = (exp_bytes[rec_idx].size() == got_n);
                        for (int k = 0; k < got_n && same; k++) if (got[k] !== exp_bytes[rec_idx][k]) same = 0;
                        for (int k = got_n; k < got.size(); k++) if (got[k] !== 8'h00) same = 0;
                        check(same, $sformatf("record %0d (N=%0d): content mismatch", rec_idx, got_n));
                        if (same) rec_ok++;
                    end
                    rec_idx++;
                end
            end
        end
    end

    initial begin
        repeat (4) @(posedge rx_clk); wrst = 1'b0;
        repeat (4) @(posedge clk);    rrst = 1'b0;
        repeat (20) @(posedge rx_clk);

        // 1. Every remainder of N mod 8: N = WC + 6 for long packets, N = 4 for short packets.
        send(8'h00, 16'd1, 1);                      // Frame start (N = 4).
        for (int wc = 8; wc <= 24; wc++) send(8'h2b, wc[15:0], 1);   // N = 14 .. 30.
        send(8'h37, 16'd4800, 1);                   // Optical black line, N = 4806.
        send(8'h2b, 16'd4800, 1);                   // Image line.
        send(8'h01, 16'd1, 1);                      // Frame end.
        repeat (3000) @(posedge clk);
        check(rec_idx == 21 && rec_ok == 21, $sformatf("21 records ok: got %0d / %0d", rec_ok, rec_idx));
        check(field(0, 32) == 21, $sformatf("pkts_ok = 21, got %0d", field(0, 32)));
        check(field(32, 16) == 0 && field(48, 16) == 0 && field(64, 16) == 0, "no loss");
        check(field(80, 16) == 0 && field(96, 16) == 0, "no sync or header error");

        // 2. Disabled: packets are ignored.
        en = 1'b0; repeat (4) @(posedge rx_clk);
        send(8'h2b, 16'd100, 0);
        repeat (500) @(posedge clk);
        check(rec_idx == 21, "disabled: nothing written");
        en = 1'b1; repeat (4) @(posedge rx_clk);

        // 3. A packet without the 0xB8 sync byte and an impossible length are counted, not written.
        begin
            @(posedge rx_clk); d0 <= 16'h2b00; d1 <= 16'h0000; d2 <= 16'h0000; d3 <= 16'h0000; vld <= 4'b1111;
            repeat (30) @(posedge rx_clk); vld <= 4'b0000; repeat (20) @(posedge rx_clk);
            check(field(80, 16) == 1, $sformatf("bad_sync = 1, got %0d", field(80, 16)));
            @(posedge rx_clk); d0 <= 16'h2bb8; d1 <= 16'hffb8; d2 <= 16'hffb8; d3 <= 16'h00b8; vld <= 4'b1111;   // WC = 65535.
            repeat (30) @(posedge rx_clk); vld <= 4'b0000; repeat (20) @(posedge rx_clk);
            check(field(96, 16) == 1, $sformatf("bad_hdr = 1, got %0d", field(96, 16)));
        end
        repeat (500) @(posedge clk);
        check(rec_idx == 21, "bad packets not written");

        // 4. The consumer stalls: the FIFO (512 words) fills, packets are dropped or cut, counters say so, and the
        // stream is parseable again afterwards (tag of the next record).
        clr_toggle = ~clr_toggle; repeat (6) @(posedge rx_clk);
        consumer_on = 1'b0;
        for (int i = 0; i < 4; i++) send(8'h2b, 16'd1200, 0, 22);   // 151 words each: the 4th does not fit.
        check(field(32, 16) + field(48, 16) >= 1, $sformatf("loss counted: drops %0d truncs %0d", field(32, 16), field(48, 16)));
        check(field(112, 16) > 450, $sformatf("fifo_hi near full: %0d", field(112, 16)));
        consumer_on = 1'b1;
        repeat (3000) @(posedge clk);
        begin
            int lost_before = field(32, 16) + field(48, 16);
            exp_bytes.delete();
            rec_idx = 0; rec_ok = 0; cst = C_TAG;
            send(8'h2b, 16'd333, 1);
            send(8'h01, 16'd2, 1);
            repeat (3000) @(posedge clk);
            check(rec_idx == 2 && rec_ok == 2, $sformatf("after the overflow: %0d/%0d records ok", rec_ok, rec_idx));
            check(got_lost == lost_before, $sformatf("tag carries the loss counter: %0d vs %0d", got_lost, lost_before));
        end

        // 5. The hardware drops the valid flag in the middle of a packet: counted, and where it happened is reported.
        clr_toggle = ~clr_toggle; repeat (6) @(posedge rx_clk);
        allow_trunc = 1'b1;
        send(8'h2b, 16'd1200, 0, 22, 100);
        repeat (500) @(posedge clk);
        check(field(64, 16) == 1, $sformatf("shorts = 1, got %0d", field(64, 16)));
        check(field(161, 14) >= 98 && field(161, 14) <= 101, $sformatf("cut at word ~100, got %0d", field(161, 14)));
        check(field(175, 6) == 6'h2b, $sformatf("cut data type 0x2b, got %0x", field(175, 6)));
        check(field(181, 4) == 4'b0000, $sformatf("lane valid flags at the cut, got %b", field(181, 4)));
        send(8'h01, 16'd1, 0);                      // The converter is usable again.
        repeat (500) @(posedge clk);
        check(field(0, 32) == 1 && field(64, 16) == 1, $sformatf("next packet converted: ok %0d shorts %0d", field(0, 32), field(64, 16)));

        if (errors == 0) $display("PASS: tb_csi2_stream");
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #200_000_000; $display("FAIL: timeout"); $finish; end

endmodule
