`timescale 1ns/1ps

// Testbench: csi2_probe and cdc_snapshot, with CSI-2 packets spread over 4 lanes of 16 bits.

module tb_csi2_probe;

    logic rx_clk = 1'b0;
    always #11.111 rx_clk = ~rx_clk;     // 45MHz (720Mbps/lane, 16 bits).
    logic sys_clk = 1'b0;
    always #8 sys_clk = ~sys_clk;        // 62.5MHz.

    logic [15:0] d0 = 0, d1 = 0, d2 = 0, d3 = 0;
    logic [3:0]  vld = 4'b0000;
    logic        clr_toggle = 1'b0;

    wire [351:0] stat;
    wire [351:0] snap;
    wire         snap_upd;

    csi2_probe probe (.rx_clk(rx_clk), .d0(d0), .d1(d1), .d2(d2), .d3(d3), .vld(vld), .clr_toggle(clr_toggle), .stat(stat));
    cdc_snapshot #(.W(352)) cdc (.src_clk(rx_clk), .src_data(stat), .dst_clk(sys_clk), .dst_data(snap), .dst_update(snap_upd));

    int errors = 0;

    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    function automatic logic [7:0] ecc_dummy(input logic [7:0] di, input logic [15:0] wc);
        return di ^ wc[7:0] ^ wc[15:8];
    endfunction

    // A packet (4-byte header, payload, 2-byte CRC) is spread byte by byte over the 4 lanes; each lane
    // byte stream (optionally preceded by the 0xB8 sync byte) is packed into 16-bit words, first byte in
    // time = low byte.
    logic [7:0] ls [0:3][0:2200];

    task automatic send(input logic [7:0] di, input logic [15:0] wc, input int payload_bytes, input bit sync_kept);
        logic [7:0] b [0:8191];
        int n, per_lane, len, words;
        n = 0;
        b[n++] = di; b[n++] = wc[7:0]; b[n++] = wc[15:8]; b[n++] = ecc_dummy(di, wc);
        if (di == 8'h2b) begin
            for (int i = 0; i < payload_bytes; i++) b[n++] = i[7:0];
            b[n++] = 8'hc1; b[n++] = 8'hc2;           // CRC.
        end
        while (n % 4 != 0) b[n++] = 8'h00;
        per_lane = n / 4;
        len      = per_lane + (sync_kept ? 1 : 0);
        if (len % 2) len++;
        words    = len / 2;
        for (int l = 0; l < 4; l++) begin
            for (int i = 0; i < len; i++) ls[l][i] = 8'h00;
            for (int i = 0; i < per_lane; i++) ls[l][i + (sync_kept ? 1 : 0)] = b[4*i + l];
            if (sync_kept) ls[l][0] = 8'hb8;
        end
        for (int w = 0; w < words; w++) begin
            @(posedge rx_clk);
            d0 <= {ls[0][2*w+1], ls[0][2*w]}; d1 <= {ls[1][2*w+1], ls[1][2*w]};
            d2 <= {ls[2][2*w+1], ls[2][2*w]}; d3 <= {ls[3][2*w+1], ls[3][2*w]};
            vld <= 4'b1111;
        end
        @(posedge rx_clk);
        vld <= 4'b0000; d0 <= 0; d1 <= 0; d2 <= 0; d3 <= 0;
        repeat (6) @(posedge rx_clk);
    endtask

    // Variant A: no sync byte in the data, header at [7:0] / [15:8] pairs (time order low byte first).
    task automatic frame_a(input int lines);
        send(8'h00, 16'd1, 0, 0);               // Frame start.
        send(8'h37, 16'd4800, 0, 0);            // A packet of another type (e.g. optical black lines).
        for (int l = 0; l < lines; l++) send(8'h2b, 16'd4800, 64, 0);
        send(8'h01, 16'd1, 0, 0);               // Frame end.
    endtask

    // Variant B: the sync byte kept as the first (low) byte, header bytes in the high byte.
    task automatic frame_b(input int lines);
        send(8'h00, 16'd2, 0, 1);
        for (int l = 0; l < lines; l++) send(8'h2b, 16'd4800, 64, 1);
        send(8'h01, 16'd2, 0, 1);
    endtask

    function automatic logic [31:0] f_cycles(input logic [351:0] s); return s[31:0];    endfunction
    function automatic logic [31:0] f_bursts(input logic [351:0] s); return s[63:32];   endfunction
    function automatic logic [15:0] f_fs(input logic [351:0] s);     return s[79:64];   endfunction
    function automatic logic [15:0] f_fe(input logic [351:0] s);     return s[95:80];   endfunction
    function automatic logic [15:0] f_lines(input logic [351:0] s);  return s[111:96];  endfunction
    function automatic logic [15:0] f_other(input logic [351:0] s);  return s[127:112]; endfunction
    function automatic logic [15:0] f_wc(input logic [351:0] s);     return s[207:192]; endfunction
    function automatic logic [15:0] f_beats(input logic [351:0] s);  return s[223:208]; endfunction
    function automatic logic        f_selb(input logic [351:0] s);   return s[272];     endfunction

    initial begin
        repeat (20) @(posedge rx_clk);

        frame_a(3);
        repeat (20) @(posedge sys_clk);
        check(f_bursts(snap) == 6, $sformatf("A: 6 bursts, got %0d", f_bursts(snap)));
        check(f_fs(snap) == 1 && f_fe(snap) == 1, $sformatf("A: fs=%0d fe=%0d", f_fs(snap), f_fe(snap)));
        check(f_lines(snap) == 3, $sformatf("A: 3 lines, got %0d", f_lines(snap)));
        check(f_other(snap) == 1, $sformatf("A: 1 other packet, got %0d", f_other(snap)));
        check(snap[351:288] == 64'h0000_0000_0000_c037 || snap[303:288] == 16'hc037 || snap[295:288] == 8'h37, $sformatf("A: other_beat holds DI 0x37: %016x", snap[351:288]));
        check(f_wc(snap) == 16'd4800, $sformatf("A: word count 4800, got %0d", f_wc(snap)));
        check(!f_selb(snap), "A: position A");
        check(f_beats(snap) == 1, $sformatf("A: last burst (FE) is 1 beat, got %0d", f_beats(snap)));

        // Clear (toggle), then variant B.
        clr_toggle = ~clr_toggle;
        repeat (20) @(posedge sys_clk);
        check(f_bursts(snap) == 0 && f_lines(snap) == 0, "cleared");

        frame_b(2);
        repeat (20) @(posedge sys_clk);
        check(f_bursts(snap) == 4, $sformatf("B: 4 bursts, got %0d", f_bursts(snap)));
        check(f_fs(snap) == 1 && f_fe(snap) == 1 && f_lines(snap) == 2, $sformatf("B: fs=%0d lines=%0d fe=%0d", f_fs(snap), f_lines(snap), f_fe(snap)));
        check(f_wc(snap) == 16'd4800, $sformatf("B: word count 4800, got %0d", f_wc(snap)));
        check(f_selb(snap), "B: position B");
        check(f_cycles(snap) != 0, "rx cycles counted");

        // Skew counter: only lane 0 valid for a while.
        @(posedge rx_clk); vld <= 4'b0001; repeat (5) @(posedge rx_clk); vld <= 4'b0000;
        repeat (20) @(posedge sys_clk);
        check(snap[239:224] == 16'd5, $sformatf("skew counts 5, got %0d", snap[239:224]));

        if (errors == 0) $display("PASS: tb_csi2_probe");
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #20_000_000; $display("FAIL: timeout"); $finish; end

endmodule
