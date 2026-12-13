// CSI-2 probe on the aligned D-PHY lane outputs (rx_clk_o domain, 16 bits per lane).
//
// Does not reassemble the image: it proves that the link works. For each high-speed burst (all four
// lanes valid) it looks at the first 64-bit beat, decodes the CSI-2 packet header and counts packet
// types: frame start (0x00), frame end (0x01), RAW10 long packets (0x2B), others.
//
// The hard aligner may leave the 0xB8 sync byte as the first byte of every lane (it does on the
// GW5AT-15: the first beat is {DI, 0xB8}, {WC lo, 0xB8}, {WC hi, 0xB8}, {ECC, 0xB8}). When all four
// lanes carry 0xB8 in the low byte, the packet header is in the high bytes (position B), otherwise
// in the low bytes (position A). The raw first beat of the last burst, and of the last packet that
// is not RAW10, are kept so that the byte order can be checked by hand.
//
// Output `stat` is a packed snapshot of the counters (see the field list below); sys reads it
// through cdc_snapshot.

module csi2_probe #(
    parameter STAT_W = 352
) (
    input  logic        rx_clk,

    input  logic [15:0] d0, d1, d2, d3,
    input  logic [3:0]  vld,

    input  logic        clr_toggle,    // Asynchronous: a change clears the counters.

    output logic [STAT_W-1:0] stat
);

    // stat fields.
    //   [31:0]    rx_cycles    rx_clk cycles since clear.
    //   [63:32]   bursts       all-lane high-speed bursts.
    //   [79:64]   fs           frame starts (DT 0x00).
    //   [95:80]   fe           frame ends (DT 0x01).
    //   [111:96]  lines        RAW10 long packets (DT 0x2B).
    //   [127:112] other        other packets.
    //   [191:128] first_beat   {d3, d2, d1, d0} of the first beat of the last burst.
    //   [207:192] last_wc      word count of the last RAW10 packet.
    //   [223:208] last_beats   beats of the last burst (valid stays high until the receiver reset: includes the drain).
    //   [239:224] skew         cycles with some but not all lanes valid.
    //   [255:240] known_a      bursts whose DI at position A is a known type.
    //   [271:256] known_b      same for position B.
    //   [272]     sel_b        the last burst was decoded at position B.
    //   [287:273] reserved (0).
    //   [351:288] other_beat   {d3, d2, d1, d0} of the first beat of the last non-RAW10 packet.

    logic [1:0]  clr_s = 2'b00;
    logic        clr_q = 1'b0;
    logic        clr;

    logic [31:0] rx_cycles = '0, bursts = '0;
    logic [15:0] fs = '0, fe = '0, lines = '0, other = '0;
    logic [63:0] first_beat = '0, other_beat = '0;
    logic [15:0] last_wc = '0, last_beats = '0, beats = '0, skew = '0, known_a = '0, known_b = '0;
    logic        sel_b = 1'b0;
    logic        prev_all = 1'b0;

    wire all_vld = &vld;
    wire any_vld = |vld;
    wire start   = all_vld & ~prev_all;
    wire endb    = ~all_vld & prev_all;

    // Known data types at the two positions.
    wire [5:0] dt_a = d0[5:0];
    wire [5:0] dt_b = d0[13:8];
    wire       ok_a = (dt_a == 6'h00) || (dt_a == 6'h01) || (dt_a == 6'h2b);
    wire       ok_b = (dt_b == 6'h00) || (dt_b == 6'h01) || (dt_b == 6'h2b);

    wire        use_b = (d0[7:0] == 8'hb8) & (d1[7:0] == 8'hb8) & (d2[7:0] == 8'hb8) & (d3[7:0] == 8'hb8);
    wire [5:0]  dt = use_b ? dt_b : dt_a;
    wire [15:0] wc = use_b ? {d2[15:8], d1[15:8]} : {d2[7:0], d1[7:0]};

    always_ff @(posedge rx_clk) begin
        clr_s <= {clr_s[0], clr_toggle};
        clr_q <= clr_s[1];
        clr   <= clr_s[1] ^ clr_q;

        prev_all  <= all_vld;
        rx_cycles <= rx_cycles + 32'd1;

        if (all_vld) beats <= beats + 16'd1;
        else         beats <= 16'd0;

        if (any_vld && !all_vld) skew <= skew + 16'd1;

        if (endb) last_beats <= beats;

        if (start) begin
            first_beat <= {d3, d2, d1, d0};
            bursts     <= bursts + 32'd1;
            if (ok_a) known_a <= known_a + 16'd1;
            if (ok_b) known_b <= known_b + 16'd1;
            sel_b <= use_b;
            case (dt)
                6'h00:   fs <= fs + 16'd1;
                6'h01:   fe <= fe + 16'd1;
                6'h2b: begin
                    lines   <= lines + 16'd1;
                    last_wc <= wc;
                end
                default: begin
                    other      <= other + 16'd1;
                    other_beat <= {d3, d2, d1, d0};
                end
            endcase
        end

        if (clr) begin
            rx_cycles <= '0; bursts <= '0; fs <= '0; fe <= '0; lines <= '0; other <= '0;
            first_beat <= '0; other_beat <= '0; last_wc <= '0; last_beats <= '0; skew <= '0; known_a <= '0;
            known_b <= '0; sel_b <= 1'b0;
        end
    end

    assign stat = {other_beat, 15'd0, sel_b, known_b, known_a, skew, last_beats, last_wc, first_beat,
                   other, lines, fe, fs, bursts, rx_cycles};

endmodule
