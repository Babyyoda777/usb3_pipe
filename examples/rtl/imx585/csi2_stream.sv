// CSI-2 packets of the hard D-PHY receiver -> records in a FIFO (rx_clk domain).
//
// Input: the aligned lane data, 16 bits per lane per clock, vld[3:0]. The hard block leaves the 0xB8
// sync byte as the first byte of every lane (low byte of the first word), so the lane byte streams
// are offset by one byte: the packet header is in the high bytes of the first beat. Byte i of a
// packet is on lane i%4; with the sync byte dropped, packet word j (8 bytes) is
//
//     {lo3(j+1), lo2(j+1), lo1(j+1), lo0(j+1), hi3(j), hi2(j), hi1(j), hi0(j)}
//
// (lo/hi: low/high byte of the 16-bit lane word of beat j or j+1). The valid flag of the block does NOT
// fall at the end of a packet (it falls with the receiver reset, after the drain time): the length
// comes from the header, N = 4 bytes for a short packet (data type < 0x10), word count + 6 otherwise
// (header 4, payload, CRC 2).
//
// Output records (FIFO word = {eop, tag, 64-bit data}, 72 bits with the unused ones 0):
//   tag word   {lost[15:0], N[15:0], 0x32495343 ("CSI2")}, lost = packets dropped or cut so far.
//   data words ceil(N/8) words, packet bytes little endian, bytes after N zeroed, eop on the last.
//
// No back pressure on the sensor: when the FIFO has fewer than MIN_FREE free entries at the start of
// a packet, the whole packet is dropped (counted); when it fills up in the middle of a packet, the
// rest is discarded (counted, the record then has fewer words than N says: the tag of the next
// record tells the reader where to resynchronise).

module csi2_stream #(
    parameter AW       = 9,
    parameter MIN_FREE = 16,
    parameter [31:0] MAGIC = 32'h32495343,
    parameter SW       = 192
) (
    input  logic          rx_clk,
    input  logic          en,            // Asynchronous.
    input  logic          clr_toggle,    // Asynchronous: a change clears the counters.

    input  logic [15:0]   d0, d1, d2, d3,
    input  logic [3:0]    vld,

    output logic          fifo_wr_en,
    output logic [71:0]   fifo_wr_data,
    input  logic [AW:0]   fifo_used,

    output logic [SW-1:0] sstat
);

    localparam [AW:0] DEPTH = 1 << AW;

    // Synchronizers and input registers --------------------------------------------------------------
    logic [1:0]  en_s = 2'b00, clr_s = 2'b00;
    logic        clr_q = 1'b0;
    logic [15:0] q0 = '0, q1 = '0, q2 = '0, q3 = '0;
    logic [3:0]  qv = '0;
    logic        prev_all = 1'b0;

    wire en_r    = en_s[1];
    wire clr     = clr_s[1] ^ clr_q;
    wire all_vld = &qv;
    wire start   = all_vld & ~prev_all;

    typedef enum logic [1:0] {S_WAIT, S_RUN, S_TAIL, S_SKIP} state_t;
    state_t state = S_WAIT;

    // Packet state -----------------------------------------------------------------------------------
    logic [13:0] last_j;        // Index of the last data word.
    logic [13:0] j;             // Index of the next data word to emit.
    logic [3:0]  tail;          // Valid bytes of the last word (1..8).
    logic [15:0] n_bytes;
    logic [31:0] hi_prev;       // {hi3, hi2, hi1, hi0} of the previous beat.
    logic [31:0] tail_data;     // Bytes of the last word when it has 4 bytes or fewer.

    // Counters.
    logic [31:0] pkts_ok = '0, words = '0;
    logic [15:0] drops = '0, truncs = '0, shorts = '0, bad_sync = '0, bad_hdr = '0, fifo_hi = '0;
    logic [5:0]  cur_dt = '0;           // Data type of the packet being converted.
    logic [13:0] cut_j = '0;            // Last cut by the hardware: word index reached,
    logic [5:0]  cut_dt = '0;           // data type,
    logic [3:0]  cut_vld = '0;          // and valid flags of the lanes when it happened.
    wire  [15:0] lost = drops + truncs + shorts;

    // Header decoding (beat 0).
    wire [7:0]  di        = q0[15:8];
    wire [15:0] wc        = {q2[15:8], q1[15:8]};
    wire        is_short  = (di[5:0] < 6'h10);
    wire [16:0] n_full    = {1'b0, wc} + 17'd6;
    wire [16:0] n_all     = is_short ? 17'd4 : n_full;
    wire        hdr_bad   = n_all[16] | (n_all[15:0] > 16'd16384);
    wire [16:0] n_m1      = n_all - 17'd1;
    wire [13:0] words_m1  = n_m1[16:3];                    // ceil(N/8) - 1.
    wire [3:0]  tail_n    = {1'b0, n_m1[2:0]} + 4'd1;      // ((N-1) % 8) + 1.
    wire        sync_ok   = (q0[7:0] == 8'hb8) && (q1[7:0] == 8'hb8) && (q2[7:0] == 8'hb8) && (q3[7:0] == 8'hb8);
    wire        room_start = (fifo_used + MIN_FREE) <= DEPTH;
    wire        can_write  = (fifo_used + 3) <= DEPTH;     // used lags and wr_en is registered.

    wire [31:0] lo_cur = {q3[7:0], q2[7:0], q1[7:0], q0[7:0]};
    wire [31:0] hi_cur = {q3[15:8], q2[15:8], q1[15:8], q0[15:8]};

    function automatic logic [63:0] mask64(input logic [3:0] valid_bytes, input logic [63:0] d);
        logic [63:0] m;
        m = (valid_bytes >= 4'd8) ? '1 : ((64'd1 << (8 * valid_bytes)) - 64'd1);
        return d & m;
    endfunction

    always_ff @(posedge rx_clk) begin
        {en_s} <= {en_s[0], en};
        clr_s  <= {clr_s[0], clr_toggle};
        clr_q  <= clr_s[1];
        q0 <= d0; q1 <= d1; q2 <= d2; q3 <= d3; qv <= vld;
        prev_all <= all_vld;

        fifo_wr_en <= 1'b0;
        if (fifo_used > fifo_hi[AW:0]) fifo_hi <= {{(15-AW){1'b0}}, fifo_used};

        if (!en_r) begin
            state <= S_WAIT;
        end else begin
            case (state)
                S_WAIT: begin
                    if (start) begin
                        if (!sync_ok) begin
                            bad_sync <= bad_sync + 16'd1;
                            state    <= S_SKIP;
                        end else if (hdr_bad) begin
                            bad_hdr  <= bad_hdr + 16'd1;
                            state    <= S_SKIP;
                        end else if (!room_start) begin
                            drops    <= drops + 16'd1;
                            state    <= S_SKIP;
                        end else begin
                            // Tag word.
                            fifo_wr_en   <= 1'b1;
                            fifo_wr_data <= {6'd0, 1'b0, 1'b1, lost, n_all[15:0], MAGIC};
                            words        <= words + 32'd1;
                            n_bytes      <= n_all[15:0];
                            cur_dt       <= di[5:0];
                            last_j       <= words_m1;
                            tail         <= tail_n;
                            j            <= 14'd0;
                            hi_prev      <= hi_cur;
                            if (words_m1 == 14'd0 && tail_n <= 4'd4) begin
                                tail_data <= hi_cur;
                                state     <= S_TAIL;           // 4-byte packet (short): one word, next cycle.
                            end else
                                state <= S_RUN;
                        end
                    end
                end

                S_RUN: begin
                    if (!all_vld) begin                        // Cut short by the hardware: leave it.
                        shorts  <= shorts + 16'd1;
                        cut_j   <= j;
                        cut_dt  <= cur_dt;
                        cut_vld <= qv;
                        state   <= S_SKIP;
                    end else if (!can_write) begin
                        truncs <= truncs + 16'd1;
                        state  <= S_SKIP;
                    end else begin
                        hi_prev      <= hi_cur;
                        fifo_wr_en   <= 1'b1;
                        words        <= words + 32'd1;
                        if (tail <= 4'd4 && (j + 14'd1 == last_j)) begin
                            fifo_wr_data <= {6'd0, 1'b0, 1'b0, lo_cur, hi_prev};   // Full word, the last one follows.
                            tail_data    <= hi_cur;
                            state        <= S_TAIL;
                        end else if (j < last_j) begin
                            fifo_wr_data <= {6'd0, 1'b0, 1'b0, lo_cur, hi_prev};
                            j            <= j + 14'd1;
                        end else begin                                              // Last word, 5..8 bytes.
                            fifo_wr_data <= {6'd0, 1'b1, 1'b0, mask64(tail, {lo_cur, hi_prev})};
                            pkts_ok      <= pkts_ok + 32'd1;
                            state        <= S_SKIP;
                        end
                    end
                end

                S_TAIL: begin
                    if (!can_write) begin
                        truncs <= truncs + 16'd1;
                    end else begin
                        fifo_wr_en   <= 1'b1;
                        fifo_wr_data <= {6'd0, 1'b1, 1'b0, mask64(tail, {32'd0, tail_data})};
                        words        <= words + 32'd1;
                        pkts_ok      <= pkts_ok + 32'd1;
                    end
                    state <= S_SKIP;
                end

                S_SKIP: begin
                    if (!all_vld) state <= S_WAIT;
                end

                default: state <= S_WAIT;
            endcase
        end

        if (clr) begin
            pkts_ok <= '0; words <= '0; drops <= '0; truncs <= '0; shorts <= '0; bad_sync <= '0;
            bad_hdr <= '0; fifo_hi <= '0; cut_j <= '0; cut_dt <= '0; cut_vld <= '0;
        end
    end

    //   [31:0]    pkts_ok     records completed.     [47:32]   drops      packets dropped at their start.
    //   [63:48]   truncs      packets cut (FIFO full). [79:64]  shorts     packets cut by the hardware.
    //   [95:80]   bad_sync    first beat without 0xB8. [111:96] bad_hdr    impossible length.
    //   [127:112] fifo_hi     highest FIFO use.       [159:128] words      words written.
    //   [160]     enabled (as seen in rx_clk).
    //   [184:161] last cut by the hardware: {valid flags of the lanes [23:20], data type [19:14], word index [13:0]}.
    assign sstat = {7'd0, cut_vld, cut_dt, cut_j, en_r, words, fifo_hi, bad_hdr, bad_sync, shorts, truncs, drops, pkts_ok};

endmodule
