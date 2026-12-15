// IMX585 / Gowin hard MIPI D-PHY bring-up core: everything except the pads and the D-PHY primitive.
//
// Host interface (the Bulk endpoints of the `bulk_user` example, DW = 64, sys clock):
//
//   Bulk OUT: one 64-bit word = one command {arg16[47:32], data[31:24], addr[23:8], op[7:0]}:
//     0x01 I2C write (addr, data)      0x02 I2C read (addr)      0x03 sensor init (ROM)
//     0x04 stream on                   0x05 stream off
//     0x10 clear the receive counters  0x11 lane settle time = arg16[7:0] (200MHz cycles)
//     0x14 lane drain time = arg16[7:0] (200MHz cycles the receiver reset stays released after LP-11)
//     0x12 mDRP write (addr[7:0], data) 0x13 mDRP read (addr[7:0])
//     0x30 image stream on (arg16[0] = 1) / off (0)
//     0x20 send a status record
//   Bulk IN: a 128-byte status record (16 words, one USB packet) per 0x20 command:
//     w0  "CAM1" (low 32 bits), record number (high 32 bits)
//     w1  flags [0] usb_ready [1] usb_u0 [2] init_done [3] last command NACK [4] I2C busy
//             [5] D-PHY byte clock alive [6] mDRP present [7] mDRP status valid
//         [15:8] last I2C read data, [23:16] last mDRP read data, [39:24] I2C NACK count,
//         [49:40] init ROM index, [57:50] lane settle
//     w2,w3  lanes {ck, d3, d2, d1, d0}: 19 bits each = {bursts[15:0], active, lp_p, lp_n};
//            w3[63:40]: last packet cut by the hardware {lane valid flags, data type, word index}
//     w4  mDRP status registers 0x5e [7:0], 0x5f [15:8], 0x60 [23:16] (last poll),
//         the same OR-ed since the last clear [55:32] (sticky: aligned at least once, errors)
//     w5..w9 CSI-2 probe counters (see csi2_probe.sv, 288 bits)
//     w10 sys clock cycles since reset (with the probe's rx_cycles gives the byte clock frequency)
//     w11 commands executed (low 32 bits), last opcode [39:32], lane drain [47:40]
//     w12 first beat of the last non-RAW10 packet (csi2_probe other_beat)
//   The record is not an atomic snapshot (the words are read while the counters run).
//
//   With the image stream on (command 0x30), the CSI-2 packets are also sent on Bulk IN, as records
//   (csi2_stream.sv: a tag word {lost, N, "CSI2"}, then the N bytes of the packet padded to 8) in
//   the same byte stream as the status records. The stream is cut into 1024-byte USB packets
//   (tx_last every 128 words), a status record is only inserted between two image records. Status
//   words: w1 [63] stream seen enabled by the byte-clock side, [62] stream enabled;
//   w13 {words written [63:32], records completed [31:0]}; w14 {bad sync [63:48], cut by the hardware
//   [47:32], cut by a full FIFO [31:16], dropped [15:0]}; w15 {words sent [63:34], FIFO high-water
//   [31:16], bad header [15:0]}.
//
// Clock domains: clk (sys), clk_fast (200MHz: lane control, needs a fast reaction to LP-00),
// rx_clk (D-PHY byte clock, only present while the sensor streams). Crossings go through
// cdc_snapshot (multi-bit) or 2-flop synchronizers (quasi-static).

module camera_core #(
    parameter DW        = 64,
    parameter CLK_HZ    = 62_500_000,
    parameter I2C_HZ    = 100_000,
    parameter WITH_MDRP = 1,
    parameter FIFO_AW   = 9
) (
    input  logic            clk,
    input  logic            rst,
    input  logic            clk_fast,

    // USB.
    input  logic            usb_ready,
    input  logic            usb_u0,
    output logic            tx_valid,
    input  logic            tx_ready,
    output logic [DW-1:0]   tx_data,
    output logic [DW/8-1:0] tx_be,
    output logic            tx_last,
    input  logic            rx_valid,
    output logic            rx_ready,
    input  logic [DW-1:0]   rx_data,

    // Sensor I2C (open drain).
    output logic            scl_oe,
    output logic            sda_oe,
    input  logic            sda_i,

    // D-PHY fabric signals. Lane index: 0..3 data lanes, 4 clock lane.
    input  logic [4:0]      lp_p,
    input  logic [4:0]      lp_n,
    output logic [4:0]      hsrx_odten,
    output logic            rx_drst_n,
    input  logic            rx_clk,
    input  logic [15:0]     d0, d1, d2, d3,
    input  logic [3:0]      vld,

    // D-PHY mDRP.
    output logic            mdrp_inc,
    output logic [1:0]      mdrp_op,
    output logic [7:0]      mdrp_wdata,
    input  logic [7:0]      mdrp_rdata
);

    // DW must be 64 (the status record is built from 64-bit words).

    localparam [7:0] OP_I2C_WR = 8'h01, OP_I2C_RD = 8'h02, OP_INIT = 8'h03, OP_ON = 8'h04, OP_OFF = 8'h05,
                     OP_CLEAR = 8'h10, OP_SETTLE = 8'h11, OP_DRAIN = 8'h14, OP_MDRP_WR = 8'h12, OP_MDRP_RD = 8'h13,
                     OP_REPORT = 8'h20, OP_STREAM = 8'h30;

    // Command intake --------------------------------------------------------------------------------

    typedef enum logic [2:0] {C_IDLE, C_I2C, C_I2C_WAIT, C_MDRP, C_MDRP_WAIT, C_REPORT} cstate_t;

    cstate_t     cstate;
    logic [63:0] cmd;
    logic [31:0] cmd_count;
    logic [7:0]  last_op;
    logic        rec_req;
    logic        stream_en;
    logic        flush_req;
    logic        m_host_req;
    wire  [7:0]  c_op   = cmd[7:0];
    wire  [15:0] c_addr = cmd[23:8];
    wire  [7:0]  c_data = cmd[31:24];
    wire  [15:0] c_arg  = cmd[47:32];

    assign rx_ready = (cstate == C_IDLE);

    // Sensor control --------------------------------------------------------------------------------

    logic        i2c_cmd_valid;
    wire         i2c_cmd_ready, i2c_res_valid, i2c_res_nack, init_done;
    logic [2:0]  i2c_cmd_op;
    wire  [7:0]  i2c_rd_data;
    wire  [9:0]  init_idx;
    wire  [15:0] nack_count;
    logic        last_nack;
    logic [7:0]  last_i2c_rd;

    imx585_ctrl #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) sensor (
        .clk(clk), .rst(rst),
        .cmd_valid(i2c_cmd_valid), .cmd_ready(i2c_cmd_ready), .cmd_op(i2c_cmd_op),
        .cmd_addr(c_addr), .cmd_data(c_data),
        .res_valid(i2c_res_valid), .res_nack(i2c_res_nack), .rd_data(i2c_rd_data),
        .init_done(init_done), .init_idx(init_idx), .nack_count(nack_count),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .sda_i(sda_i)
    );

    // mDRP: host accesses and a background poll of the status registers 0x5e..0x60 ---------------------

    logic        m_wr, m_rd;
    logic [7:0]  m_addr, m_wdata;
    wire  [7:0]  m_rdata;
    wire         m_done;
    logic [7:0]  mdrp_last_rd;
    logic [7:0]  mdrp_st [0:2];
    logic [7:0]  mdrp_or [0:2];
    logic        clr_pulse;
    logic        mdrp_st_valid;
    logic        m_host_pend, m_host_wr, m_host_done;
    logic [1:0]  poll_idx;
    logic [15:0] poll_timer;
    logic        m_busy, m_is_host;
    logic [2:0]  m_gap;      // The controller only takes a request in its LOCK_DATA state.

    generate if (WITH_MDRP) begin : g_mdrp
        mDRP_Controller mdrp (
            .mdrp_inc(mdrp_inc), .mdrp_op(mdrp_op), .mdrp_wdata(mdrp_wdata), .rdata(m_rdata),
            .config_done(m_done), .clk(clk), .rst_n(~rst), .wr(m_wr), .rd(m_rd),
            .addr(m_addr), .wdata(m_wdata), .mdrp_rdata(mdrp_rdata)
        );
    end else begin : g_no_mdrp
        assign mdrp_inc   = 1'b0;
        assign mdrp_op    = 2'b00;
        assign mdrp_wdata = 8'd0;
        assign m_rdata    = 8'd0;
        assign m_done     = 1'b0;
    end endgenerate

    always_ff @(posedge clk) begin
        m_wr        <= 1'b0;
        m_rd        <= 1'b0;
        m_host_done <= 1'b0;
        if (rst) begin
            m_busy        <= 1'b0;
            m_is_host     <= 1'b0;
            m_gap         <= 3'd7;
            poll_idx      <= 2'd0;
            poll_timer    <= 16'd0;
            mdrp_st_valid <= 1'b0;
            mdrp_last_rd  <= 8'd0;
            m_host_pend   <= 1'b0;
            mdrp_st[0]    <= 8'd0;
            mdrp_st[1]    <= 8'd0;
            mdrp_st[2]    <= 8'd0;
            mdrp_or[0]    <= 8'd0;
            mdrp_or[1]    <= 8'd0;
            mdrp_or[2]    <= 8'd0;
        end else begin
            if (clr_pulse) begin
                mdrp_or[0] <= 8'd0;
                mdrp_or[1] <= 8'd0;
                mdrp_or[2] <= 8'd0;
            end
            if (m_host_req) m_host_pend <= 1'b1;
            if (WITH_MDRP != 0) begin
                poll_timer <= poll_timer + 16'd1;
                if (m_gap != 3'd0) m_gap <= m_gap - 3'd1;
                if (!m_busy) begin
                    if (m_gap == 3'd0 && m_host_pend) begin
                        m_busy      <= 1'b1;
                        m_is_host   <= 1'b1;
                        m_host_pend <= 1'b0;
                        m_addr      <= c_addr[7:0];
                        m_wdata     <= c_data;
                        m_wr        <= m_host_wr;
                        m_rd        <= ~m_host_wr;
                    end else if (m_gap == 3'd0 && poll_timer == 16'hffff) begin
                        m_busy    <= 1'b1;
                        m_is_host <= 1'b0;
                        m_addr    <= 8'h5e + {6'd0, poll_idx};
                        m_wr      <= 1'b0;
                        m_rd      <= 1'b1;
                    end
                end else if (m_done) begin
                    m_busy <= 1'b0;
                    m_gap  <= 3'd7;
                    if (m_is_host) begin
                        mdrp_last_rd <= m_rdata;
                        m_host_done  <= 1'b1;
                    end else begin
                        mdrp_st[poll_idx] <= m_rdata;
                        mdrp_or[poll_idx] <= (clr_pulse ? 8'd0 : mdrp_or[poll_idx]) | m_rdata;
                        poll_idx          <= (poll_idx == 2'd2) ? 2'd0 : poll_idx + 2'd1;
                        mdrp_st_valid     <= 1'b1;
                    end
                end
            end
        end
    end

    // Lane control (clk_fast) -------------------------------------------------------------------------

    logic [7:0]  settle_sys, drain_sys;
    logic [7:0]  settle_f0, settle_f1, drain_f0, drain_f1;
    logic [1:0]  rst_f;
    logic [4:0]  odten, lane_active, lane_busy;
    logic [4:0]  drst_n;
    logic [1:0]  lane_lp [0:4];
    logic [15:0] lane_bursts [0:4];

    always_ff @(posedge clk_fast) begin
        {settle_f1, settle_f0} <= {settle_f0, settle_sys};
        {drain_f1, drain_f0}   <= {drain_f0, drain_sys};
        rst_f <= {rst_f[0], rst};
    end

    genvar i;
    generate
        for (i = 0; i < 5; i++) begin : g_lane
            dphy_lane_ctl lane (
                .clk(clk_fast), .rst(rst_f[1]), .settle(settle_f1), .drain(drain_f1),
                .force_arm((i == 4) ? (|lane_busy[3:0]) : 1'b0),
                .lp_p(lp_p[i]), .lp_n(lp_n[i]),
                .hsrx_odten(odten[i]), .rx_drst_n(drst_n[i]),
                .lp_state(lane_lp[i]), .active(lane_active[i]), .busy(lane_busy[i]), .bursts(lane_bursts[i])
            );
        end
    endgenerate

    assign hsrx_odten = odten;

    // One reset input for the whole receiver: released when every data lane that is in a burst has
    // released its own, held while no data lane is.
    wire [3:0] dl_active = lane_busy[3:0];
    wire [3:0] dl_drst_n = drst_n[3:0];
    // (dl_active: lanes not idle.) The reset is released when every busy lane released its own, and it is
    // not asserted again while a lane is busy: a lane that starts a few hundred ns after the others must not
    // reset the packet already flowing on them.
    always_ff @(posedge clk_fast) begin
        if (!(|dl_active))
            rx_drst_n <= 1'b0;
        else if (&(dl_drst_n | ~dl_active))
            rx_drst_n <= 1'b1;
    end

    logic [95:0] lanes_fast;
    always_comb begin
        lanes_fast = '0;
        for (int l = 0; l < 5; l++)
            lanes_fast[19*l +: 19] = {lane_bursts[l], lane_active[l], lane_lp[l]};
    end

    logic [95:0] lanes_sys;
    cdc_snapshot #(.W(96)) cdc_lanes (
        .src_clk(clk_fast), .src_data(lanes_fast),
        .dst_clk(clk), .dst_data(lanes_sys), .dst_update(/* unused */)
    );

    // Receive side (rx_clk) ---------------------------------------------------------------------------

    logic         clr_toggle;
    wire  [351:0] stat_rx;
    logic [351:0] stat_sys;
    logic         stat_upd;
    logic [15:0]  alive_cnt;

    csi2_probe probe (
        .rx_clk(rx_clk), .d0(d0), .d1(d1), .d2(d2), .d3(d3), .vld(vld),
        .clr_toggle(clr_toggle), .stat(stat_rx)
    );

    cdc_snapshot #(.W(352)) cdc_stat (
        .src_clk(rx_clk), .src_data(stat_rx),
        .dst_clk(clk), .dst_data(stat_sys), .dst_update(stat_upd)
    );

    always_ff @(posedge clk) begin
        if (rst)           alive_cnt <= 16'd0;
        else if (stat_upd) alive_cnt <= 16'd62500;          // About 1ms at 62.5MHz.
        else if (alive_cnt != 0) alive_cnt <= alive_cnt - 16'd1;
    end

    // Image path (rx_clk -> FIFO -> sys) ------------------------------------------------------------------

    wire          img_wr_en;
    wire  [71:0]  img_wr_data;
    wire  [FIFO_AW:0] img_used;
    wire  [191:0] sstat_rx;
    logic [191:0] sstat_sys;
    wire          img_valid;
    wire  [71:0]  img_data;
    logic         img_pop;
    logic         img_flush;

    csi2_stream #(.AW(FIFO_AW)) img (
        .rx_clk(rx_clk), .en(stream_en), .clr_toggle(clr_toggle),
        .d0(d0), .d1(d1), .d2(d2), .d3(d3), .vld(vld),
        .fifo_wr_en(img_wr_en), .fifo_wr_data(img_wr_data), .fifo_used(img_used), .sstat(sstat_rx)
    );

    async_fifo #(.WIDTH(72), .AW(FIFO_AW)) img_fifo (
        .wclk(rx_clk), .wrst(1'b0), .wr_en(img_wr_en), .wr_data(img_wr_data), .wr_used(img_used),
        .rclk(clk), .rrst(img_flush), .rd_en(img_pop), .rd_valid(img_valid), .rd_data(img_data)
    );

    cdc_snapshot #(.W(192)) cdc_img (
        .src_clk(rx_clk), .src_data(sstat_rx),
        .dst_clk(clk), .dst_data(sstat_sys), .dst_update()
    );

    // Command execution ---------------------------------------------------------------------------------

    logic [63:0] sys_cycles;

    always_ff @(posedge clk) begin
        i2c_cmd_valid <= 1'b0;
        m_host_req    <= 1'b0;
        rec_req       <= 1'b0;
        clr_pulse     <= 1'b0;
        flush_req     <= 1'b0;
        sys_cycles    <= sys_cycles + 64'd1;

        if (rst) begin
            cstate       <= C_IDLE;
            cmd_count    <= 32'd0;
            last_op      <= 8'd0;
            clr_toggle   <= 1'b0;
            settle_sys   <= 8'd20;
            drain_sys    <= 8'd200;
            last_nack    <= 1'b0;
            last_i2c_rd  <= 8'd0;
            stream_en    <= 1'b0;
            sys_cycles   <= 64'd0;
        end else begin
            case (cstate)
                C_IDLE: begin
                    if (rx_valid) begin
                        cmd       <= rx_data;
                        cmd_count <= cmd_count + 32'd1;
                        last_op   <= rx_data[7:0];
                        case (rx_data[7:0])
                            OP_I2C_WR, OP_I2C_RD, OP_INIT, OP_ON, OP_OFF: cstate <= C_I2C;
                            OP_CLEAR:  begin clr_toggle <= ~clr_toggle; clr_pulse <= 1'b1; cstate <= C_IDLE; end
                            OP_SETTLE: begin settle_sys <= rx_data[39:32]; cstate <= C_IDLE; end
                            OP_DRAIN:  begin drain_sys  <= rx_data[39:32]; cstate <= C_IDLE; end
                            OP_MDRP_WR, OP_MDRP_RD: cstate <= C_MDRP;
                            OP_STREAM: begin stream_en <= rx_data[32]; flush_req <= 1'b1; cstate <= C_IDLE; end
                            OP_REPORT: cstate <= C_REPORT;
                            default:   cstate <= C_IDLE;
                        endcase
                    end
                end

                C_I2C: begin
                    if (i2c_cmd_ready) begin
                        i2c_cmd_valid <= 1'b1;
                        case (c_op)
                            OP_I2C_WR: i2c_cmd_op <= 3'd1;
                            OP_I2C_RD: i2c_cmd_op <= 3'd2;
                            OP_INIT:   i2c_cmd_op <= 3'd3;
                            OP_ON:     i2c_cmd_op <= 3'd4;
                            default:   i2c_cmd_op <= 3'd5;
                        endcase
                        cstate <= C_I2C_WAIT;
                    end
                end

                C_I2C_WAIT: begin
                    if (i2c_res_valid) begin
                        last_nack   <= i2c_res_nack;
                        last_i2c_rd <= i2c_rd_data;
                        cstate      <= C_IDLE;
                    end
                end

                C_MDRP: begin
                    if (WITH_MDRP == 0) begin
                        cstate <= C_IDLE;
                    end else begin
                        m_host_req <= 1'b1;               // Pulse: latched as pending by the mDRP block.
                        m_host_wr  <= (c_op == OP_MDRP_WR);
                        cstate     <= C_MDRP_WAIT;
                    end
                end

                C_MDRP_WAIT: begin
                    if (m_host_done) cstate <= C_IDLE;
                end

                C_REPORT: begin
                    rec_req <= 1'b1;
                    cstate  <= C_IDLE;
                end

                default: cstate <= C_IDLE;
            endcase
        end
    end

    // Status record -----------------------------------------------------------------------------------------

    logic        sending;
    logic        rec_pend;
    logic [3:0]  widx;
    logic [31:0] rec_seq;

    wire [63:0] w1 = {sstat_sys[160], stream_en, 4'd0, settle_sys, init_idx, nack_count, mdrp_last_rd, last_i2c_rd,
                      (WITH_MDRP != 0) ? mdrp_st_valid : 1'b0, (WITH_MDRP != 0) ? 1'b1 : 1'b0,
                      (alive_cnt != 0), ~i2c_cmd_ready, last_nack, init_done, usb_u0, usb_ready};
    // (w1 packs to 64 bits: 6 + 8 + 10 + 16 + 8 + 8 + 8 flag bits.)

    logic [63:0] word;
    always_comb begin
        case (widx)
            4'd0:    word = {rec_seq, 32'h314d4143};
            4'd1:    word = w1;
            4'd2:    word = lanes_sys[63:0];
            4'd3:    word = {8'd0, sstat_sys[184:161], lanes_sys[95:64]};       // last hardware cut: {valid flags, data type, word index}
            4'd4:    word = {8'd0, mdrp_or[2], mdrp_or[1], mdrp_or[0], 8'd0, mdrp_st[2], mdrp_st[1], mdrp_st[0]};
            4'd5:    word = stat_sys[63:0];
            4'd6:    word = stat_sys[127:64];
            4'd7:    word = stat_sys[191:128];
            4'd8:    word = stat_sys[255:192];
            4'd9:    word = {32'd0, stat_sys[287:256]};
            4'd10:   word = sys_cycles;
            4'd11:   word = {16'd0, drain_sys, last_op, cmd_count};
            4'd12:   word = stat_sys[351:288];
            4'd13:   word = {sstat_sys[159:128], sstat_sys[31:0]};                                  // words written | records completed
            4'd14:   word = {sstat_sys[95:80], sstat_sys[79:64], sstat_sys[63:48], sstat_sys[47:32]}; // bad_sync | shorts | truncs | drops
            4'd15:   word = {sent_words[29:0], 2'd0, sstat_sys[127:112], sstat_sys[111:96]};         // sent words | fifo_hi | bad_hdr
            default: word = 64'd0;
        endcase
    end

    // Bulk IN: status records and image records, one 64-bit word per clock.
    //   - stream off (and no USB packet in progress): a status record is one USB packet of 128 bytes;
    //   - stream on: USB packets of 128 words (1024 bytes); a status record is only inserted between
    //     image records (in_rec low, or the head of the FIFO is a tag word) and is followed by filler words
    //     (PAD_WORD) up to the end of the USB packet, so that it reaches the host even when no image data
    //     follows;
    //   - when the stream is switched off in the middle of a USB packet the packet is completed with filler
    //     words (a status record read afterwards would otherwise be glued to the tail of the stream);
    //   - the FIFO is flushed when the stream is switched on or off (command 0x30).
    localparam [63:0] PAD_WORD = {32'd0, 32'h21444150};    // "PAD!".

    logic        in_rec;          // An image record is being sent (no eop yet).
    logic        pad_active;      // Filler words up to the end of the USB packet.
    logic [6:0]  usb_words;       // Words sent in the current USB packet.
    logic [31:0] sent_words;
    wire         cnt_mode   = stream_en | pad_active | (usb_words != 7'd0);   // Words are counted into 1024-byte packets.
    wire         head_tag   = img_valid & img_data[64];
    wire         can_status = rec_pend & ~sending & ~pad_active & (~in_rec | head_tag | (~img_valid & ~stream_en));
    wire         img_ok     = stream_en & img_valid & ~sending & ~pad_active & ~can_status;   // Not on the cycle the status record is granted.

    assign img_flush = flush_req | rst;
    assign img_pop   = img_ok & tx_ready;
    assign tx_valid  = sending | pad_active | img_ok;
    assign tx_data   = sending ? word : (pad_active ? PAD_WORD : img_data[63:0]);
    assign tx_be     = {(DW/8){1'b1}};
    assign tx_last   = cnt_mode ? (usb_words == 7'd127) : (sending & (widx == 4'd15));

    always_ff @(posedge clk) begin
        if (rec_req) rec_pend <= 1'b1;
        if (rst) begin
            sending    <= 1'b0;
            rec_pend   <= 1'b0;
            widx       <= 4'd0;
            rec_seq    <= 32'd0;
            in_rec     <= 1'b0;
            pad_active <= 1'b0;
            usb_words  <= 7'd0;
            sent_words <= 32'd0;
        end else begin
            if (flush_req) begin
                in_rec <= 1'b0;
                if (!stream_en && usb_words != 7'd0 && !sending)    // Stream switched off in a USB packet.
                    pad_active <= 1'b1;
            end
            if (can_status) begin
                sending  <= 1'b1;
                rec_pend <= 1'b0;
                widx     <= 4'd0;
            end
            if (tx_valid && tx_ready) begin
                sent_words <= sent_words + 32'd1;
                usb_words  <= cnt_mode ? usb_words + 7'd1 : 7'd0;           // Wraps at 128 words = 1024 bytes.
                if (sending) begin
                    widx <= widx + 4'd1;
                    if (widx == 4'd15) begin
                        sending    <= 1'b0;
                        rec_seq    <= rec_seq + 32'd1;
                        pad_active <= cnt_mode && (usb_words != 7'd127);    // 127: the last word of the record ends the USB packet.
                    end
                end else if (pad_active) begin
                    if (usb_words == 7'd127) pad_active <= 1'b0;
                end else begin
                    if (img_data[64]) in_rec <= ~img_data[65];
                    else if (img_data[65]) in_rec <= 1'b0;
                end
            end
        end
    end

endmodule
