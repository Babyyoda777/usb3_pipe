// MIPI D-PHY receiver lane control (one lane): follows the Low-Power signals of the lane and drives
// the termination (hsrx_odten) and the digital reset (rx_drst_n) of the Gowin hard D-PHY.
//
//   LP-11 (idle)  -> LP-01 -> LP-00 (HS prepare/zero, then the high-speed burst, which the LP
//   receivers also read as 00) -> LP-11.
//
//   IDLE   : termination off, reset asserted. After a stable LP-11 the lane is armed; the first
//            LP-00 after that starts a burst. `force_arm` arms it too: the clock lane of a sensor
//            that kept streaming while the FPGA was reloaded never shows LP-11 (continuous clock),
//            but the bursts of the data lanes prove that it is in high speed.
//   SETTLE : termination on, reset asserted for `settle` cycles (the HS-ZERO time, during which
//            the sensor transmits zeros that must not be received).
//   ACTIVE : reset released, high-speed data flows until LP-11 is stable again.
//   DRAIN  : LP-11 seen: the termination is removed at once, but the reset stays released for
//            `drain` cycles so that the words still in the aligner/FIFO pipeline of the hard block
//            come out (measured: resetting at LP-11 cuts about 14 words off every packet and
//            loses the short packets; the valid flag of the block only falls when the reset
//            asserts, so the packet length must come from the CSI-2 word count). A new LP-00
//            during the drain starts the next burst.
//
// Run it on a fast clock (200MHz): the receiver has to terminate the line shortly after LP-00
// (T_D-TERM-EN, about 35ns + 4 UI), so the 2-flop synchronizer + state machine latency matters.
// `lp_p`/`lp_n` come from di_lprx*_p/n (asynchronous).

module dphy_lane_ctl (
    input  logic        clk,
    input  logic        rst,
    input  logic [7:0]  settle,       // Cycles of reset after LP-00 (about 100ns).
    input  logic [7:0]  drain,        // Cycles the reset stays released after LP-11.
    input  logic        force_arm,    // Arm without having seen LP-11 (clock lane of a sensor already streaming).

    input  logic        lp_p,
    input  logic        lp_n,

    output logic        hsrx_odten,
    output logic        rx_drst_n,

    output logic [1:0]  lp_state,     // Synchronised {p, n}.
    output logic        active,       // Termination on (SETTLE or ACTIVE).
    output logic        busy,         // Not idle (SETTLE, ACTIVE or DRAIN): the lane takes part in the reset.
    output logic [15:0] bursts        // Bursts started since reset.
);

    typedef enum logic [1:0] {S_IDLE, S_SETTLE, S_ACTIVE, S_DRAIN} state_t;

    state_t     state;
    logic [1:0] s0, s1;
    logic [2:0] lp11_cnt;     // Consecutive cycles in LP-11 (saturating).
    logic       armed;
    logic [7:0] cnt;

    wire [1:0] lp   = s1;
    wire       lp11 = (lp == 2'b11);
    wire       lp00 = (lp == 2'b00);
    wire       lp11_stable = lp11 && (lp11_cnt >= 3'd3);

    assign lp_state = lp;
    assign active   = (state == S_SETTLE) || (state == S_ACTIVE);
    assign busy     = (state != S_IDLE);

    always_ff @(posedge clk) begin
        {s1, s0} <= {s0, {lp_p, lp_n}};

        if (rst) begin
            state      <= S_IDLE;
            hsrx_odten <= 1'b0;
            rx_drst_n  <= 1'b0;
            lp11_cnt   <= 3'd0;
            armed      <= 1'b0;
            cnt        <= 8'd0;
            bursts     <= 16'd0;
        end else begin
            lp11_cnt <= lp11 ? ((lp11_cnt == 3'd7) ? lp11_cnt : lp11_cnt + 3'd1) : 3'd0;

            case (state)
                S_IDLE: begin
                    hsrx_odten <= 1'b0;
                    rx_drst_n  <= 1'b0;
                    if (lp11_stable)
                        armed <= 1'b1;
                    if ((armed || force_arm) && lp00) begin
                        armed      <= 1'b0;
                        hsrx_odten <= 1'b1;
                        cnt        <= 8'd0;
                        bursts     <= bursts + 16'd1;
                        state      <= S_SETTLE;
                    end
                end

                S_SETTLE: begin
                    cnt <= cnt + 8'd1;
                    if (lp11_stable) begin                  // Aborted before the burst.
                        hsrx_odten <= 1'b0;
                        state      <= S_IDLE;
                    end else if (cnt >= settle) begin
                        rx_drst_n <= 1'b1;
                        state     <= S_ACTIVE;
                    end
                end

                S_ACTIVE: begin
                    if (lp11_stable) begin
                        hsrx_odten <= 1'b0;
                        cnt        <= 8'd0;
                        state      <= S_DRAIN;
                    end
                end

                S_DRAIN: begin
                    cnt <= cnt + 8'd1;
                    if (lp11_stable)
                        armed <= 1'b1;
                    if (armed && lp00) begin               // Next burst before the drain ended.
                        armed      <= 1'b0;
                        hsrx_odten <= 1'b1;
                        rx_drst_n  <= 1'b0;
                        cnt        <= 8'd0;
                        bursts     <= bursts + 16'd1;
                        state      <= S_SETTLE;
                    end else if (cnt >= drain) begin
                        rx_drst_n <= 1'b0;
                        state     <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
