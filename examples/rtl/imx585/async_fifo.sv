// Dual-clock FIFO (first-word-fall-through), WIDTH x 2**AW, for the image path (rx_clk -> sys).
//
// Block RAM with a synchronous read (a read with an asynchronous port loses its content on Gowin,
// see CONTRIBUTING.md); gray-coded pointers through 2-flop synchronizers. The read side fetches into
// an output register: rd_valid/rd_data show the head, rd_en pops it.
//
// rrst (read side) flushes: the read pointer jumps to the write pointer (as seen from the read
// clock) and everything in the FIFO is discarded. The write side needs no reset for this (the byte
// clock is not running while the sensor is off): wrst is only for a stand-alone use.
//
// wr_used is the number of entries written and not yet fetched by the read side as seen from the
// write clock (pessimistic: it lags the real read pointer by the synchronizer latency), so
// `wr_used >= 2**AW - margin` is a safe "full" test for the producer. wr_en must not be asserted
// when wr_used == 2**AW.

module async_fifo #(
    parameter WIDTH = 72,
    parameter AW    = 9
) (
    input  logic             wclk,
    input  logic             wrst,       // Synchronous to wclk.
    input  logic             wr_en,
    input  logic [WIDTH-1:0] wr_data,
    output logic [AW:0]      wr_used,

    input  logic             rclk,
    input  logic             rrst,       // Synchronous to rclk.
    input  logic             rd_en,
    output logic             rd_valid = 1'b0,
    output logic [WIDTH-1:0] rd_data
);

    localparam DEPTH = 1 << AW;

    (* syn_ramstyle = "block_ram" *) logic [WIDTH-1:0] mem [0:DEPTH-1];

    function automatic logic [AW:0] bin2gray(input logic [AW:0] b);
        return b ^ (b >> 1);
    endfunction

    function automatic logic [AW:0] gray2bin(input logic [AW:0] g);
        logic [AW:0] b;
        b[AW] = g[AW];
        for (int i = AW - 1; i >= 0; i--) b[i] = b[i+1] ^ g[i];
        return b;
    endfunction

    // Write side ---------------------------------------------------------------------------------
    logic [AW:0] wptr = '0;
    logic [AW:0] wptr_gray = '0;
    logic [AW:0] rf_gray_w0 = '0, rf_gray_w1 = '0;   // Read (fetch) pointer in the write domain.

    always_ff @(posedge wclk) begin
        if (wrst) begin
            wptr       <= '0;
            wptr_gray  <= '0;
        end else if (wr_en) begin
            mem[wptr[AW-1:0]] <= wr_data;
            wptr              <= wptr + 1'b1;
            wptr_gray         <= bin2gray(wptr + 1'b1);
        end
        {rf_gray_w1, rf_gray_w0} <= {rf_gray_w0, rf_gray};
    end

    assign wr_used = wptr - gray2bin(rf_gray_w1);

    // Read side ----------------------------------------------------------------------------------
    logic [AW:0] rf = '0;                       // Next entry to fetch.
    logic [AW:0] rf_gray = '0;
    logic [AW:0] wptr_gray_r0 = '0, wptr_gray_r1 = '0;   // Write pointer in the read domain.

    wire         can_fetch = (rf != gray2bin(wptr_gray_r1));
    wire         out_free  = ~rd_valid | rd_en;

    always_ff @(posedge rclk) begin
        {wptr_gray_r1, wptr_gray_r0} <= {wptr_gray_r0, wptr_gray};
        if (rrst) begin                         // Flush: drop everything written so far.
            rf       <= gray2bin(wptr_gray_r1);
            rf_gray  <= wptr_gray_r1;
            rd_valid <= 1'b0;
        end else if (out_free) begin
            if (can_fetch) begin
                rd_data  <= mem[rf[AW-1:0]];
                rd_valid <= 1'b1;
                rf       <= rf + 1'b1;
                rf_gray  <= bin2gray(rf + 1'b1);
            end else
                rd_valid <= 1'b0;
        end
    end

endmodule
