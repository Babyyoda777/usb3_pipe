// mDRP controller for the Gowin Arora V hard MIPI D-PHY (GW5AT-15 only).
//
// Transcribed from the reference design in Gowin UG296 (Arora V Hardened MIPI D-PHY User Guide),
// section 6.3, with comments added; behaviour unchanged. Connect mdrp_inc -> ma_inc,
// mdrp_op -> mopcode, mdrp_wdata -> mwdata, mdrp_rdata <- mrdata, clk -> mclk (< 100MHz).
//
// A request is a one-cycle pulse on `wr` or `rd`. `addr` and `wdata` must stay stable until
// `config_done` (one-cycle pulse, `rdata` valid with it): the controller samples them while the
// operation runs. The register address is sent as the number of cycles `mdrp_inc` stays high.

module mDRP_Controller(
    mdrp_inc, mdrp_op, mdrp_wdata, rdata, config_done,
    clk, rst_n, wr, rd, addr, wdata, mdrp_rdata
);
    input        clk;
    input        rst_n;
    input        wr;
    input        rd;
    input  [7:0] addr;
    input  [7:0] wdata;
    output [7:0] rdata;
    output       config_done;
    output       mdrp_inc;
    output [1:0] mdrp_op;
    output [7:0] mdrp_wdata;
    input  [7:0] mdrp_rdata;

    parameter IDLE         = 3'd0;
    parameter LOCK_DATA    = 3'd1;
    parameter OP_WR        = 3'd2;
    parameter OP_RD        = 3'd3;
    parameter OP_RD_DELAY1 = 3'd4;
    parameter OP_RD_DELAY2 = 3'd5;
    parameter OP_RD_DONE   = 3'd6;
    parameter OP_WR_DONE   = 3'd7;
    localparam NOOP        = 2'b00;
    localparam RD_CODE     = 2'b10;
    localparam WR_CODE     = 2'b01;

    reg [2:0] curr_state;
    reg [2:0] next_state;
    reg [7:0] cnt;
    reg [7:0] addr_r;
    reg       wr_r, wr_r0;
    reg       rd_r, rd_r0;
    reg       config_done;
    reg       mdrp_inc;
    reg [1:0] mdrp_op;
    reg [7:0] mdrp_wdata;
    reg [7:0] rdata;
    wire      wr_tri, rd_tri;

    assign wr_tri = !wr_r0 && wr_r;
    assign rd_tri = !rd_r0 & rd_r;

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0) begin
            wr_r  <= 0;
            wr_r0 <= 0;
            rd_r  <= 0;
            rd_r0 <= 0;
        end else begin
            wr_r  <= wr;
            rd_r  <= rd;
            wr_r0 <= wr_r;
            rd_r0 <= rd_r;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            curr_state <= IDLE;
        else
            curr_state <= next_state;
    end

    always @ (*) begin
        next_state = IDLE;
        case (curr_state)
            IDLE: begin
                next_state = LOCK_DATA;
            end
            LOCK_DATA: begin
                if (wr_tri == 1'b1)
                    next_state = OP_WR;
                else if (rd_tri == 1'b1)
                    next_state = OP_RD;
                else
                    next_state = LOCK_DATA;
            end
            OP_WR: begin
                if (cnt == addr_r)
                    next_state = OP_WR_DONE;
                else
                    next_state = OP_WR;
            end
            OP_WR_DONE: next_state = IDLE;
            OP_RD: begin
                if (cnt == addr_r)
                    next_state = OP_RD_DELAY1;
                else
                    next_state = OP_RD;
            end
            OP_RD_DELAY1: begin
                next_state = OP_RD_DELAY2;
            end
            OP_RD_DELAY2: next_state = OP_RD_DONE;
            OP_RD_DONE:   next_state = IDLE;
            default:      next_state = IDLE;
        endcase
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            mdrp_op <= NOOP;
        else if (curr_state == IDLE)
            mdrp_op <= NOOP;
        else if (curr_state == OP_WR && cnt == addr_r)
            mdrp_op <= WR_CODE;
        else
            mdrp_op <= RD_CODE;
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            mdrp_inc <= 1'b0;
        else if (curr_state == IDLE)
            mdrp_inc <= 1'b0;
        else if ((curr_state == OP_WR && cnt <= addr_r - 1'b1) ||
                 (curr_state == OP_RD && cnt <= addr_r - 1'b1))
            mdrp_inc <= 1'b1;
        else
            mdrp_inc <= 1'b0;
    end

    always @(posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            cnt <= 8'd0;
        else if (curr_state == OP_WR || curr_state == OP_RD)
            cnt <= cnt + 1'b1;
        else
            cnt <= 8'd0;
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            addr_r <= 8'd0;
        else if (curr_state == LOCK_DATA)
            addr_r <= addr;
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            mdrp_wdata <= 8'd0;
        else
            mdrp_wdata <= wdata;
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            rdata <= 8'd0;
        else if (curr_state == OP_RD_DONE)
            rdata <= mdrp_rdata;
    end

    always @ (posedge clk or negedge rst_n) begin
        if (rst_n == 1'b0)
            config_done <= 1'b0;
        else if (curr_state == OP_WR_DONE || curr_state == OP_RD_DONE)
            config_done <= 1'b1;
        else
            config_done <= 1'b0;
    end

endmodule
