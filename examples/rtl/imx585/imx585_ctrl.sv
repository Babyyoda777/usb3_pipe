// IMX585 control over I2C: ROM initialisation, stream on/off and register peek/poke.
//
// One command at a time (cmd_valid & cmd_ready):
//   OP_WRITE      write cmd_data to the 16-bit register cmd_addr.
//   OP_READ       read register cmd_addr (result in rd_data).
//   OP_INIT       write the whole init ROM (imx585_init_rom.sv). Stops at the first NACK.
//   OP_STREAM_ON  XMSTA=0 then MODE_SELECT=0 (same order as the Linux driver).
//   OP_STREAM_OFF MODE_SELECT=1 (standby).
// `res_valid` pulses when a command ends; `res_nack` says that a byte was not acknowledged.
// The sensor needs about 0.5s after its power rail rises before the first access (the Linux driver
// waits 500ms); the host decides when to send OP_INIT.

module imx585_ctrl #(
    parameter CLK_HZ = 62_500_000,
    parameter I2C_HZ = 100_000,
    parameter [6:0] DEV = 7'h1a
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        cmd_valid,
    output logic        cmd_ready,
    input  logic [2:0]  cmd_op,
    input  logic [15:0] cmd_addr,
    input  logic [7:0]  cmd_data,

    output logic        res_valid,
    output logic        res_nack,
    output logic [7:0]  rd_data,

    output logic        init_done,     // OP_INIT completed without NACK.
    output logic [9:0]  init_idx,      // Next ROM word (where OP_INIT stopped on error).
    output logic [15:0] nack_count,    // NACKs since reset.

    output logic        scl_oe,
    output logic        sda_oe,
    input  logic        sda_i
);

    localparam [2:0] OP_WRITE = 3'd1, OP_READ = 3'd2, OP_INIT = 3'd3, OP_STREAM_ON = 3'd4, OP_STREAM_OFF = 3'd5;

    typedef enum logic [3:0] {S_IDLE, S_ROM, S_ROM_WAIT, S_ROM_WR, S_I2C, S_NEXT, S_END} state_t;

    state_t      state;
    logic [2:0]  op;
    logic        step;         // Second write of STREAM_ON.
    logic        i2c_start, i2c_rw;
    logic [15:0] i2c_addr;
    logic [7:0]  i2c_wdata;
    logic        i2c_done, i2c_nack;
    logic [7:0]  i2c_rdata;
    logic [23:0] rom_data;
    logic        rom_last;
    logic        err;

    i2c_master #(.CLK_HZ(CLK_HZ), .I2C_HZ(I2C_HZ)) i2c (
        .clk(clk), .rst(rst),
        .start(i2c_start), .rw(i2c_rw), .dev(DEV), .reg_addr(i2c_addr), .wdata(i2c_wdata),
        .busy(), .done(i2c_done), .nack(i2c_nack), .rdata(i2c_rdata),
        .scl_oe(scl_oe), .sda_oe(sda_oe), .sda_i(sda_i)
    );

    imx585_init_rom init_rom (.clk(clk), .idx(init_idx), .data(rom_data), .last(rom_last));

    assign cmd_ready = (state == S_IDLE);

    always_ff @(posedge clk) begin
        i2c_start <= 1'b0;
        res_valid <= 1'b0;

        if (rst) begin
            state      <= S_IDLE;
            init_done  <= 1'b0;
            init_idx   <= 10'd0;
            nack_count <= 16'd0;
            res_nack   <= 1'b0;
            rd_data    <= 8'd0;
            err        <= 1'b0;
            step       <= 1'b0;
        end else begin
            case (state)
                S_IDLE: begin
                    if (cmd_valid) begin
                        op   <= cmd_op;
                        err  <= 1'b0;
                        step <= 1'b0;
                        case (cmd_op)
                            OP_WRITE: begin
                                i2c_rw <= 1'b0; i2c_addr <= cmd_addr; i2c_wdata <= cmd_data;
                                i2c_start <= 1'b1; state <= S_I2C;
                            end
                            OP_READ: begin
                                i2c_rw <= 1'b1; i2c_addr <= cmd_addr; i2c_wdata <= 8'd0;
                                i2c_start <= 1'b1; state <= S_I2C;
                            end
                            OP_INIT: begin
                                init_done <= 1'b0;
                                init_idx  <= 10'd0;
                                state     <= S_ROM;
                            end
                            OP_STREAM_ON: begin
                                i2c_rw <= 1'b0; i2c_addr <= 16'h3002; i2c_wdata <= 8'h00;
                                i2c_start <= 1'b1; state <= S_I2C;
                            end
                            OP_STREAM_OFF: begin
                                i2c_rw <= 1'b0; i2c_addr <= 16'h3000; i2c_wdata <= 8'h01;
                                i2c_start <= 1'b1; state <= S_I2C;
                            end
                            default: begin
                                err   <= 1'b1;
                                state <= S_END;
                            end
                        endcase
                    end
                end

                // ROM word: idx -> data takes one cycle.
                S_ROM:      state <= S_ROM_WAIT;
                S_ROM_WAIT: state <= S_ROM_WR;
                S_ROM_WR: begin
                    i2c_rw    <= 1'b0;
                    i2c_addr  <= rom_data[23:8];
                    i2c_wdata <= rom_data[7:0];
                    i2c_start <= 1'b1;
                    state     <= S_I2C;
                end

                S_I2C: begin
                    if (i2c_done) begin
                        if (i2c_nack) begin
                            err        <= 1'b1;
                            nack_count <= nack_count + 16'd1;
                        end
                        if (op == OP_READ)
                            rd_data <= i2c_rdata;
                        state <= S_NEXT;
                    end
                end

                S_NEXT: begin
                    state <= S_END;
                    case (op)
                        OP_INIT: begin
                            if (!err) begin
                                if (rom_last) begin
                                    init_done <= 1'b1;
                                end else begin
                                    init_idx <= init_idx + 10'd1;
                                    state    <= S_ROM;
                                end
                            end
                        end
                        OP_STREAM_ON: begin
                            if (!err && !step) begin
                                step      <= 1'b1;
                                i2c_rw    <= 1'b0; i2c_addr <= 16'h3000; i2c_wdata <= 8'h00;
                                i2c_start <= 1'b1;
                                state     <= S_I2C;
                            end
                        end
                        default: ;
                    endcase
                end

                S_END: begin
                    res_valid <= 1'b1;
                    res_nack  <= err;
                    state     <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
