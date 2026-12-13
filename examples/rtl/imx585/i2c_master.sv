// I2C master for 16-bit register addresses (Sony CCI style: IMX585 at 7-bit address 0x1A).
//
// One transaction per `start` pulse (while !busy):
//   write: S dev+W addr[15:8] addr[7:0] data P
//   read : S dev+W addr[15:8] addr[7:0] Sr dev+R data(NACK) P
// `done` pulses for one cycle when the transaction ends; `nack` is valid then (1: a byte was not
// acknowledged, the transaction was aborted with a STOP). `rdata` is valid after a read.
//
// The bus is open-drain: scl_oe/sda_oe = 1 pull the line low, 0 releases it (external pull-ups).
// Clock stretching is not supported (the sensor does not stretch). Everything is registered.

module i2c_master #(
    parameter CLK_HZ = 62_500_000,
    parameter I2C_HZ = 100_000
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  logic        rw,         // 0: write, 1: read.
    input  logic [6:0]  dev,
    input  logic [15:0] reg_addr,
    input  logic [7:0]  wdata,

    output logic        busy,
    output logic        done,
    output logic        nack,
    output logic [7:0]  rdata,

    output logic        scl_oe,
    output logic        sda_oe,
    input  logic        sda_i
);

    localparam int DIV = CLK_HZ / (4 * I2C_HZ);  // Clocks per quarter of an I2C bit.

    typedef enum logic [2:0] {S_IDLE, S_START, S_BITS, S_RSTART, S_STOP} state_t;

    state_t      state;
    logic [15:0] div;
    logic [1:0]  q;          // Quarter of the current bit/phase.
    logic [3:0]  bitn;       // 0..7: data bits, 8: acknowledge.
    logic [2:0]  byte_n;     // 0: dev+W, 1: addr hi, 2: addr lo, 3: data / dev+R, 4: read data.
    logic [7:0]  sh;
    logic        rx;         // Receiving (read data byte).
    logic        rw_q;
    logic [6:0]  dev_q;
    logic [15:0] addr_q;
    logic [7:0]  wdata_q;
    logic        sda_s0, sda_s1;

    wire tick = (div == 16'(DIV - 1));

    always_ff @(posedge clk) begin
        {sda_s1, sda_s0} <= {sda_s0, sda_i};
        if (rst || tick || state == S_IDLE)
            div <= 16'd0;
        else
            div <= div + 16'd1;
    end

    assign busy = (state != S_IDLE);

    always_ff @(posedge clk) begin
        done <= 1'b0;

        if (rst) begin
            state  <= S_IDLE;
            scl_oe <= 1'b0;
            sda_oe <= 1'b0;
            q      <= 2'd0;
            nack   <= 1'b0;
            rx     <= 1'b0;
        end else if (state == S_IDLE) begin
            q <= 2'd0;
            if (start) begin
                rw_q    <= rw;
                dev_q   <= dev;
                addr_q  <= reg_addr;
                wdata_q <= wdata;
                sh      <= {dev, 1'b0};
                byte_n  <= 3'd0;
                bitn    <= 4'd0;
                rx      <= 1'b0;
                nack    <= 1'b0;
                state   <= S_START;
            end
        end else if (tick) begin
            q <= q + 2'd1;
            case (state)
                // SDA falls while SCL is high.
                S_START: begin
                    case (q)
                        2'd0: begin scl_oe <= 1'b0; sda_oe <= 1'b0; end
                        2'd1: sda_oe <= 1'b1;
                        2'd3: state  <= S_BITS;
                        default: ;
                    endcase
                end

                S_BITS: begin
                    case (q)
                        2'd0: scl_oe <= 1'b1;                    // SCL low first...
                        2'd1: begin                              // ...SDA changes a quarter later.
                            if (bitn == 4'd8)
                                sda_oe <= 1'b0;                  // Acknowledge slot (and NACK of the read).
                            else if (rx)
                                sda_oe <= 1'b0;
                            else
                                sda_oe <= ~sh[7];
                        end
                        2'd2: scl_oe <= 1'b0;
                        2'd3: begin
                            if (bitn == 4'd8) begin
                                if (rx) begin
                                    rdata <= sh;
                                    state <= S_STOP;
                                end else if (sda_s1) begin     // Not acknowledged.
                                    nack  <= 1'b1;
                                    state <= S_STOP;
                                end else begin
                                    // Acknowledged: next byte (bitn restarts at 0).
                                    bitn <= 4'd0;
                                    case (byte_n)
                                        3'd0: begin sh <= addr_q[15:8]; byte_n <= 3'd1; end
                                        3'd1: begin sh <= addr_q[7:0];  byte_n <= 3'd2; end
                                        3'd2: begin
                                            byte_n <= 3'd3;
                                            if (rw_q) begin
                                                state <= S_RSTART;
                                                sh    <= {dev_q, 1'b1};
                                            end else
                                                sh <= wdata_q;
                                        end
                                        3'd3: begin
                                            if (rw_q) begin
                                                rx     <= 1'b1;
                                                sh     <= 8'd0;
                                                byte_n <= 3'd4;
                                            end else
                                                state <= S_STOP;
                                        end
                                        default: state <= S_STOP;
                                    endcase
                                end
                            end else begin
                                if (rx)
                                    sh <= {sh[6:0], sda_s1};
                                else
                                    sh <= {sh[6:0], 1'b0};
                                bitn <= bitn + 4'd1;
                            end
                        end
                        default: ;
                    endcase
                end

                // Repeated start: SCL low, SDA released, SCL high, then SDA falls while SCL is high.
                S_RSTART: begin
                    case (q)
                        2'd0: scl_oe <= 1'b1;
                        2'd1: sda_oe <= 1'b0;
                        2'd2: scl_oe <= 1'b0;
                        2'd3: begin sda_oe <= 1'b1; state <= S_BITS; end
                        default: ;
                    endcase
                end

                // SCL low, SDA low, SCL high, then SDA rises while SCL is high.
                S_STOP: begin
                    case (q)
                        2'd0: scl_oe <= 1'b1;
                        2'd1: sda_oe <= 1'b1;
                        2'd2: scl_oe <= 1'b0;
                        2'd3: begin
                            sda_oe <= 1'b0;
                            state  <= S_IDLE;
                            done   <= 1'b1;
                        end
                        default: ;
                    endcase
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
