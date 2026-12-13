// Simulation-only behavioural IMX585 I2C slave (7-bit address, 16-bit register address, 1-byte
// registers, address auto-increment). Records every register write in order (log_addr/log_data).

module imx585_model #(
    parameter [6:0] DEV = 7'h1a,
    parameter LOG_DEPTH = 1024
) (
    input  logic clk,
    input  logic present,   // 0: the sensor does not answer.
    input  logic scl,
    input  logic sda,
    output logic sda_oe
);

    typedef enum logic [2:0] {IDLE, RX, ACK, TX, MACK, WAIT_STOP} st_t;

    st_t         st = IDLE;
    logic        scl_d = 1'b1, sda_d = 1'b1;
    logic [3:0]  bitc = 4'd0;
    logic [7:0]  sh = 8'd0, txsh = 8'd0;
    logic [3:0]  txc = 4'd0;
    logic [2:0]  nbyte = 3'd0;
    logic        rd_phase = 1'b0;
    logic        nack_seen = 1'b0;
    logic [15:0] ptr = 16'd0;
    logic [7:0]  regs [0:65535];

    logic [15:0] log_addr [0:LOG_DEPTH-1];
    logic [7:0]  log_data [0:LOG_DEPTH-1];
    int          log_n   = 0;
    int          start_n = 0;
    int          stop_n  = 0;

    wire start_c = scl & sda_d & ~sda;
    wire stop_c  = scl & ~sda_d & sda;
    wire rise    = ~scl_d & scl;
    wire fall    = scl_d & ~scl;

    initial begin
        for (int i = 0; i < 65536; i++) regs[i] = 8'h00;
        regs[16'h3000] = 8'h01;     // STANDBY after power-up.
        sda_oe = 1'b0;
    end

    always_ff @(posedge clk) begin
        scl_d <= scl;
        sda_d <= sda;

        if (start_c) begin
            st <= RX; bitc <= 0; nbyte <= 0; sda_oe <= 0; start_n <= start_n + 1;
        end else if (stop_c) begin
            st <= IDLE; sda_oe <= 0; stop_n <= stop_n + 1;
        end else begin
            case (st)
                RX: begin
                    if (rise) begin
                        sh   <= {sh[6:0], sda};
                        bitc <= bitc + 1;
                    end
                    if (fall && bitc == 4'd8) begin   // 8 bits in: the acknowledge clock starts.
                        bitc  <= 0;
                        nbyte <= nbyte + 1;
                        if (!present) begin
                            st <= WAIT_STOP;
                        end else if (nbyte == 0) begin
                            if (sh[7:1] == DEV) begin
                                sda_oe   <= 1'b1;
                                rd_phase <= sh[0];
                                st       <= ACK;
                            end else
                                st <= WAIT_STOP;
                        end else begin
                            sda_oe <= 1'b1;
                            st     <= ACK;
                            case (nbyte)
                                3'd1:    ptr[15:8] <= sh;
                                3'd2:    ptr[7:0]  <= sh;
                                default: begin
                                    regs[ptr]       <= sh;
                                    log_addr[log_n] <= ptr;
                                    log_data[log_n] <= sh;
                                    log_n           <= log_n + 1;
                                    ptr             <= ptr + 1;
                                end
                            endcase
                        end
                    end
                end

                ACK: begin
                    if (fall) begin                      // End of the acknowledge clock.
                        sda_oe <= 1'b0;
                        if (rd_phase && nbyte == 3'd1) begin
                            sda_oe <= ~regs[ptr][7];
                            txsh   <= {regs[ptr][6:0], 1'b0};
                            txc    <= 4'd1;
                            st     <= TX;
                        end else
                            st <= RX;
                    end
                end

                TX: begin
                    if (fall) begin
                        if (txc < 4'd8) begin
                            sda_oe <= ~txsh[7];
                            txsh   <= {txsh[6:0], 1'b0};
                            txc    <= txc + 4'd1;
                        end else begin
                            sda_oe <= 1'b0;
                            st     <= MACK;
                        end
                    end
                end

                MACK: begin
                    if (rise) nack_seen <= sda;
                    if (fall) begin
                        if (nack_seen) begin
                            st <= WAIT_STOP;
                        end else begin
                            ptr    <= ptr + 1;
                            sda_oe <= ~regs[ptr+1][7];
                            txsh   <= {regs[ptr+1][6:0], 1'b0};
                            txc    <= 4'd1;
                            st     <= TX;
                        end
                    end
                end

                default: ;
            endcase
        end
    end

endmodule
