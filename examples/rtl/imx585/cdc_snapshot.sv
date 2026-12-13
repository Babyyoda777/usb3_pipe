// Multi-bit snapshot transfer between two unrelated clocks (toggle/acknowledge handshake).
//
// The source publishes src_data into a holding register, flips a toggle, and does not touch the
// register again until the destination acknowledged (toggle echoed back). The destination copies
// the register when it sees the toggle change. If the source clock stops (the D-PHY byte clock is
// only present while the sensor streams), the destination simply keeps the last snapshot.
//
// The holding register -> dst_data path and the toggles are clock-domain crossings: constrain them as
// false paths / max-delay between the two clocks.

module cdc_snapshot #(
    parameter W = 32
) (
    input  logic         src_clk,
    input  logic [W-1:0] src_data,

    input  logic         dst_clk,
    output logic [W-1:0] dst_data,
    output logic         dst_update    // One dst_clk cycle each time dst_data was refreshed.
);

    // Source side.
    logic [W-1:0] hold = '0;
    logic         t_src = 1'b0;
    logic [1:0]   ack_s = 2'b00;

    // Destination side.
    logic [1:0]   t_dst = 2'b00;
    logic         ack   = 1'b0;

    always_ff @(posedge src_clk) begin
        ack_s <= {ack_s[0], ack};
        if (ack_s[1] == t_src) begin
            hold  <= src_data;
            t_src <= ~t_src;
        end
    end

    always_ff @(posedge dst_clk) begin
        t_dst      <= {t_dst[0], t_src};
        dst_update <= 1'b0;
        if (t_dst[1] != ack) begin
            dst_data   <= hold;
            ack        <= t_dst[1];
            dst_update <= 1'b1;
        end
    end

endmodule
