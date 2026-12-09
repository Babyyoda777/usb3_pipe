// Example user logic for the `bulk_user` example (bench/kestrel_15.py --user-rtl).
//
// The USB3 device core exposes one Bulk IN endpoint (FPGA -> host) and one Bulk OUT endpoint
// (host -> FPGA) as valid/ready streams, all on the `sys` clock (62.5MHz on the Kestrel-15).
//
//   tx_*: to the host. tx_last ends a USB packet; tx_be has one bit per valid byte of the word (all
//         ones, except on the last word of a packet that ends in the middle of a word).
//   rx_*: from the host. rx_last marks the last word of a packet, rx_be its valid bytes.
//
// The module name and the DW parameter are what bench/kestrel_15.py expects (--user-top to change
// the name); DW is 64 on this target. This example streams incrementing 32-bit words in 1024-byte
// packets (host side: bench/usb3_bench.py in, or bench/usb3_read.py), replace it with your logic.

module user_logic #(
    parameter DW = 64
) (
    input  logic            clk,
    input  logic            rst,

    // USB link status.
    input  logic            usb_ready,   // PHY ready (link trained).
    input  logic            usb_u0,      // Link in U0 (active).

    // To the host (Bulk IN).
    output logic            tx_valid,
    input  logic            tx_ready,
    output logic [DW-1:0]   tx_data,
    output logic [DW/8-1:0] tx_be,
    output logic            tx_last,

    // From the host (Bulk OUT).
    input  logic            rx_valid,
    output logic            rx_ready,
    input  logic [DW-1:0]   rx_data,
    input  logic [DW/8-1:0] rx_be,
    input  logic            rx_last
);

    localparam WORDS = 1024/(DW/8);   // Words in a 1024-byte (maximum size) Bulk packet.

    logic [31:0]              count;  // First counter value of the next word.
    logic [$clog2(WORDS)-1:0] word;   // Word index in the packet.

    // Bulk IN: incrementing 32-bit words, a packet of 1024 bytes every WORDS words.
    assign tx_valid = 1'b1;
    assign tx_be    = {(DW/8){1'b1}};
    assign tx_last  = (word == WORDS - 1);

    genvar i;
    generate
        for (i = 0; i < DW/32; i = i + 1) begin : g_data
            assign tx_data[32*i +: 32] = count + i;
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (rst) begin
            count <= 32'd0;
            word  <= '0;
        end else if (tx_valid && tx_ready) begin
            count <= count + (DW/32);
            word  <= tx_last ? '0 : word + 1'b1;
        end
    end

    // Bulk OUT: data from the host is accepted and ignored.
    assign rx_ready = 1'b1;

endmodule
