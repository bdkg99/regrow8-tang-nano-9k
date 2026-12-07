// Behavioral 4-bit serial CRC-4 (x^4 + x + 1) packet checksum & zero-residue detector
module crc4_sieve (
    input  wire       clk,
    input  wire       clr,
    input  wire       bit_en,
    input  wire       bit_in,
    output reg  [3:0] crc,
    output wire       valid_zero
);
    initial crc = 4'd0;
    wire fb = crc[3] ^ bit_in;

    always @(posedge clk) begin
        if (clr) begin
            crc <= 4'd0;
        end else if (bit_en) begin
            crc[0] <= fb;
            crc[1] <= crc[0] ^ fb;
            crc[2] <= crc[1];
            crc[3] <= crc[2];
        end
    end

    assign valid_zero = (crc == 4'd0);
endmodule
