// Behavioral 4-bit synchronous enabled counter for Regrow-8 recipe compilation
module counter4_behav (
    input  wire       clk,
    input  wire       enable,
    input  wire       rst,
    output reg  [3:0] q
);
    initial q = 4'd0;
    always @(posedge clk) begin
        if (rst)
            q <= 4'd0;
        else if (enable)
            q <= q + 4'd1;
    end
endmodule
