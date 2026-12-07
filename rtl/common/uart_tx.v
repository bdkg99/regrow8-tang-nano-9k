// ============================================================================
// Tang Nano 9K / Tang Nano 9K: 8N1 UART Transmitter (27 MHz -> 115,200 baud default)
// Target Device: Gowin GW1NR-LV9QN88PC6/I5 (Sipeed Tang Nano 9K)
// ============================================================================

`timescale 1ns / 1ps

module uart_tx #(
    parameter CLKS_PER_BIT = 234  // 27,000,000 / 115,200 = 234.375 (+0.16% err)
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] tx_data,
    input  wire       tx_start,
    output reg        tx_line,
    output reg        tx_busy
);

    localparam FULL_BIT = CLKS_PER_BIT - 1;

    localparam [1:0] ST_IDLE  = 2'd0;
    localparam [1:0] ST_START = 2'd1;
    localparam [1:0] ST_DATA  = 2'd2;
    localparam [1:0] ST_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  tx_shift;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= ST_IDLE;
            clk_cnt  <= 16'd0;
            bit_idx  <= 3'd0;
            tx_shift <= 8'd0;
            tx_line  <= 1'b1;
            tx_busy  <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    tx_line <= 1'b1;
                    clk_cnt <= 16'd0;
                    bit_idx <= 3'd0;
                    if (tx_start) begin
                        tx_shift <= tx_data;
                        tx_busy  <= 1'b1;
                        tx_line  <= 1'b0; // Start bit
                        state    <= ST_START;
                    end else begin
                        tx_busy <= 1'b0;
                    end
                end

                ST_START: begin
                    if (clk_cnt == FULL_BIT[15:0]) begin
                        clk_cnt <= 16'd0;
                        tx_line <= tx_shift[0];
                        bit_idx <= 3'd0;
                        state   <= ST_DATA;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    if (clk_cnt == FULL_BIT[15:0]) begin
                        clk_cnt <= 16'd0;
                        if (bit_idx == 3'd7) begin
                            tx_line <= 1'b1; // Stop bit
                            state   <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            tx_line <= tx_shift[bit_idx + 3'd1];
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    if (clk_cnt == FULL_BIT[15:0]) begin
                        clk_cnt <= 16'd0;
                        tx_busy <= 1'b0;
                        state   <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
