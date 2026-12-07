// ============================================================================
// Tang Nano 9K / Tang Nano 9K: 8N1 UART Receiver (27 MHz -> 115,200 baud default)
// Target Device: Gowin GW1NR-LV9QN88PC6/I5 (Sipeed Tang Nano 9K)
// ============================================================================

`timescale 1ns / 1ps

module uart_rx #(
    parameter CLKS_PER_BIT = 234  // 27,000,000 / 115,200 = 234.375 (+0.16% err)
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx_line,
    output reg  [7:0] rx_data,
    output reg        rx_valid
);

    localparam HALF_BIT = (CLKS_PER_BIT / 2) - 1;
    localparam FULL_BIT = CLKS_PER_BIT - 1;

    localparam [1:0] ST_IDLE  = 2'd0;
    localparam [1:0] ST_START = 2'd1;
    localparam [1:0] ST_DATA  = 2'd2;
    localparam [1:0] ST_STOP  = 2'd3;

    // 2-FF input synchronizer
    reg rx_sync1;
    reg rx_sync2;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  rx_shift;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync1 <= 1'b1;
            rx_sync2 <= 1'b1;
            state    <= ST_IDLE;
            clk_cnt  <= 16'd0;
            bit_idx  <= 3'd0;
            rx_shift <= 8'd0;
            rx_data  <= 8'd0;
            rx_valid <= 1'b0;
        end else begin
            rx_sync1 <= rx_line;
            rx_sync2 <= rx_sync1;
            rx_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    clk_cnt <= 16'd0;
                    bit_idx <= 3'd0;
                    if (rx_sync2 == 1'b0) begin
                        state <= ST_START;
                    end
                end

                ST_START: begin
                    if (clk_cnt == HALF_BIT[15:0]) begin
                        if (rx_sync2 == 1'b0) begin
                            clk_cnt <= 16'd0;
                            state   <= ST_DATA;
                        end else begin
                            state <= ST_IDLE; // False start glitch
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_DATA: begin
                    if (clk_cnt == FULL_BIT[15:0]) begin
                        clk_cnt           <= 16'd0;
                        rx_shift[bit_idx] <= rx_sync2;
                        if (bit_idx == 3'd7) begin
                            bit_idx <= 3'd0;
                            state   <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                ST_STOP: begin
                    if (clk_cnt == FULL_BIT[15:0]) begin
                        clk_cnt <= 16'd0;
                        state   <= ST_IDLE;
                        if (rx_sync2 == 1'b1) begin
                            rx_data  <= rx_shift;
                            rx_valid <= 1'b1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 16'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
