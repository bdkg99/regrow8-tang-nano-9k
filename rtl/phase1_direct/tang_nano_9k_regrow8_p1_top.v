// ============================================================================
// Regrow-8 Tang Nano 9K (Phase 1): Tang Nano 9K Bare-Metal Regrow-8 Counter Smoke Test
// Target Device: Gowin GW1NR-LV9QN88PC6/I5 (GW1N-9C) — Zero External Wiring
//
// Controls & Indicators:
//   - clk_27m  (Pin 52): 27 MHz onboard crystal
//   - btn_s1_n (Pin  4): Active-LOW hardware reset
//   - btn_s2_n (Pin  3): Toggle auto-run enable (hold/press to pause/resume)
//   - led_n[3:0]       : Live Regrow-8 4-bit counter outputs q[3:0] (active-LOW)
//   - led_n[4]         : Enable active indicator
//   - led_n[5]         : Heartbeat tick indicator
//   - UART 115,200 8N1 (Pins 17/18):
//       P -> P:RG8_P1            (Ping / identify Phase 1 bitstream)
//       S -> S:<Q_HEX>:<EN>      (Read counter q[3:0] hex & enable bit)
//       E<0|1> -> E:<0|1>        (Set enable off/on)
//       K -> K:<Q_HEX>           (Single-step one Regrow-8 clock edge)
//       R -> R:0                 (Synchronous Regrow-8 recipe reset pulse)
// ============================================================================
`timescale 1ns / 1ps

module tang_nano_9k_regrow8_p1_top #(
    parameter CLKS_PER_BIT    = 234,       // 27 MHz / 115,200 baud
    parameter TICK_DIV        = 13500000,  // 2 Hz visible LED tick @ 27 MHz
    parameter DEBOUNCE_CYCLES = 540000,    // 20 ms @ 27 MHz
    parameter POR_BITS        = 12
)(
    input  wire       clk_27m,
    input  wire       btn_s1_n,
    input  wire       btn_s2_n,
    input  wire       uart_rx,
    output wire       uart_tx,
    output wire [5:0] led_n
);

    // Power-on reset + Button S1 reset synchronizer
    reg [POR_BITS-1:0] por_cnt = {POR_BITS{1'b0}};
    wire por_done = &por_cnt;
    reg btn1_s1 = 1'b1, btn1_s2 = 1'b1;
    always @(posedge clk_27m) begin
        if (!por_done) por_cnt <= por_cnt + {{(POR_BITS-1){1'b0}}, 1'b1};
        btn1_s1 <= btn_s1_n;
        btn1_s2 <= btn1_s1;
    end
    wire rst_n = por_done & btn1_s2;

    // Button S2 debouncer (toggles free-run enable)
    reg btn2_s1, btn2_s2, btn2_stable, btn2_prev, btn2_pulse;
    reg [19:0] btn2_cnt;
    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            btn2_s1     <= 1'b1;
            btn2_s2     <= 1'b1;
            btn2_stable <= 1'b1;
            btn2_prev   <= 1'b1;
            btn2_cnt    <= 20'd0;
            btn2_pulse  <= 1'b0;
        end else begin
            btn2_s1    <= btn_s2_n;
            btn2_s2    <= btn2_s1;
            btn2_pulse <= 1'b0;
            if (btn2_s2 == btn2_stable) begin
                btn2_cnt <= 20'd0;
            end else if (btn2_cnt >= DEBOUNCE_CYCLES[19:0]) begin
                btn2_stable <= btn2_s2;
                btn2_cnt    <= 20'd0;
                if (btn2_prev == 1'b1 && btn2_s2 == 1'b0) btn2_pulse <= 1'b1;
                btn2_prev <= btn2_s2;
            end else begin
                btn2_cnt <= btn2_cnt + 20'd1;
            end
        end
    end

    // UART instances (reused from src/fpga/tang_nano_9k/)
    wire [7:0] rx_byte;
    wire       rx_valid;
    reg  [7:0] tx_byte;
    reg        tx_start;
    wire       tx_busy;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk_27m), .rst_n(rst_n), .rx_line(uart_rx),
        .rx_data(rx_byte), .rx_valid(rx_valid)
    );
    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk_27m), .rst_n(rst_n), .tx_data(tx_byte),
        .tx_start(tx_start), .tx_line(uart_tx), .tx_busy(tx_busy)
    );

    // Auto-tick prescaler + UART step/reset controls
    reg [24:0] tick_cnt;
    reg        auto_en;
    reg        heartbeat;
    reg        uart_step_ce;
    reg        uart_recipe_rst;
    wire       auto_ce = auto_en && (tick_cnt == TICK_DIV[24:0] - 25'd1);
    wire       core_ce = auto_ce | uart_step_ce | uart_recipe_rst;

    wire [3:0] q_bus;

    regrow8_counter u_counter (
        .clk       (clk_27m),
        .rst_n     (rst_n),
        .ce        (core_ce),
        .in_enable (uart_step_ce ? 1'b1 : auto_en),
        .in_rst    (uart_recipe_rst),
        .out_q0    (q_bus[0]),
        .out_q1    (q_bus[1]),
        .out_q2    (q_bus[2]),
        .out_q3    (q_bus[3])
    );

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'h30 + {4'd0, nib}) : (8'h41 + {4'd0, nib - 4'd10});
        end
    endfunction

    // Compact UART command parser + response sender
    reg [7:0] cmd_buf [0:3];
    reg [2:0] cmd_len;
    reg [7:0] rsp_buf [0:11];
    reg [3:0] rsp_len;
    reg [3:0] rsp_idx;
    reg       rsp_sending;
    reg [1:0] pending_step_rsp;
    reg [1:0] pending_rst_rsp;

    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt         <= 25'd0;
            auto_en          <= 1'b1;
            heartbeat        <= 1'b0;
            uart_step_ce     <= 1'b0;
            uart_recipe_rst  <= 1'b0;
            cmd_len          <= 3'd0;
            rsp_len          <= 4'd0;
            rsp_idx          <= 4'd0;
            rsp_sending      <= 1'b0;
            tx_start         <= 1'b0;
            tx_byte          <= 8'd0;
            pending_step_rsp <= 2'b00;
            pending_rst_rsp  <= 2'b00;
        end else begin
            tx_start        <= 1'b0;
            uart_step_ce    <= 1'b0;
            uart_recipe_rst <= 1'b0;

            if (btn2_pulse) auto_en <= ~auto_en;

            if (tick_cnt >= TICK_DIV[24:0] - 25'd1) begin
                tick_cnt  <= 25'd0;
                heartbeat <= ~heartbeat;
            end else begin
                tick_cnt <= tick_cnt + 25'd1;
            end

            // Delayed 2-cycle response after K or R (T+1 clocks u_counter, T+2 samples updated q_bus)
            if (pending_step_rsp[0]) begin
                pending_step_rsp <= 2'b10;
            end else if (pending_step_rsp[1]) begin
                pending_step_rsp <= 2'b00;
                rsp_buf[0]  <= "K";
                rsp_buf[1]  <= ":";
                rsp_buf[2]  <= hex_char(q_bus);
                rsp_buf[3]  <= 8'h0A;
                rsp_len     <= 4'd4;
                rsp_idx     <= 4'd0;
                rsp_sending <= 1'b1;
            end

            if (pending_rst_rsp[0]) begin
                pending_rst_rsp <= 2'b10;
            end else if (pending_rst_rsp[1]) begin
                pending_rst_rsp <= 2'b00;
                rsp_buf[0]  <= "R";
                rsp_buf[1]  <= ":";
                rsp_buf[2]  <= hex_char(q_bus);
                rsp_buf[3]  <= 8'h0A;
                rsp_len     <= 4'd4;
                rsp_idx     <= 4'd0;
                rsp_sending <= 1'b1;
            end

            // UART TX pump
            if (rsp_sending && !tx_busy && !tx_start) begin
                tx_byte  <= rsp_buf[rsp_idx];
                tx_start <= 1'b1;
                if (rsp_idx + 4'd1 >= rsp_len) begin
                    rsp_sending <= 1'b0;
                end else begin
                    rsp_idx <= rsp_idx + 4'd1;
                end
            end

            // UART RX command line assembly
            if (rx_valid) begin
                if (rx_byte == 8'h0A || rx_byte == 8'h0D) begin
                    if (cmd_len > 3'd0) begin
                        case (cmd_buf[0])
                            "P", "p": begin
                                rsp_buf[0] <= "P"; rsp_buf[1] <= ":";
                                rsp_buf[2] <= "R"; rsp_buf[3] <= "G";
                                rsp_buf[4] <= "8"; rsp_buf[5] <= "_";
                                rsp_buf[6] <= "P"; rsp_buf[7] <= "1";
                                rsp_buf[8] <= 8'h0A;
                                rsp_len <= 4'd9; rsp_idx <= 4'd0; rsp_sending <= 1'b1;
                            end
                            "S", "s": begin
                                rsp_buf[0] <= "S"; rsp_buf[1] <= ":";
                                rsp_buf[2] <= hex_char(q_bus);
                                rsp_buf[3] <= ":";
                                rsp_buf[4] <= auto_en ? "1" : "0";
                                rsp_buf[5] <= 8'h0A;
                                rsp_len <= 4'd6; rsp_idx <= 4'd0; rsp_sending <= 1'b1;
                            end
                            "E", "e": begin
                                if (cmd_len >= 3'd2 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                    auto_en <= (cmd_buf[1] == "1");
                                    rsp_buf[0] <= "E"; rsp_buf[1] <= ":";
                                    rsp_buf[2] <= cmd_buf[1]; rsp_buf[3] <= 8'h0A;
                                    rsp_len <= 4'd4; rsp_idx <= 4'd0; rsp_sending <= 1'b1;
                                end else begin
                                    rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                    rsp_len <= 4'd2; rsp_idx <= 4'd0; rsp_sending <= 1'b1;
                                end
                            end
                            "K", "k": begin
                                uart_step_ce     <= 1'b1;
                                pending_step_rsp <= 2'b01;
                            end
                            "R", "r": begin
                                uart_recipe_rst <= 1'b1;
                                pending_rst_rsp <= 2'b01;
                            end
                            default: begin
                                rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                rsp_len <= 4'd2; rsp_idx <= 4'd0; rsp_sending <= 1'b1;
                            end
                        endcase
                        cmd_len <= 3'd0;
                    end
                end else if (cmd_len < 3'd4) begin
                    cmd_buf[cmd_len] <= rx_byte;
                    cmd_len          <= cmd_len + 3'd1;
                end
            end
        end
    end

    // Active-LOW onboard LEDs
    assign led_n[3:0] = ~q_bus;
    assign led_n[4]   = ~auto_en;
    assign led_n[5]   = ~heartbeat;

endmodule
