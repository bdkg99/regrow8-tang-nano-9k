// ============================================================================
// Regrow-8 Tang Nano 9K (Phase 2): Sipeed Tang Nano 9K Dual-Core Self-Healing Regrow-8 Top
// Target Device: Gowin GW1NR-LV9QN88PC6/I5 (GW1N-9C) — Zero External Wiring
//
// Instantiates TWO completely independent BSRAM-backed Regrow-8 soft-fabric
// cores (Core 0 = Peer A, Core 1 = Peer B), each 32x32 tiles x 12 wire tracks
// with isolated hardware `dead_ram` stuck-at-0 fault masks!
//
// UART ASCII Console (115,200 8N1 on BL702 USB-UART Pins 17/18):
//   P                               -> P:RG8_2X32 (or 2X16)
//   Z<C>                            -> Z:<C>:OK   (clear core C=0|1)
//   W<C><TTT><CCCCC><18-hex-wires>  -> W:<C>:OK | W:<C>:DEAD
//   D<C><TTT>                       -> D:<C>:OK   (permanent stuck-at-0 fault)
//   B<C><TTT>                       -> B:<C>:<0|1>(hardware probe health)
//   I<C><HHHH>                      -> I:<C>:OK   (drive 16-bit in_pads)
//   O<C>                            -> O:<C>:<HHHH>(read 16-bit out_pads)
//   K<NN>                           -> K:OK       (step NN hex ticks on BOTH cores)
//   R                               -> R:OK       (rising clock edge on BOTH cores)
//   S                               -> S:<O0>:<O1>:<F0>:<F1>:<T0>
//
// Onboard LEDs & Buttons:
//   - btn_s1_n (Pin 4) : Global hardware reset
//   - btn_s2_n (Pin 3) : Hardware "Zap!" button (alternates Core 0 <-> Core 1
//                        and permanently damages next interior tile)
//   - led_n[1:0]       : Core 0 live output bits out0[1:0]
//   - led_n[3:2]       : Core 1 live output bits out1[1:0]
//   - led_n[4]         : Fault active (either core has fault_cnt > 0)
//   - led_n[5]         : Activity / repair toggle indicator
// ============================================================================
`timescale 1ns / 1ps

module tang_nano_9k_regrow8_dual_top #(
    parameter SIDE_LOG2       = 5,       // 5 -> Dual 32x32 (22/26 BSRAMs), 4 -> Dual 16x16
    parameter CLKS_PER_BIT    = 234,     // 27 MHz / 115,200 baud
    parameter DEBOUNCE_CYCLES = 540000,  // 20 ms @ 27 MHz
    parameter POR_BITS        = 12
)(
    input  wire       clk_27m,
    input  wire       btn_s1_n,
    input  wire       btn_s2_n,
    input  wire       uart_rx,
    output wire       uart_tx,
    output wire [5:0] led_n
);

    localparam TILE_BITS = 2 * SIDE_LOG2;

    // ------------------------------------------------------------------------
    // Power-On Reset & Button S1 Synchronizer
    // ------------------------------------------------------------------------
    reg [POR_BITS-1:0] por_cnt = {POR_BITS{1'b0}};
    wire por_done = &por_cnt;
    reg btn1_s1 = 1'b1, btn1_s2 = 1'b1;
    always @(posedge clk_27m) begin
        if (!por_done) por_cnt <= por_cnt + {{(POR_BITS-1){1'b0}}, 1'b1};
        btn1_s1 <= btn_s1_n;
        btn1_s2 <= btn1_s1;
    end
    wire rst_n = por_done & btn1_s2;

    // ------------------------------------------------------------------------
    // Button S2 Debouncer ("Zap!" Fault Injection Button)
    // ------------------------------------------------------------------------
    reg btn2_s1, btn2_s2, btn2_stable, btn2_prev, btn2_pulse;
    reg [19:0] btn2_cnt;
    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            btn2_s1 <= 1'b1; btn2_s2 <= 1'b1; btn2_stable <= 1'b1;
            btn2_prev <= 1'b1; btn2_cnt <= 20'd0; btn2_pulse <= 1'b0;
        end else begin
            btn2_s1 <= btn_s2_n;
            btn2_s2 <= btn2_s1;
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

    // ------------------------------------------------------------------------
    // UART RX / TX
    // ------------------------------------------------------------------------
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

    // ------------------------------------------------------------------------
    // Dual Independent Regrow-8 Soft-Fabric Cores (Core 0 & Core 1)
    // ------------------------------------------------------------------------
    reg  [15:0]          in_pads_0, in_pads_1;
    wire [15:0]          out_pads_0, out_pads_1;
    reg                  c0_clear, c0_wr, c0_dmg, c0_probe, c0_tick, c0_rise;
    reg                  c1_clear, c1_wr, c1_dmg, c1_probe, c1_tick, c1_rise;
    reg  [TILE_BITS-1:0] shared_tile_idx;
    reg  [19:0]          shared_tile_cfg;
    reg  [71:0]          shared_wire_vec;

    wire                 c0_busy, c0_done, c0_rej, c0_healthy;
    wire                 c1_busy, c1_done, c1_rej, c1_healthy;
    wire [15:0]          c0_faults, c0_ticks, c1_faults, c1_ticks;

    regrow8_soft_fabric_core #(.SIDE_LOG2(SIDE_LOG2)) u_core0 (
        .clk(clk_27m), .rst_n(rst_n),
        .in_pads(in_pads_0), .out_pads(out_pads_0),
        .cmd_clear(c0_clear), .cmd_wr_tile(c0_wr),
        .wr_tile_idx(shared_tile_idx), .wr_tile_cfg(shared_tile_cfg), .wr_wire_vec(shared_wire_vec),
        .cmd_damage(c0_dmg), .cmd_probe(c0_probe), .cmd_tick(c0_tick), .cmd_rise(c0_rise),
        .busy(c0_busy), .cmd_done(c0_done), .wr_rejected(c0_rej),
        .probe_healthy(c0_healthy), .fault_cnt(c0_faults), .tick_cnt(c0_ticks)
    );

    regrow8_soft_fabric_core #(.SIDE_LOG2(SIDE_LOG2)) u_core1 (
        .clk(clk_27m), .rst_n(rst_n),
        .in_pads(in_pads_1), .out_pads(out_pads_1),
        .cmd_clear(c1_clear), .cmd_wr_tile(c1_wr),
        .wr_tile_idx(shared_tile_idx), .wr_tile_cfg(shared_tile_cfg), .wr_wire_vec(shared_wire_vec),
        .cmd_damage(c1_dmg), .cmd_probe(c1_probe), .cmd_tick(c1_tick), .cmd_rise(c1_rise),
        .busy(c1_busy), .cmd_done(c1_done), .wr_rejected(c1_rej),
        .probe_healthy(c1_healthy), .fault_cnt(c1_faults), .tick_cnt(c1_ticks)
    );

    // ------------------------------------------------------------------------
    // Hex Conversion Helpers
    // ------------------------------------------------------------------------
    function [7:0] to_hex;
        input [3:0] n;
        begin
            to_hex = (n < 4'd10) ? (8'h30 + {4'd0, n}) : (8'h41 + {4'd0, n - 4'd10});
        end
    endfunction

    function [3:0] from_hex;
        input [7:0] ch;
        begin
            if (ch >= "0" && ch <= "9")      from_hex = ch - "0";
            else if (ch >= "A" && ch <= "F") from_hex = ch - "A" + 4'd10;
            else if (ch >= "a" && ch <= "f") from_hex = ch - "a" + 4'd10;
            else                             from_hex = 4'd0;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Command Buffer, Dispatcher & Telemetry Controller
    // Max command length: W(1)+C(1)+TTT(3)+CCCCC(5)+WIRES(18) = 28 chars
    // ------------------------------------------------------------------------
    reg [7:0]  cmd_buf [0:31];
    reg [5:0]  cmd_len;
    reg [7:0]  rsp_buf [0:31];
    reg [5:0]  rsp_len;
    reg [5:0]  rsp_idx;
    reg        rsp_sending;

    localparam [2:0] OP_NONE  = 3'd0;
    localparam [2:0] OP_CLEAR = 3'd1;
    localparam [2:0] OP_WR    = 3'd2;
    localparam [2:0] OP_DMG   = 3'd3;
    localparam [2:0] OP_PROBE = 3'd4;
    localparam [2:0] OP_TICK  = 3'd5;
    localparam [2:0] OP_RISE  = 3'd6;

    reg [2:0]  active_op;
    reg        active_core;
    reg [7:0]  ticks_rem;
    reg        activity_led;
    reg        zap_core_sel;
    reg [TILE_BITS-1:0] zap_cursor;

    wire [11:0] parsed_tile12 = {from_hex(cmd_buf[2]), from_hex(cmd_buf[3]), from_hex(cmd_buf[4])};
    wire [19:0] parsed_cfg20  = {
        from_hex(cmd_buf[5]), from_hex(cmd_buf[6]), from_hex(cmd_buf[7]),
        from_hex(cmd_buf[8]), from_hex(cmd_buf[9])
    };
    wire [71:0] parsed_wire72 = {
        from_hex(cmd_buf[10]), from_hex(cmd_buf[11]), from_hex(cmd_buf[12]), from_hex(cmd_buf[13]),
        from_hex(cmd_buf[14]), from_hex(cmd_buf[15]), from_hex(cmd_buf[16]), from_hex(cmd_buf[17]),
        from_hex(cmd_buf[18]), from_hex(cmd_buf[19]), from_hex(cmd_buf[20]), from_hex(cmd_buf[21]),
        from_hex(cmd_buf[22]), from_hex(cmd_buf[23]), from_hex(cmd_buf[24]), from_hex(cmd_buf[25]),
        from_hex(cmd_buf[26]), from_hex(cmd_buf[27])
    };

    wire both_idle = (!c0_busy && !c1_busy);

    always @(posedge clk_27m or negedge rst_n) begin
        if (!rst_n) begin
            cmd_len         <= 6'd0;
            rsp_len         <= 6'd0;
            rsp_idx         <= 6'd0;
            rsp_sending     <= 1'b0;
            tx_start        <= 1'b0;
            tx_byte         <= 8'd0;
            in_pads_0       <= 16'd0;
            in_pads_1       <= 16'd0;
            c0_clear        <= 1'b0; c0_wr <= 1'b0; c0_dmg <= 1'b0; c0_probe <= 1'b0; c0_tick <= 1'b0; c0_rise <= 1'b0;
            c1_clear        <= 1'b0; c1_wr <= 1'b0; c1_dmg <= 1'b0; c1_probe <= 1'b0; c1_tick <= 1'b0; c1_rise <= 1'b0;
            shared_tile_idx <= {TILE_BITS{1'b0}};
            shared_tile_cfg <= 20'd0;
            shared_wire_vec <= 72'd0;
            active_op       <= OP_NONE;
            active_core     <= 1'b0;
            ticks_rem       <= 8'd0;
            activity_led    <= 1'b0;
            zap_core_sel    <= 1'b0;
            zap_cursor      <= {{(TILE_BITS-5){1'b0}}, 5'd17}; // interior tile
        end else begin
            tx_start <= 1'b0;
            c0_clear <= 1'b0; c0_wr <= 1'b0; c0_dmg <= 1'b0; c0_probe <= 1'b0; c0_tick <= 1'b0; c0_rise <= 1'b0;
            c1_clear <= 1'b0; c1_wr <= 1'b0; c1_dmg <= 1'b0; c1_probe <= 1'b0; c1_tick <= 1'b0; c1_rise <= 1'b0;

            // Physical Button S2 ("Zap!"): permanently damage one interior site on alternating cores
            if (btn2_pulse && active_op == OP_NONE && both_idle) begin
                shared_tile_idx <= zap_cursor;
                if (!zap_core_sel) c0_dmg <= 1'b1;
                else               c1_dmg <= 1'b1;
                zap_core_sel <= ~zap_core_sel;
                zap_cursor   <= zap_cursor + {{(TILE_BITS-4){1'b0}}, 4'd7};
                activity_led <= ~activity_led;
            end

            // Track completion of multi-cycle core commands
            if (active_op != OP_NONE) begin
                case (active_op)
                    OP_CLEAR: begin
                        if ((active_core == 1'b0 && c0_done) || (active_core == 1'b1 && c1_done)) begin
                            rsp_buf[0] <= "Z"; rsp_buf[1] <= ":";
                            rsp_buf[2] <= active_core ? "1" : "0";
                            rsp_buf[3] <= ":"; rsp_buf[4] <= "O"; rsp_buf[5] <= "K"; rsp_buf[6] <= 8'h0A;
                            rsp_len <= 6'd7; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                            active_op <= OP_NONE;
                        end
                    end
                    OP_WR: begin
                        if ((active_core == 1'b0 && c0_done) || (active_core == 1'b1 && c1_done)) begin
                            rsp_buf[0] <= "W"; rsp_buf[1] <= ":";
                            rsp_buf[2] <= active_core ? "1" : "0";
                            rsp_buf[3] <= ":";
                            if ((active_core == 1'b0 && c0_rej) || (active_core == 1'b1 && c1_rej)) begin
                                rsp_buf[4] <= "D"; rsp_buf[5] <= "E"; rsp_buf[6] <= "A"; rsp_buf[7] <= "D";
                                rsp_buf[8] <= 8'h0A;
                                rsp_len <= 6'd9;
                            end else begin
                                rsp_buf[4] <= "O"; rsp_buf[5] <= "K"; rsp_buf[6] <= 8'h0A;
                                rsp_len <= 6'd7;
                            end
                            rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                            active_op <= OP_NONE;
                        end
                    end
                    OP_DMG: begin
                        if ((active_core == 1'b0 && c0_done) || (active_core == 1'b1 && c1_done)) begin
                            rsp_buf[0] <= "D"; rsp_buf[1] <= ":";
                            rsp_buf[2] <= active_core ? "1" : "0";
                            rsp_buf[3] <= ":"; rsp_buf[4] <= "O"; rsp_buf[5] <= "K"; rsp_buf[6] <= 8'h0A;
                            rsp_len <= 6'd7; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                            active_op <= OP_NONE;
                        end
                    end
                    OP_PROBE: begin
                        if ((active_core == 1'b0 && c0_done) || (active_core == 1'b1 && c1_done)) begin
                            rsp_buf[0] <= "B"; rsp_buf[1] <= ":";
                            rsp_buf[2] <= active_core ? "1" : "0";
                            rsp_buf[3] <= ":";
                            rsp_buf[4] <= ((active_core == 1'b0) ? c0_healthy : c1_healthy) ? "1" : "0";
                            rsp_buf[5] <= 8'h0A;
                            rsp_len <= 6'd6; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                            active_op <= OP_NONE;
                        end
                    end
                    OP_TICK: begin
                        if (c0_done) begin
                            if (ticks_rem > 8'd1) begin
                                ticks_rem <= ticks_rem - 8'd1;
                                c0_tick   <= 1'b1;
                                c1_tick   <= 1'b1;
                            end else begin
                                rsp_buf[0] <= "K"; rsp_buf[1] <= ":";
                                rsp_buf[2] <= "O"; rsp_buf[3] <= "K"; rsp_buf[4] <= 8'h0A;
                                rsp_len <= 6'd5; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                active_op <= OP_NONE;
                            end
                        end
                    end
                    OP_RISE: begin
                        if (c0_done) begin
                            rsp_buf[0] <= "R"; rsp_buf[1] <= ":";
                            rsp_buf[2] <= "O"; rsp_buf[3] <= "K"; rsp_buf[4] <= 8'h0A;
                            rsp_len <= 6'd5; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                            active_op <= OP_NONE;
                        end
                    end
                    default: active_op <= OP_NONE;
                endcase
            end

            // UART TX Pump
            if (rsp_sending && !tx_busy && !tx_start) begin
                tx_byte  <= rsp_buf[rsp_idx];
                tx_start <= 1'b1;
                if (rsp_idx + 6'd1 >= rsp_len) begin
                    rsp_sending <= 1'b0;
                end else begin
                    rsp_idx <= rsp_idx + 6'd1;
                end
            end

            // UART RX Parser
            if (rx_valid) begin
                if (rx_byte == 8'h0A || rx_byte == 8'h0D) begin
                    if (cmd_len > 6'd0) begin
                        if (active_op != OP_NONE || !both_idle) begin
                            rsp_buf[0] <= "!"; rsp_buf[1] <= 8'h0A;
                            rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                        end else begin
                            case (cmd_buf[0])
                                "P", "p": begin
                                    rsp_buf[0] <= "P"; rsp_buf[1] <= ":";
                                    rsp_buf[2] <= "R"; rsp_buf[3] <= "G"; rsp_buf[4] <= "8"; rsp_buf[5] <= "_";
                                    rsp_buf[6] <= "2"; rsp_buf[7] <= "X";
                                    rsp_buf[8] <= (SIDE_LOG2 == 5) ? "3" : "1";
                                    rsp_buf[9] <= (SIDE_LOG2 == 5) ? "2" : "6";
                                    rsp_buf[10] <= 8'h0A;
                                    rsp_len <= 6'd11; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                end
                                "Z", "z": begin
                                    if (cmd_len == 6'd2 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        active_core <= (cmd_buf[1] == "1");
                                        active_op   <= OP_CLEAR;
                                        if (cmd_buf[1] == "0") c0_clear <= 1'b1;
                                        else                   c1_clear <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "W", "w": begin
                                    if (cmd_len == 6'd28 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        active_core     <= (cmd_buf[1] == "1");
                                        active_op       <= OP_WR;
                                        shared_tile_idx <= parsed_tile12[TILE_BITS-1:0];
                                        shared_tile_cfg <= parsed_cfg20;
                                        shared_wire_vec <= parsed_wire72;
                                        activity_led    <= ~activity_led;
                                        if (cmd_buf[1] == "0") c0_wr <= 1'b1;
                                        else                   c1_wr <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "D", "d": begin
                                    if (cmd_len == 6'd5 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        active_core     <= (cmd_buf[1] == "1");
                                        active_op       <= OP_DMG;
                                        shared_tile_idx <= parsed_tile12[TILE_BITS-1:0];
                                        if (cmd_buf[1] == "0") c0_dmg <= 1'b1;
                                        else                   c1_dmg <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "B", "b": begin
                                    if (cmd_len == 6'd5 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        active_core     <= (cmd_buf[1] == "1");
                                        active_op       <= OP_PROBE;
                                        shared_tile_idx <= parsed_tile12[TILE_BITS-1:0];
                                        if (cmd_buf[1] == "0") c0_probe <= 1'b1;
                                        else                   c1_probe <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "I", "i": begin
                                    if (cmd_len == 6'd6 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        if (cmd_buf[1] == "0")
                                            in_pads_0 <= {from_hex(cmd_buf[2]), from_hex(cmd_buf[3]), from_hex(cmd_buf[4]), from_hex(cmd_buf[5])};
                                        else
                                            in_pads_1 <= {from_hex(cmd_buf[2]), from_hex(cmd_buf[3]), from_hex(cmd_buf[4]), from_hex(cmd_buf[5])};
                                        rsp_buf[0] <= "I"; rsp_buf[1] <= ":";
                                        rsp_buf[2] <= cmd_buf[1]; rsp_buf[3] <= ":";
                                        rsp_buf[4] <= "O"; rsp_buf[5] <= "K"; rsp_buf[6] <= 8'h0A;
                                        rsp_len <= 6'd7; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "O", "o": begin
                                    if (cmd_len == 6'd2 && (cmd_buf[1] == "0" || cmd_buf[1] == "1")) begin
                                        rsp_buf[0] <= "O"; rsp_buf[1] <= ":";
                                        rsp_buf[2] <= cmd_buf[1]; rsp_buf[3] <= ":";
                                        if (cmd_buf[1] == "0") begin
                                            rsp_buf[4] <= to_hex(out_pads_0[15:12]);
                                            rsp_buf[5] <= to_hex(out_pads_0[11:8]);
                                            rsp_buf[6] <= to_hex(out_pads_0[7:4]);
                                            rsp_buf[7] <= to_hex(out_pads_0[3:0]);
                                        end else begin
                                            rsp_buf[4] <= to_hex(out_pads_1[15:12]);
                                            rsp_buf[5] <= to_hex(out_pads_1[11:8]);
                                            rsp_buf[6] <= to_hex(out_pads_1[7:4]);
                                            rsp_buf[7] <= to_hex(out_pads_1[3:0]);
                                        end
                                        rsp_buf[8] <= 8'h0A;
                                        rsp_len <= 6'd9; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "K", "k": begin
                                    if (cmd_len == 6'd3) begin
                                        ticks_rem <= {from_hex(cmd_buf[1]), from_hex(cmd_buf[2])};
                                        if ({from_hex(cmd_buf[1]), from_hex(cmd_buf[2])} == 8'd0) begin
                                            rsp_buf[0] <= "K"; rsp_buf[1] <= ":";
                                            rsp_buf[2] <= "O"; rsp_buf[3] <= "K"; rsp_buf[4] <= 8'h0A;
                                            rsp_len <= 6'd5; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                        end else begin
                                            active_op <= OP_TICK;
                                            c0_tick   <= 1'b1;
                                            c1_tick   <= 1'b1;
                                        end
                                    end else begin
                                        rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                        rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                    end
                                end
                                "R", "r": begin
                                    active_op <= OP_RISE;
                                    c0_rise   <= 1'b1;
                                    c1_rise   <= 1'b1;
                                end
                                "S", "s": begin
                                    rsp_buf[0]  <= "S"; rsp_buf[1] <= ":";
                                    rsp_buf[2]  <= to_hex(out_pads_0[15:12]);
                                    rsp_buf[3]  <= to_hex(out_pads_0[11:8]);
                                    rsp_buf[4]  <= to_hex(out_pads_0[7:4]);
                                    rsp_buf[5]  <= to_hex(out_pads_0[3:0]);
                                    rsp_buf[6]  <= ":";
                                    rsp_buf[7]  <= to_hex(out_pads_1[15:12]);
                                    rsp_buf[8]  <= to_hex(out_pads_1[11:8]);
                                    rsp_buf[9]  <= to_hex(out_pads_1[7:4]);
                                    rsp_buf[10] <= to_hex(out_pads_1[3:0]);
                                    rsp_buf[11] <= ":";
                                    rsp_buf[12] <= to_hex(c0_faults[15:12]);
                                    rsp_buf[13] <= to_hex(c0_faults[11:8]);
                                    rsp_buf[14] <= to_hex(c0_faults[7:4]);
                                    rsp_buf[15] <= to_hex(c0_faults[3:0]);
                                    rsp_buf[16] <= ":";
                                    rsp_buf[17] <= to_hex(c1_faults[15:12]);
                                    rsp_buf[18] <= to_hex(c1_faults[11:8]);
                                    rsp_buf[19] <= to_hex(c1_faults[7:4]);
                                    rsp_buf[20] <= to_hex(c1_faults[3:0]);
                                    rsp_buf[21] <= ":";
                                    rsp_buf[22] <= to_hex(c0_ticks[15:12]);
                                    rsp_buf[23] <= to_hex(c0_ticks[11:8]);
                                    rsp_buf[24] <= to_hex(c0_ticks[7:4]);
                                    rsp_buf[25] <= to_hex(c0_ticks[3:0]);
                                    rsp_buf[26] <= 8'h0A;
                                    rsp_len <= 6'd27; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                end
                                default: begin
                                    rsp_buf[0] <= "?"; rsp_buf[1] <= 8'h0A;
                                    rsp_len <= 6'd2; rsp_idx <= 6'd0; rsp_sending <= 1'b1;
                                end
                            endcase
                        end
                        cmd_len <= 6'd0;
                    end
                end else if (cmd_len < 6'd31) begin
                    cmd_buf[cmd_len] <= rx_byte;
                    cmd_len          <= cmd_len + 6'd1;
                end
            end
        end
    end

    // Active-LOW onboard LEDs
    assign led_n[1:0] = ~out_pads_0[1:0];
    assign led_n[3:2] = ~out_pads_1[1:0];
    assign led_n[4]   = ~((c0_faults != 16'd0) || (c1_faults != 16'd0));
    assign led_n[5]   = ~activity_led;

endmodule
