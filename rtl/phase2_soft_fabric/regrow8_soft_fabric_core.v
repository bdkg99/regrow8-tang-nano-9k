// ============================================================================
// Regrow-8 Tang Nano 9K (Phase 2): Bare-Metal BSRAM-Backed Regrow-8 Soft-Fabric Core
// Target Device: Gowin GW1NR-LV9QN88PC6/I5 (Sipeed Tang Nano 9K)
//
// Faithful hardware implementation of Regrow-8's virtual FPGA fabric
// (`external/Regrow-8/examples/machine_recipe/fabric.mjs`):
// Upstream credit: https://github.com/quietmaintainer/Regrow-8 &
// https://github.com/quietmaintainer/automaton-worm
// (MIT License, Copyright (c) 2026 automaton-worm contributors).
//   - Parameterized SIDE = 2**SIDE_LOG2 (default SIDE_LOG2=5 -> 32x32 = 1024 tiles)
//   - 12 independently switched wire tracks per tile (codes 0..49):
//       0       : open (reads 0)
//       1       : local gate/pad driver
//       2..13   : West  neighbor (x-1, y) track 0..11
//       14..25  : East  neighbor (x+1, y) track 0..11
//       26..37  : North neighbor (x, y-1) track 0..11
//       38..49  : South neighbor (x, y+1) track 0..11
//   - 9 primitives matching logic.mjs:
//       0=BLANK, 1=IN, 2=OUT, 3=NOT, 4=AND, 5=OR, 6=XOR, 7=MUX(s,d0,d1), 8=DFF
//   - Hardware-enforced stuck-at-0 fault mask (`dead_ram`):
//       * Damaged sites permanently read 0 on gate, DFF, and all 12 tracks
//       * Hardware rejects `cmd_wr_tile` writes targeting any dead site
//       * Quiescent DFF state is preserved when updating routing on an intact DFF
//   - BSRAM budget @ 32x32 (1024 tiles): ~11 BSRAM blocks per core
//     -> 2 completely independent 32x32 cores fit in 22 of 26 GW1NR-9 BSRAMs!
// ============================================================================
`timescale 1ns / 1ps

module regrow8_soft_fabric_core #(
    parameter SIDE_LOG2 = 5  // 5 -> 32x32 (1024 tiles), 4 -> 16x16 (256 tiles)
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // Edge I/O Pads (16 input pads, 16 output pads)
    input  wire [15:0]            in_pads,
    output reg  [15:0]            out_pads,

    // Command Interface (1-cycle strobe when !busy)
    input  wire                   cmd_clear,       // Wipe config, state & dead mask
    input  wire                   cmd_wr_tile,     // Write tile config + 12 wire codes
    input  wire [2*SIDE_LOG2-1:0] wr_tile_idx,
    input  wire [19:0]            wr_tile_cfg,     // {pad_idx[3:0], sock2[3:0], sock1[3:0], sock0[3:0], kind[3:0]}
    input  wire [71:0]            wr_wire_vec,     // 12 x 6-bit wire codes (track 0 in [5:0])
    input  wire                   cmd_damage,      // Permanently mark wr_tile_idx stuck-at-0
    input  wire                   cmd_probe,       // Probe health of wr_tile_idx (1=healthy, 0=dead)
    input  wire                   cmd_tick,        // Advance combinational & wire fabric 1 hop
    input  wire                   cmd_rise,        // Rising clock edge: capture all DFFs

    // Status & Results
    output wire                   busy,
    output reg                    cmd_done,
    output reg                    wr_rejected,     // High if cmd_wr_tile hit a dead site
    output reg                    probe_healthy,   // Result of cmd_probe
    output reg  [15:0]            fault_cnt,       // Count of permanently damaged sites
    output reg  [15:0]            tick_cnt         // Total fabric ticks executed
);

    localparam SIDE       = (1 << SIDE_LOG2);
    localparam N_TILES    = (1 << (2 * SIDE_LOG2));
    localparam TILE_BITS  = 2 * SIDE_LOG2;
    localparam WIRE_DEPTH = N_TILES * 16;

    // Primitive opcodes (exact match to logic.mjs)
    localparam [3:0] OP_BLANK = 4'd0;
    localparam [3:0] OP_IN    = 4'd1;
    localparam [3:0] OP_OUT   = 4'd2;
    localparam [3:0] OP_NOT   = 4'd3;
    localparam [3:0] OP_AND   = 4'd4;
    localparam [3:0] OP_OR    = 4'd5;
    localparam [3:0] OP_XOR   = 4'd6;
    localparam [3:0] OP_MUX   = 4'd7;
    localparam [3:0] OP_DFF   = 4'd8;

    // ------------------------------------------------------------------------
    // Synchronous BSRAM Arrays (1-cycle registered read latency)
    // ------------------------------------------------------------------------
    reg [19:0] tile_cfg_ram [0:N_TILES-1];
    reg [5:0]  wire_cfg_ram [0:WIRE_DEPTH-1];
    reg [13:0] state_a      [0:N_TILES-1];  // {dff_q, gate_val, tracks[11:0]}
    reg [13:0] state_b      [0:N_TILES-1];
    reg        dead_ram     [0:N_TILES-1];

    reg [TILE_BITS-1:0]   cfg_rd_addr;
    reg [19:0]            cfg_rd_data;
    reg [TILE_BITS+3:0]   wire_rd_addr;
    reg [5:0]             wire_rd_data;
    reg [TILE_BITS-1:0]   st_rd_addr;
    reg [13:0]            st_a_rd_data;
    reg [13:0]            st_b_rd_data;
    reg                   dead_rd_data;

    reg                   cfg_we;
    reg [TILE_BITS-1:0]   cfg_wr_addr;
    reg [19:0]            cfg_wr_data;
    reg                   wire_we;
    reg [TILE_BITS+3:0]   wire_wr_addr;
    reg [5:0]             wire_wr_data;
    reg                   st_a_we;
    reg                   st_b_we;
    reg [TILE_BITS-1:0]   st_wr_addr;
    reg [13:0]            st_wr_data;
    reg                   dead_we;
    reg [TILE_BITS-1:0]   dead_wr_addr;
    reg                   dead_wr_data;

    always @(posedge clk) begin
        if (cfg_we) tile_cfg_ram[cfg_wr_addr] <= cfg_wr_data;
        cfg_rd_data <= tile_cfg_ram[cfg_rd_addr];
    end

    always @(posedge clk) begin
        if (wire_we) wire_cfg_ram[wire_wr_addr] <= wire_wr_data;
        wire_rd_data <= wire_cfg_ram[wire_rd_addr];
    end

    always @(posedge clk) begin
        if (st_a_we) state_a[st_wr_addr] <= st_wr_data;
        st_a_rd_data <= state_a[st_rd_addr];
    end

    always @(posedge clk) begin
        if (st_b_we) state_b[st_wr_addr] <= st_wr_data;
        st_b_rd_data <= state_b[st_rd_addr];
    end

    always @(posedge clk) begin
        if (dead_we) dead_ram[dead_wr_addr] <= dead_wr_data;
        dead_rd_data <= dead_ram[st_rd_addr];
    end

    reg active_bank;
    wire [13:0] cur_st_rd = active_bank ? st_b_rd_data : st_a_rd_data;

    // ------------------------------------------------------------------------
    // Pipelined FSM States (exact 1-cycle BSRAM read alignment)
    // ------------------------------------------------------------------------
    localparam [4:0] ST_IDLE       = 5'd0;
    localparam [4:0] ST_CLEAR      = 5'd1;
    localparam [4:0] ST_WR_WAIT    = 5'd2;
    localparam [4:0] ST_WR_CHK     = 5'd3;
    localparam [4:0] ST_WR_WIRES   = 5'd4;
    localparam [4:0] ST_DMG_WAIT   = 5'd5;
    localparam [4:0] ST_DMG_CHK    = 5'd6;
    localparam [4:0] ST_DMG_WIRES  = 5'd7;
    localparam [4:0] ST_PROBE_RD   = 5'd8;
    localparam [4:0] ST_PROBE_DONE = 5'd9;
    localparam [4:0] ST_EV_A_W     = 5'd10; // self addr presented; now present W
    localparam [4:0] ST_EV_CAP_S   = 5'd11; // capture self; present E
    localparam [4:0] ST_EV_CAP_W   = 5'd12; // capture W;    present N
    localparam [4:0] ST_EV_CAP_E   = 5'd13; // capture E;    present S
    localparam [4:0] ST_EV_CAP_N   = 5'd14; // capture N;    present wire[0]
    localparam [4:0] ST_EV_CAP_SO  = 5'd15; // capture S;    present wire[1]
    localparam [4:0] ST_EV_TRACKS  = 5'd16; // capture wire[0..11]
    localparam [4:0] ST_EV_COMMIT  = 5'd17; // commit tile & advance

    reg [4:0] state;
    assign busy = (state != ST_IDLE);

    reg [TILE_BITS-1:0]   lat_tile;
    reg [19:0]            lat_cfg;
    reg [71:0]            lat_wires;
    reg                   eval_is_rise;

    reg [TILE_BITS-1:0]   cur_tile;
    reg [3:0]             trk_idx;

    reg [19:0]            ev_cfg;
    reg                   ev_dead;
    reg [13:0]            ev_self;
    reg [11:0]            ev_west;
    reg [11:0]            ev_east;
    reg [11:0]            ev_north;
    reg [11:0]            ev_south;
    reg [11:0]            ev_next_tracks;

    wire [SIDE_LOG2-1:0]  cur_x = cur_tile[SIDE_LOG2-1:0];
    wire [SIDE_LOG2-1:0]  cur_y = cur_tile[2*SIDE_LOG2-1:SIDE_LOG2];
    wire                  has_west  = (cur_x != {SIDE_LOG2{1'b0}});
    wire                  has_east  = (cur_x != {SIDE_LOG2{1'b1}});
    wire                  has_north = (cur_y != {SIDE_LOG2{1'b0}});
    wire                  has_south = (cur_y != {SIDE_LOG2{1'b1}});

    function pick_bit12;
        input [11:0] vec;
        input [3:0]  idx;
        begin
            case (idx)
                4'd0:  pick_bit12 = vec[0];
                4'd1:  pick_bit12 = vec[1];
                4'd2:  pick_bit12 = vec[2];
                4'd3:  pick_bit12 = vec[3];
                4'd4:  pick_bit12 = vec[4];
                4'd5:  pick_bit12 = vec[5];
                4'd6:  pick_bit12 = vec[6];
                4'd7:  pick_bit12 = vec[7];
                4'd8:  pick_bit12 = vec[8];
                4'd9:  pick_bit12 = vec[9];
                4'd10: pick_bit12 = vec[10];
                4'd11: pick_bit12 = vec[11];
                default: pick_bit12 = 1'b0;
            endcase
        end
    endfunction

    function sock_val;
        input [11:0] tracks;
        input [3:0]  sock;
        begin
            if (sock >= 4'd1 && sock <= 4'd12)
                sock_val = pick_bit12(tracks, sock - 4'd1);
            else
                sock_val = 1'b0;
        end
    endfunction

    function decode_wire;
        input [5:0]  code;
        input        local_drv;
        input [11:0] w_trk;
        input [11:0] e_trk;
        input [11:0] n_trk;
        input [11:0] s_trk;
        reg [5:0] diff;
        begin
            if (code == 6'd0) begin
                decode_wire = 1'b0;
            end else if (code == 6'd1) begin
                decode_wire = local_drv;
            end else if (code <= 6'd13) begin
                diff = code - 6'd2;
                decode_wire = pick_bit12(w_trk, diff[3:0]);
            end else if (code <= 6'd25) begin
                diff = code - 6'd14;
                decode_wire = pick_bit12(e_trk, diff[3:0]);
            end else if (code <= 6'd37) begin
                diff = code - 6'd26;
                decode_wire = pick_bit12(n_trk, diff[3:0]);
            end else if (code <= 6'd49) begin
                diff = code - 6'd38;
                decode_wire = pick_bit12(s_trk, diff[3:0]);
            end else begin
                decode_wire = 1'b0;
            end
        end
    endfunction

    wire [3:0] ev_kind = ev_cfg[3:0];
    wire [3:0] ev_s0   = ev_cfg[7:4];
    wire [3:0] ev_s1   = ev_cfg[11:8];
    wire [3:0] ev_s2   = ev_cfg[15:12];
    wire [3:0] ev_pad  = ev_cfg[19:16];

    wire in_a = sock_val(ev_self[11:0], ev_s0);
    wire in_b = sock_val(ev_self[11:0], ev_s1);
    wire in_c = sock_val(ev_self[11:0], ev_s2);

    reg next_gate_comb;
    reg next_dff_comb;
    always @(*) begin
        next_gate_comb = 1'b0;
        next_dff_comb  = ev_self[13];
        if (ev_dead) begin
            next_gate_comb = 1'b0;
            next_dff_comb  = 1'b0;
        end else begin
            case (ev_kind)
                OP_BLANK: next_gate_comb = 1'b0;
                OP_IN:    next_gate_comb = in_pads[ev_pad];
                OP_OUT:   next_gate_comb = in_a;
                OP_NOT:   next_gate_comb = ~in_a;
                OP_AND:   next_gate_comb = in_a & in_b;
                OP_OR:    next_gate_comb = in_a | in_b;
                OP_XOR:   next_gate_comb = in_a ^ in_b;
                OP_MUX:   next_gate_comb = in_a ? in_c : in_b;
                OP_DFF: begin
                    if (eval_is_rise) begin
                        next_dff_comb  = in_a;
                        next_gate_comb = in_a;
                    end else begin
                        next_dff_comb  = ev_self[13];
                        next_gate_comb = ev_self[13];
                    end
                end
                default:  next_gate_comb = 1'b0;
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_CLEAR;
            active_bank    <= 1'b0;
            cur_tile       <= {TILE_BITS{1'b0}};
            trk_idx        <= 4'd0;
            out_pads       <= 16'd0;
            cmd_done       <= 1'b0;
            wr_rejected    <= 1'b0;
            probe_healthy  <= 1'b0;
            fault_cnt      <= 16'd0;
            tick_cnt       <= 16'd0;
            cfg_we         <= 1'b0;
            wire_we        <= 1'b0;
            st_a_we        <= 1'b0;
            st_b_we        <= 1'b0;
            dead_we        <= 1'b0;
            cfg_rd_addr    <= {TILE_BITS{1'b0}};
            st_rd_addr     <= {TILE_BITS{1'b0}};
            wire_rd_addr   <= {(TILE_BITS+4){1'b0}};
            lat_tile       <= {TILE_BITS{1'b0}};
            lat_cfg        <= 20'd0;
            lat_wires      <= 72'd0;
            eval_is_rise   <= 1'b0;
            ev_cfg         <= 20'd0;
            ev_dead        <= 1'b0;
            ev_self        <= 14'd0;
            ev_west        <= 12'd0;
            ev_east        <= 12'd0;
            ev_north       <= 12'd0;
            ev_south       <= 12'd0;
            ev_next_tracks <= 12'd0;
        end else begin
            cmd_done <= 1'b0;
            cfg_we   <= 1'b0;
            wire_we  <= 1'b0;
            st_a_we  <= 1'b0;
            st_b_we  <= 1'b0;
            dead_we  <= 1'b0;

            case (state)
                ST_CLEAR: begin
                    cfg_we       <= 1'b1;
                    cfg_wr_addr  <= cur_tile;
                    cfg_wr_data  <= 20'd0;
                    st_a_we      <= 1'b1;
                    st_b_we      <= 1'b1;
                    st_wr_addr   <= cur_tile;
                    st_wr_data   <= 14'd0;
                    dead_we      <= 1'b1;
                    dead_wr_addr <= cur_tile;
                    dead_wr_data <= 1'b0;
                    wire_we      <= 1'b1;
                    wire_wr_addr <= {cur_tile, trk_idx};
                    wire_wr_data <= 6'd0;

                    if (trk_idx == 4'd11) begin
                        trk_idx <= 4'd0;
                        if (cur_tile == {TILE_BITS{1'b1}}) begin
                            cur_tile    <= {TILE_BITS{1'b0}};
                            active_bank <= 1'b0;
                            out_pads    <= 16'd0;
                            fault_cnt   <= 16'd0;
                            tick_cnt    <= 16'd0;
                            cmd_done    <= 1'b1;
                            state       <= ST_IDLE;
                        end else begin
                            cur_tile <= cur_tile + {{(TILE_BITS-1){1'b0}}, 1'b1};
                        end
                    end else begin
                        trk_idx <= trk_idx + 4'd1;
                    end
                end

                ST_IDLE: begin
                    if (cmd_clear) begin
                        cur_tile <= {TILE_BITS{1'b0}};
                        trk_idx  <= 4'd0;
                        state    <= ST_CLEAR;
                    end else if (cmd_wr_tile) begin
                        lat_tile    <= wr_tile_idx;
                        lat_cfg     <= wr_tile_cfg;
                        lat_wires   <= wr_wire_vec;
                        st_rd_addr  <= wr_tile_idx;
                        cfg_rd_addr <= wr_tile_idx;
                        wr_rejected <= 1'b0;
                        state       <= ST_WR_WAIT;
                    end else if (cmd_damage) begin
                        lat_tile   <= wr_tile_idx;
                        st_rd_addr <= wr_tile_idx;
                        state      <= ST_DMG_WAIT;
                    end else if (cmd_probe) begin
                        st_rd_addr <= wr_tile_idx;
                        state      <= ST_PROBE_RD;
                    end else if (cmd_tick || cmd_rise) begin
                        eval_is_rise <= cmd_rise;
                        cur_tile     <= {TILE_BITS{1'b0}};
                        cfg_rd_addr  <= {TILE_BITS{1'b0}};
                        st_rd_addr   <= {TILE_BITS{1'b0}};
                        state        <= ST_EV_A_W;
                    end
                end

                // 1-cycle BSRAM read latency before checking dead_rd_data
                ST_WR_WAIT: state <= ST_WR_CHK;

                ST_WR_CHK: begin
                    if (dead_rd_data) begin
                        wr_rejected <= 1'b1;
                        cmd_done    <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        cfg_we      <= 1'b1;
                        cfg_wr_addr <= lat_tile;
                        cfg_wr_data <= lat_cfg;
                        // Quiescent DFF preservation: only clear dff_q if gate kind changed
                        if (cfg_rd_data[3:0] != lat_cfg[3:0]) begin
                            st_a_we    <= 1'b1;
                            st_b_we    <= 1'b1;
                            st_wr_addr <= lat_tile;
                            st_wr_data <= {1'b0, 1'b0, cur_st_rd[11:0]};
                        end
                        trk_idx <= 4'd0;
                        state   <= ST_WR_WIRES;
                    end
                end

                ST_WR_WIRES: begin
                    wire_we      <= 1'b1;
                    wire_wr_addr <= {lat_tile, trk_idx};
                    wire_wr_data <= lat_wires[5:0];
                    lat_wires    <= {6'd0, lat_wires[71:6]};
                    if (trk_idx == 4'd11) begin
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end else begin
                        trk_idx <= trk_idx + 4'd1;
                    end
                end

                ST_DMG_WAIT: state <= ST_DMG_CHK;

                ST_DMG_CHK: begin
                    if (!dead_rd_data) begin
                        fault_cnt <= fault_cnt + 16'd1;
                    end
                    dead_we      <= 1'b1;
                    dead_wr_addr <= lat_tile;
                    dead_wr_data <= 1'b1;
                    cfg_we       <= 1'b1;
                    cfg_wr_addr  <= lat_tile;
                    cfg_wr_data  <= 20'd0;
                    st_a_we      <= 1'b1;
                    st_b_we      <= 1'b1;
                    st_wr_addr   <= lat_tile;
                    st_wr_data   <= 14'd0;
                    trk_idx      <= 4'd0;
                    state        <= ST_DMG_WIRES;
                end

                ST_DMG_WIRES: begin
                    wire_we      <= 1'b1;
                    wire_wr_addr <= {lat_tile, trk_idx};
                    wire_wr_data <= 6'd0;
                    if (trk_idx == 4'd11) begin
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end else begin
                        trk_idx <= trk_idx + 4'd1;
                    end
                end

                ST_PROBE_RD: state <= ST_PROBE_DONE;

                ST_PROBE_DONE: begin
                    probe_healthy <= ~dead_rd_data;
                    cmd_done      <= 1'b1;
                    state         <= ST_IDLE;
                end

                // ---- Pipelined Fabric Sweep (exact 1-cycle BSRAM alignment) ----
                ST_EV_A_W: begin
                    // cfg_rd_addr/st_rd_addr=cur_tile was latched last cycle; present W now
                    st_rd_addr <= has_west ? (cur_tile - {{(TILE_BITS-1){1'b0}}, 1'b1}) : cur_tile;
                    state      <= ST_EV_CAP_S;
                end

                ST_EV_CAP_S: begin
                    ev_cfg     <= cfg_rd_data;
                    ev_dead    <= dead_rd_data;
                    ev_self    <= cur_st_rd;
                    st_rd_addr <= has_east ? (cur_tile + {{(TILE_BITS-1){1'b0}}, 1'b1}) : cur_tile;
                    state      <= ST_EV_CAP_W;
                end

                ST_EV_CAP_W: begin
                    ev_west    <= has_west ? cur_st_rd[11:0] : 12'd0;
                    st_rd_addr <= has_north ? (cur_tile - SIDE[TILE_BITS-1:0]) : cur_tile;
                    state      <= ST_EV_CAP_E;
                end

                ST_EV_CAP_E: begin
                    ev_east    <= has_east ? cur_st_rd[11:0] : 12'd0;
                    st_rd_addr <= has_south ? (cur_tile + SIDE[TILE_BITS-1:0]) : cur_tile;
                    state      <= ST_EV_CAP_N;
                end

                ST_EV_CAP_N: begin
                    ev_north     <= has_north ? cur_st_rd[11:0] : 12'd0;
                    wire_rd_addr <= {cur_tile, 4'd0};
                    state        <= ST_EV_CAP_SO;
                end

                ST_EV_CAP_SO: begin
                    ev_south       <= has_south ? cur_st_rd[11:0] : 12'd0;
                    ev_next_tracks <= 12'd0;
                    trk_idx        <= 4'd0;
                    wire_rd_addr   <= {cur_tile, 4'd1};
                    state          <= ST_EV_TRACKS;
                end

                ST_EV_TRACKS: begin
                    ev_next_tracks[trk_idx] <= ev_dead ? 1'b0 :
                        decode_wire(wire_rd_data, ev_self[12], ev_west, ev_east, ev_north, ev_south);
                    if (trk_idx == 4'd11) begin
                        state <= ST_EV_COMMIT;
                    end else begin
                        trk_idx      <= trk_idx + 4'd1;
                        wire_rd_addr <= {cur_tile, (trk_idx + 4'd2)};
                    end
                end

                ST_EV_COMMIT: begin
                    st_wr_addr <= cur_tile;
                    st_wr_data <= {
                        next_dff_comb,
                        next_gate_comb,
                        eval_is_rise ? (ev_dead ? 12'd0 : ev_self[11:0]) : ev_next_tracks
                    };
                    if (active_bank) st_a_we <= 1'b1;
                    else             st_b_we <= 1'b1;

                    if (ev_kind == OP_OUT) begin
                        out_pads[ev_pad] <= ev_dead ? 1'b0 : next_gate_comb;
                    end

                    if (cur_tile == {TILE_BITS{1'b1}}) begin
                        active_bank <= ~active_bank;
                        if (!eval_is_rise) tick_cnt <= tick_cnt + 16'd1;
                        cmd_done    <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        cur_tile    <= cur_tile + {{(TILE_BITS-1){1'b0}}, 1'b1};
                        cfg_rd_addr <= cur_tile + {{(TILE_BITS-1){1'b0}}, 1'b1};
                        st_rd_addr  <= cur_tile + {{(TILE_BITS-1){1'b0}}, 1'b1};
                        state       <= ST_EV_A_W;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
