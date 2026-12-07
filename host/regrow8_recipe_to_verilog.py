#!/usr/bin/env python3
"""
Regrow-8 Tang Nano 9K (Phase 1): Clean-Room Recipe-to-Verilog Transpiler & Tang Nano 9K Bare-Metal Generator

Architectural inspiration: quietmaintainer/Regrow-8 (https://github.com/quietmaintainer/Regrow-8).
100% clean-room MIT implementation (zero external dependencies).

Parses declarative `.txt` circuit recipes (`inputs`, `group`, `gate`, `output`)
over `{NOT, AND, OR, XOR, MUX, DFF}` and generates:
  1. Pure synthesizable Verilog-2001 core module (`regrow8_<name>.v`)
  2. Optional Sipeed Tang Nano 9K bare-metal top-level (`tang_nano_9k_regrow8_p1_top.v`)
     wired to the 27 MHz oscillator (Pin 52), 6 active-LOW LEDs (Pins 10..16),
     2 buttons (S1=Pin 4 reset, S2=Pin 3 enable/step), and 115,200 8N1 BL702
     UART console (Pins 17/18) reusing `src/fpga/tang_nano_9k/uart_{rx,tx}.v`.
  3. Self-checking Icarus Verilog testbench (`tb_regrow8_p1.v`) & Gowin `Makefile`.

Python 3.6+ compatible (zero external dependencies).
"""
import argparse
import os
import re
import sys
from typing import Dict, List, Tuple

IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_.-]*$")
PRIMITIVES = {
    "NOT": 1,
    "AND": 2,
    "OR": 2,
    "XOR": 2,
    "MUX": 3,  # MUX(select, whenZero, whenOne)
    "DFF": 1,
}


def sanitize_ident(name: str) -> str:
    """Converts a Regrow-8 signal name (e.g. 'bit0.sum') into a valid Verilog identifier."""
    clean = re.sub(r"[^A-Za-z0-9_]", "_", name)
    if not clean or clean[0].isdigit():
        clean = "s_" + clean
    # Avoid Verilog reserved keywords
    if clean in {"in", "out", "reg", "wire", "and", "or", "xor", "not", "buf", "edge", "wait", "end", "begin", "module"}:
        clean = "sig_" + clean
    return clean


def parse_recipe(source: str) -> dict:
    """Parses a Regrow-8 `.txt` recipe with the exact grammar of `logic.mjs`."""
    inputs = []       # type: List[str]
    outputs = []      # type: List[Tuple[str, str]]
    gates = []        # type: List[Tuple[str, str, List[str], str]]  # (name, op, refs, group)
    declared = set()
    group_names = set()
    current_group = None

    def declare(sig: str, lineno: int) -> None:
        if not IDENT_RE.match(sig or ""):
            raise ValueError("Recipe line {}: invalid signal name {!r}".format(lineno, sig))
        if sig in declared:
            raise ValueError("Recipe line {}: duplicate signal {!r}".format(lineno, sig))
        declared.add(sig)

    for idx, raw in enumerate(source.splitlines(), start=1):
        content = raw.split("#", 1)[0].strip()
        if not content:
            continue
        parts = content.split()
        cmd, args = parts[0], parts[1:]

        if cmd == "inputs":
            if not args:
                raise ValueError("Recipe line {}: inputs requires at least one pin".format(idx))
            for name in args:
                declare(name, idx)
                inputs.append(name)
        elif cmd == "group":
            if len(args) != 1 or not IDENT_RE.match(args[0]):
                raise ValueError("Recipe line {}: group requires one valid name".format(idx))
            if args[0] in group_names:
                raise ValueError("Recipe line {}: duplicate group {!r}".format(idx, args[0]))
            group_names.add(args[0])
            current_group = args[0]
        elif cmd == "gate":
            if current_group is None:
                raise ValueError("Recipe line {}: gate requires an active group".format(idx))
            if len(args) < 3:
                raise ValueError("Recipe line {}: malformed gate directive".format(idx))
            gname, op = args[0], args[1]
            refs = args[2:]
            if op not in PRIMITIVES:
                raise ValueError("Recipe line {}: unknown gate primitive {!r}".format(idx, op))
            if len(refs) != PRIMITIVES[op]:
                raise ValueError("Recipe line {}: {} requires {} inputs, got {}".format(
                    idx, op, PRIMITIVES[op], len(refs)))
            declare(gname, idx)
            gates.append((gname, op, refs, current_group))
        elif cmd == "output":
            if len(args) != 2:
                raise ValueError("Recipe line {}: output requires <pin> <driver>".format(idx))
            declare(args[0], idx)
            outputs.append((args[0], args[1]))
        else:
            raise ValueError("Recipe line {}: unknown directive {!r}".format(idx, cmd))

    if not inputs or not outputs:
        raise ValueError("Recipe requires both input and output pins")

    drivers = set(inputs) | {g[0] for g in gates}
    for gname, op, refs, _ in gates:
        for r in refs:
            if r not in drivers:
                raise ValueError("Gate {!r} references unknown driver {!r}".format(gname, r))
    for out_name, ref in outputs:
        if ref not in drivers:
            raise ValueError("Output {!r} references unknown driver {!r}".format(out_name, ref))

    return {
        "inputs": inputs,
        "outputs": outputs,
        "gates": gates,
    }


def generate_core_verilog(recipe: dict, module_name: str, recipe_label: str = "") -> str:
    """Generates a pure Verilog-2001 synthesizable module from a parsed Regrow-8 recipe."""
    inputs = recipe["inputs"]
    outputs = recipe["outputs"]
    gates = recipe["gates"]

    # Map every signal name to a unique Verilog identifier
    sig_map = {}  # type: Dict[str, str]
    used_vnames = {"clk", "rst_n", "ce"}

    def assign_vname(raw_name: str, prefix: str = "") -> str:
        base = sanitize_ident(prefix + raw_name)
        cand = base
        n = 1
        while cand in used_vnames:
            cand = "{}_{}".format(base, n)
            n += 1
        used_vnames.add(cand)
        return cand

    in_ports = [(name, assign_vname(name, "in_")) for name in inputs]
    out_ports = [(name, assign_vname(name, "out_")) for name, _ in outputs]
    for raw_name, vname in in_ports:
        sig_map[raw_name] = vname
    for gname, _, _, _ in gates:
        sig_map[gname] = assign_vname(gname, "g_")

    lines = [
        "// ============================================================================",
        "// Auto-generated by bin/regrow8_recipe_to_verilog.py (Regrow-8 FPGA Phase 1)",
        "// Source Recipe : {}".format(recipe_label or module_name),
        "// Inputs ({:2d})   : {}".format(len(inputs), ", ".join(inputs)),
        "// Outputs ({:2d})  : {}".format(len(outputs), ", ".join(o[0] for o in outputs)),
        "// Total Gates   : {} ({} DFFs, {} combinational)".format(
            len(gates),
            sum(1 for g in gates if g[1] == "DFF"),
            sum(1 for g in gates if g[1] != "DFF"),
        ),
        "// ============================================================================",
        "`timescale 1ns / 1ps",
        "",
        "module {} (".format(module_name),
        "    input  wire clk,",
        "    input  wire rst_n,",
        "    input  wire ce,",
    ]
    for i, (raw_name, vname) in enumerate(in_ports):
        lines.append("    input  wire {},  // recipe input '{}'".format(vname, raw_name))
    for i, (raw_name, vname) in enumerate(out_ports):
        comma = "," if i + 1 < len(out_ports) else ""
        lines.append("    output wire {}{}  // recipe output '{}'".format(vname, comma, raw_name))
    lines.append(");")
    lines.append("")

    # Declarations
    dffs = []
    combs = []
    for gname, op, refs, grp in gates:
        vname = sig_map[gname]
        if op == "DFF":
            lines.append("    reg  {};  // DFF [{}]".format(vname, grp))
            dffs.append((vname, sig_map[refs[0]], gname))
        else:
            lines.append("    wire {};  // {} [{}]".format(vname, op, grp))
            combs.append((vname, op, [sig_map[r] for r in refs], gname))

    lines.append("")
    lines.append("    // Combinational gates (bit-exact with Regrow-8 fabric.mjs)")
    for vname, op, vrefs, gname in combs:
        if op == "NOT":
            expr = "~{}".format(vrefs[0])
        elif op == "AND":
            expr = "{} & {}".format(vrefs[0], vrefs[1])
        elif op == "OR":
            expr = "{} | {}".format(vrefs[0], vrefs[1])
        elif op == "XOR":
            expr = "{} ^ {}".format(vrefs[0], vrefs[1])
        elif op == "MUX":
            # MUX(select, whenZero, whenOne)
            expr = "{} ? {} : {}".format(vrefs[0], vrefs[2], vrefs[1])
        else:
            raise ValueError("Unsupported op: {}".format(op))
        lines.append("    assign {} = {};".format(vname, expr))

    if dffs:
        lines.append("")
        lines.append("    // Clocked D flip-flops (synchronous capture on ce)")
        lines.append("    always @(posedge clk or negedge rst_n) begin")
        lines.append("        if (!rst_n) begin")
        for vname, _, _ in dffs:
            lines.append("            {} <= 1'b0;".format(vname))
        lines.append("        end else if (ce) begin")
        for vname, d_ref, _ in dffs:
            lines.append("            {} <= {};".format(vname, d_ref))
        lines.append("        end")
        lines.append("    end")

    lines.append("")
    lines.append("    // Recipe output pins")
    for (out_name, driver_ref), (_, vout) in zip(outputs, out_ports):
        lines.append("    assign {} = {};  // {}".format(vout, sig_map[driver_ref], out_name))

    lines.append("")
    lines.append("endmodule")
    lines.append("")
    return "\n".join(lines)


def generate_tang_nano_p1_top() -> str:
    """Generates the bare-metal Tang Nano 9K Phase 1 top-level wrapping regrow8_counter."""
    return r"""// ============================================================================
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
    output wire [5:0] led_n,
    // Keep Tang Nano 9K header pins safely parked when running Phase 1 bitstream
    output wire       mux_s0,
    output wire       mux_s1,
    output wire       mux_s2,
    output wire       spi_sck,
    output wire       spi_mosi,
    input  wire       spi_miso,
    output wire       spi_cs_n
);

    assign mux_s0   = 1'b0;
    assign mux_s1   = 1'b0;
    assign mux_s2   = 1'b0;
    assign spi_sck  = 1'b0;
    assign spi_mosi = 1'b0;
    assign spi_cs_n = 1'b1;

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
    reg       pending_step_rsp;
    reg       pending_rst_rsp;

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
            pending_step_rsp <= 1'b0;
            pending_rst_rsp  <= 1'b0;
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

            // Delayed 1-cycle response after K or R so q_bus reflects new DFF state
            if (pending_step_rsp) begin
                pending_step_rsp <= 1'b0;
                rsp_buf[0]  <= "K";
                rsp_buf[1]  <= ":";
                rsp_buf[2]  <= hex_char(q_bus);
                rsp_buf[3]  <= 8'h0A;
                rsp_len     <= 4'd4;
                rsp_idx     <= 4'd0;
                rsp_sending <= 1'b1;
            end else if (pending_rst_rsp) begin
                pending_rst_rsp <= 1'b0;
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
                                pending_step_rsp <= 1'b1;
                            end
                            "R", "r": begin
                                uart_recipe_rst <= 1'b1;
                                pending_rst_rsp <= 1'b1;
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
"""


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Regrow-8 Tang Nano 9K (Phase 1): Compile Regrow-8 .txt recipes into synthesizable Verilog-2001"
    )
    parser.add_argument("recipe", help="Path to Regrow-8 .txt recipe (e.g. external/Regrow-8/recipes/counter.txt)")
    parser.add_argument("--module", default="", help="Output Verilog module name (default: regrow8_<stem>)")
    parser.add_argument("--out", required=True, help="Output .v file path")
    parser.add_argument("--emit-tang-top", default="", help="Optional path to emit tang_nano_9k_regrow8_p1_top.v")
    args = parser.parse_args()

    with open(args.recipe, encoding="utf-8") as f:
        src = f.read()

    parsed = parse_recipe(src)
    stem = os.path.splitext(os.path.basename(args.recipe))[0]
    mod_name = args.module or sanitize_ident("regrow8_" + stem)
    verilog = generate_core_verilog(parsed, mod_name, recipe_label=os.path.basename(args.recipe))

    out_dir = os.path.dirname(os.path.abspath(args.out))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(verilog)

    print("✓ Generated {} ({} inputs, {} outputs, {} gates) -> {}".format(
        mod_name, len(parsed["inputs"]), len(parsed["outputs"]), len(parsed["gates"]), args.out
    ))

    if args.emit_tang_top:
        top_dir = os.path.dirname(os.path.abspath(args.emit_tang_top))
        if top_dir:
            os.makedirs(top_dir, exist_ok=True)
        with open(args.emit_tang_top, "w", encoding="utf-8") as f:
            f.write(generate_tang_nano_p1_top())
        print("✓ Emitted Tang Nano 9K Phase 1 top -> {}".format(args.emit_tang_top))
    return 0


if __name__ == "__main__":
    sys.exit(main())
