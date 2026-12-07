#!/usr/bin/env python3
"""
Automated verification suite for `host/verilog_to_regrow8_recipe.py`:
  1. Behavioral Verilog -> Regrow-8 `.txt` Recipe -> Gate-Level Verilog round-trip
     with cycle-accurate `iverilog`/`vvp` equivalence checking (`counter4_behav`, `crc4_sieve`).
  2. Constant `1'b0` / `1'b1` synthesis (`const.zero` / `const.one`) round-trip check.
  3. Optional upstream `quietmaintainer/Regrow-8` Node.js `32x32` fabric growth +
     10% permanent stuck-at-0 fault injection + autonomous self-healing verification.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HOST_DIR = os.path.dirname(os.path.realpath(__file__))
REPO_ROOT = os.path.dirname(HOST_DIR)
if HOST_DIR not in sys.path:
    sys.path.insert(0, HOST_DIR)

from cleanroom_placer_router import place_and_route_recipe
from regrow8_recipe_to_verilog import generate_core_verilog, parse_recipe
from regrow8_tang_host import SimTangDualRegrow8, format_write_cmd, pack_tile_cfg, pack_wire_vec, stream_layout_to_core
from verilog_to_regrow8_recipe import compile_verilog_to_recipe, find_yosys


def find_iverilog():
    for cand in (
        shutil.which("iverilog"),
        os.path.expanduser("~/oss-cad-suite/bin/iverilog"),
        "/usr/bin/iverilog",
    ):
        if cand and os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def find_vvp(iverilog_bin):
    sibling = os.path.join(os.path.dirname(iverilog_bin), "vvp")
    if os.path.isfile(sibling) and os.access(sibling, os.X_OK):
        return sibling
    return shutil.which("vvp")


class TestVerilogToRegrow8Recipe(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.yosys = find_yosys()
        cls.iverilog = find_iverilog()
        if not cls.iverilog:
            raise unittest.SkipTest("iverilog not installed")
        cls.vvp = find_vvp(cls.iverilog)

    def _run_sim(self, tmpdir, sources, tb_code):
        tb_path = os.path.join(tmpdir, "tb.v")
        vvp_out = os.path.join(tmpdir, "sim.vvp")
        with open(tb_path, "w", encoding="utf-8") as f:
            f.write(tb_code)
        subprocess.run([self.iverilog, "-g2005", "-o", vvp_out] + sources + [tb_path], check=True)
        proc = subprocess.run(
            [self.vvp, vvp_out],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
            check=True,
        )
        return proc.stdout

    def test_counter4_roundtrip_cycle_exact(self):
        src_v = os.path.join(REPO_ROOT, "examples", "counter4_behav.v")
        recipe_txt = compile_verilog_to_recipe([src_v], yosys_bin=self.yosys)
        parsed = parse_recipe(recipe_txt)
        self.assertEqual(parsed["inputs"], ["enable", "rst"])
        self.assertEqual([o[0] for o in parsed["outputs"]], ["q0", "q1", "q2", "q3"])

        gen_v = generate_core_verilog(parsed, "compiled_counter4", "counter4_behav.txt")
        with tempfile.TemporaryDirectory() as tmpdir:
            gen_path = os.path.join(tmpdir, "compiled_counter4.v")
            with open(gen_path, "w", encoding="utf-8") as f:
                f.write(gen_v)

            tb = """`timescale 1ns/1ps
module tb;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst_n = 1;
    reg enable = 0;
    reg rst = 1;
    wire [3:0] q_ref;
    wire q0, q1, q2, q3;
    wire [3:0] q_dut = {q3, q2, q1, q0};

    counter4_behav u_ref (.clk(clk), .enable(enable), .rst(rst), .q(q_ref));
    compiled_counter4 u_dut (
        .clk(clk), .rst_n(rst_n), .ce(1'b1),
        .in_enable(enable), .in_rst(rst),
        .out_q0(q0), .out_q1(q1), .out_q2(q2), .out_q3(q3)
    );

    integer i, errs = 0;
    reg [15:0] lfsr = 16'hACE1;
    initial begin
        @(posedge clk); #1;
        rst = 0;
        for (i = 0; i < 128; i = i + 1) begin
            lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
            enable = lfsr[0];
            rst = (lfsr[4:1] == 4'b1111);
            @(posedge clk); #1;
            if (q_ref !== q_dut) begin
                $display("MISMATCH cycle %0d: ref=%b dut=%b", i, q_ref, q_dut);
                errs = errs + 1;
            end
        end
        if (errs == 0) $display("PASS_COUNTER4_128");
        $finish;
    end
endmodule
"""
            out = self._run_sim(tmpdir, [src_v, gen_path], tb)
            self.assertIn("PASS_COUNTER4_128", out)

    def test_crc4_sieve_roundtrip_cycle_exact(self):
        src_v = os.path.join(REPO_ROOT, "examples", "crc4_sieve.v")
        recipe_txt = compile_verilog_to_recipe([src_v], yosys_bin=self.yosys)
        parsed = parse_recipe(recipe_txt)
        self.assertEqual(parsed["inputs"], ["clr", "bit_en", "bit_in"])
        self.assertEqual(
            [o[0] for o in parsed["outputs"]],
            ["crc0", "crc1", "crc2", "crc3", "valid_zero"],
        )

        gen_v = generate_core_verilog(parsed, "compiled_crc4", "crc4_sieve.txt")
        with tempfile.TemporaryDirectory() as tmpdir:
            gen_path = os.path.join(tmpdir, "compiled_crc4.v")
            with open(gen_path, "w", encoding="utf-8") as f:
                f.write(gen_v)

            tb = """`timescale 1ns/1ps
module tb;
    reg clk = 0;
    always #5 clk = ~clk;
    reg clr = 1, bit_en = 0, bit_in = 0;
    wire [3:0] crc_ref;
    wire vz_ref;
    wire c0, c1, c2, c3, vz_dut;
    wire [3:0] crc_dut = {c3, c2, c1, c0};

    crc4_sieve u_ref (.clk(clk), .clr(clr), .bit_en(bit_en), .bit_in(bit_in), .crc(crc_ref), .valid_zero(vz_ref));
    compiled_crc4 u_dut (
        .clk(clk), .rst_n(1'b1), .ce(1'b1),
        .in_clr(clr), .in_bit_en(bit_en), .in_bit_in(bit_in),
        .out_crc0(c0), .out_crc1(c1), .out_crc2(c2), .out_crc3(c3), .out_valid_zero(vz_dut)
    );

    integer i, errs = 0;
    reg [15:0] lfsr = 16'hBEEF;
    initial begin
        @(posedge clk); #1;
        clr = 0;
        for (i = 0; i < 128; i = i + 1) begin
            lfsr = {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
            clr = (lfsr[6:3] == 4'b0000);
            bit_en = lfsr[1];
            bit_in = lfsr[0];
            @(posedge clk); #1;
            if (crc_ref !== crc_dut || vz_ref !== vz_dut) begin
                $display("MISMATCH cycle %0d: ref=%b/%b dut=%b/%b", i, crc_ref, vz_ref, crc_dut, vz_dut);
                errs = errs + 1;
            end
        end
        if (errs == 0) $display("PASS_CRC4_128");
        $finish;
    end
endmodule
"""
            out = self._run_sim(tmpdir, [src_v, gen_path], tb)
            self.assertIn("PASS_CRC4_128", out)

    def test_constant_tieoffs_synthesized_cleanly(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            src_v = os.path.join(tmpdir, "const_demo.v")
            with open(src_v, "w", encoding="utf-8") as f:
                f.write(
                    "module const_demo(input wire a, output wire [2:0] y);\n"
                    "  assign y = {1'b1, ~a, 1'b0};\n"
                    "endmodule\n"
                )
            recipe_txt = compile_verilog_to_recipe([src_v], yosys_bin=self.yosys)
            parsed = parse_recipe(recipe_txt)
            gen_v = generate_core_verilog(parsed, "compiled_const", "const_demo.txt")
            gen_path = os.path.join(tmpdir, "compiled_const.v")
            with open(gen_path, "w", encoding="utf-8") as f:
                f.write(gen_v)

            tb = """`timescale 1ns/1ps
module tb;
    reg a = 0;
    wire y0, y1, y2;
    compiled_const u_dut (.clk(1'b0), .rst_n(1'b1), .ce(1'b1), .in_a(a), .out_y0(y0), .out_y1(y1), .out_y2(y2));
    initial begin
        a = 0; #5; if ({y2, y1, y0} !== 3'b110) $stop;
        a = 1; #5; if ({y2, y1, y0} !== 3'b100) $stop;
        $display("PASS_CONST_TIEOFFS");
        $finish;
    end
endmodule
"""
            out = self._run_sim(tmpdir, [gen_path], tb)
            self.assertIn("PASS_CONST_TIEOFFS", out)

    def test_cleanroom_soft_fabric_10pct_damage_self_healing(self):
        src_v = os.path.join(REPO_ROOT, "examples", "crc4_sieve.v")
        recipe_txt = compile_verilog_to_recipe([src_v], yosys_bin=self.yosys)

        def eval_packet_on_core(sim, settle_ticks, bits):
            # clr=1 (bit0), bit_en=0 (bit1), bit_in=0 (bit2) -> 0x0001
            sim.transact("I00001")
            sim.transact("K{:02X}".format(settle_ticks))
            sim.transact("R")
            sim.transact("K{:02X}".format(settle_ticks))
            for b in bits:
                # clr=0, bit_en=1 (0x0002), bit_in=b (0x0004)
                pad_val = 0x0002 | (0x0004 if b else 0x0000)
                sim.transact("I0{:04X}".format(pad_val))
                sim.transact("K{:02X}".format(settle_ticks))
                sim.transact("R")
            sim.transact("I00000")
            sim.transact("K{:02X}".format(settle_ticks))
            out_word = int(sim.transact("O0").split(":")[2], 16)
            return out_word & 0xF, (out_word >> 4) & 1

        sim = SimTangDualRegrow8(side=32)
        sim.transact("Z0")
        healthy_plan = place_and_route_recipe(recipe_txt, side=32)
        stream_layout_to_core(sim, 0, healthy_plan)
        settle = max(16, min(255, healthy_plan["criticalTicks"] + 4))
        pkt = [1, 0, 1, 1, 0, 0, 1, 0]
        crc_ok, vz_ok = eval_packet_on_core(sim, settle, pkt)
        self.assertNotEqual(crc_ok, 0)

        # Deterministically zap 10% of the 32x32 silicon array (102 tiles, including active gates!)
        rng = 0xC0FFEE
        damage_sites = []
        used_sites = [t["p"] for t in healthy_plan["tiles"] if t["k"] >= 3]
        damage_sites.extend(used_sites[:4])  # guarantee active logic gates are destroyed
        while len(damage_sites) < 102:
            rng = (rng * 1664525 + 1013904223) & 0xFFFFFFFF
            cand = (rng >> 16) % 1024
            if cand not in damage_sites:
                damage_sites.append(cand)

        sim.transact("Z0")
        for d in damage_sites:
            sim.transact("D0{:03X}".format(d))
        # Confirm hardware rejects writes to damaged sites
        self.assertEqual(sim.transact(format_write_cmd(0, damage_sites[0], pack_tile_cfg(3), 0)), "W:0:DEAD")

        healed_plan = place_and_route_recipe(recipe_txt, side=32, damage_sites=damage_sites)
        stream_layout_to_core(sim, 0, healed_plan)
        settle_healed = max(16, min(255, healed_plan["criticalTicks"] + 4))
        crc_healed, vz_healed = eval_packet_on_core(sim, settle_healed, pkt)
        self.assertEqual((crc_ok, vz_ok), (crc_healed, vz_healed))


if __name__ == "__main__":
    unittest.main()
