#!/usr/bin/env python3
"""
regrow8-tang-nano-9k: Clean-Room Behavioral Verilog -> Regrow-8 Recipe Compiler

Compiles standard synthesizable Verilog-2001 modules into declarative Regrow-8
`.txt` circuit recipes (`inputs`, `group`, `gate`, `output`) using open-source
Yosys (`synth`, `async2sync`, `dfflegalize`, `abc -g AND,OR,XOR,MUX`, `write_json`).

100% clean-room MIT implementation (zero external Python packages required;
uses `yosys` from PATH or OSS CAD Suite). Complements `regrow8_recipe_to_verilog.py`
to complete the full bidirectional loop:
  Behavioral Verilog -> Yosys -> Regrow-8 `.txt` Recipe -> Self-Healing Fabric / Gowin Bitstream

License: MIT (Copyright (c) 2026 Baruch Gurwitz, Polylithic Research Lab)
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from typing import Dict, List, Optional, Set, Tuple

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from regrow8_recipe_to_verilog import parse_recipe


def find_yosys(explicit_path: Optional[str] = None) -> str:
    """Locates the `yosys` binary from CLI arg, env var, PATH, or OSS CAD Suite."""
    candidates = []
    if explicit_path:
        candidates.append(explicit_path)
    if os.environ.get("YOSYS"):
        candidates.append(os.environ["YOSYS"])
    if os.environ.get("OSS_CAD_SUITE"):
        candidates.append(os.path.join(os.environ["OSS_CAD_SUITE"], "bin", "yosys"))
    which_hit = shutil.which("yosys")
    if which_hit:
        candidates.append(which_hit)
    candidates.extend([
        os.path.expanduser("~/oss-cad-suite/bin/yosys"),
        "/opt/oss-cad-suite/bin/yosys",
        "/usr/local/bin/yosys",
        "/opt/homebrew/bin/yosys",
    ])
    for path in candidates:
        if path and os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    raise FileNotFoundError(
        "Could not locate `yosys`. Install OSS CAD Suite / Yosys or pass --yosys /path/to/yosys."
    )


def sanitize_recipe_sig(raw: str) -> str:
    """Normalizes a signal or gate name to Regrow-8's `^[A-Za-z_][A-Za-z0-9_.-]*$` identifier grammar."""
    cleaned = re.sub(r"[^A-Za-z0-9_.-]", "_", raw.strip())
    cleaned = re.sub(r"_+", "_", cleaned).strip("_.")
    if not cleaned or not re.match(r"^[A-Za-z_]", cleaned):
        cleaned = "n_" + cleaned
    return cleaned


def run_yosys_to_json(
    verilog_files: List[str],
    top_module: Optional[str] = None,
    yosys_bin: Optional[str] = None,
) -> dict:
    """Synthesizes Verilog-2001 into a flat gate-level Yosys JSON netlist over {NOT,AND,OR,XOR,MUX,DFF_P}."""
    yosys = find_yosys(yosys_bin)
    for vf in verilog_files:
        if not os.path.isfile(vf):
            raise FileNotFoundError("Verilog source file not found: {}".format(vf))

    with tempfile.TemporaryDirectory(prefix="regrow8_yosys_") as tmpdir:
        json_out = os.path.join(tmpdir, "netlist.json")
        ys_path = os.path.join(tmpdir, "compile.ys")
        read_cmds = "\n".join(
            "read_verilog -sv {}".format(json.dumps(os.path.abspath(vf)))
            for vf in verilog_files
        )
        hier_cmd = (
            "hierarchy -check -top {}".format(top_module)
            if top_module
            else "hierarchy -check -auto-top"
        )
        ys_script = "\n".join([
            read_cmds,
            hier_cmd,
            "proc; flatten; opt_expr; opt_clean",
            "memory -nomap; opt; memory_map; opt",
            "fsm; opt",
            "async2sync",
            "techmap",
            "dfflegalize -cell $_DFF_P_ 0",
            "abc -g AND,OR,XOR,MUX",
            "opt_clean -purge",
            "write_json {}".format(json.dumps(json_out)),
            "",
        ])
        with open(ys_path, "w", encoding="utf-8") as f:
            f.write(ys_script)

        proc = subprocess.run(
            [yosys, "-q", "-s", ys_path],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            universal_newlines=True,
        )
        if proc.returncode != 0 or not os.path.isfile(json_out):
            raise RuntimeError(
                "Yosys synthesis failed (exit {}):\n{}".format(
                    proc.returncode, (proc.stderr or proc.stdout).strip()
                )
            )
        with open(json_out, "r", encoding="utf-8") as f:
            return json.load(f)


def select_top_module(netlist: dict, requested_top: Optional[str] = None) -> Tuple[str, dict]:
    modules = netlist.get("modules", {})
    if not modules:
        raise ValueError("Yosys JSON contains no modules")
    if requested_top:
        if requested_top not in modules:
            raise ValueError("Requested top module {!r} not in {}".format(requested_top, sorted(modules)))
        return requested_top, modules[requested_top]
    for name, mod in modules.items():
        attrs = mod.get("attributes", {})
        top_attr = str(attrs.get("top", "0"))
        if top_attr.endswith("1"):
            return name, mod
    first = next(iter(modules))
    return first, modules[first]


def compile_yosys_module_to_recipe(
    mod_name: str,
    mod: dict,
    clock_port: Optional[str] = None,
    group_size: int = 16,
) -> str:
    """Translates a synthesized Yosys module dictionary into a validated Regrow-8 `.txt` recipe."""
    if group_size < 1:
        raise ValueError("group_size must be >= 1")

    ports = mod.get("ports", {})
    cells = mod.get("cells", {})

    dff_cells = [c for c in cells.values() if c.get("type") == "$_DFF_P_"]
    clock_bits = set()  # type: Set[int]
    for c in dff_cells:
        for b in c.get("connections", {}).get("C", []):
            if isinstance(b, int):
                clock_bits.add(b)

    detected_clock = clock_port
    if detected_clock is None:
        for pname, pinfo in ports.items():
            if pinfo.get("direction") == "input":
                pbits = pinfo.get("bits", [])
                if len(pbits) == 1 and isinstance(pbits[0], int) and pbits[0] in clock_bits:
                    detected_clock = pname
                    break
        if detected_clock is None:
            for cand in ("clk", "clock", "i_clk"):
                if cand in ports and ports[cand].get("direction") == "input" and len(ports[cand].get("bits", [])) == 1:
                    detected_clock = cand
                    break

    if dff_cells and detected_clock is None:
        raise ValueError(
            "Module {!r} contains {} DFF(s) but no clock input port was detected; pass --clock <port>.".format(
                mod_name, len(dff_cells)
            )
        )

    used_names = set()  # type: Set[str]

    def unique_name(base: str) -> str:
        cand = sanitize_recipe_sig(base)
        if cand not in used_names:
            used_names.add(cand)
            return cand
        idx = 2
        while "{}_{}".format(cand, idx) in used_names:
            idx += 1
        out = "{}_{}".format(cand, idx)
        used_names.add(out)
        return out

    # 1. Expand input & output ports (LSB-first for multi-bit vectors, matching Regrow-8/CRC convention)
    input_pins = []          # type: List[str]
    bit_driver = {}          # type: Dict[int, str]
    output_specs = []        # type: List[Tuple[str, object]]

    for pname, pinfo in ports.items():
        if pname == detected_clock:
            continue
        direction = pinfo.get("direction")
        bits = pinfo.get("bits", [])
        if direction not in ("input", "output"):
            raise ValueError("Unsupported port direction {!r} on port {!r}".format(direction, pname))
        is_vec = len(bits) > 1
        for idx, b in enumerate(bits):
            pin_raw = "{}{}".format(pname, idx) if is_vec else pname
            pin_name = unique_name(pin_raw)
            if direction == "input":
                if not isinstance(b, int):
                    raise ValueError("Input port {!r} has constant bit {!r}".format(pname, b))
                input_pins.append(pin_name)
                bit_driver[b] = pin_name
            else:
                output_specs.append((pin_name, b))

    if not input_pins:
        raise ValueError("Module {!r} has no non-clock input pins; Regrow-8 recipes require >= 1 input.".format(mod_name))
    if not output_specs:
        raise ValueError("Module {!r} has no output pins; Regrow-8 recipes require >= 1 output.".format(mod_name))

    # Build readable net hints from Yosys netnames where non-autogenerated
    net_hints = {}  # type: Dict[int, str]
    for nname, ninfo in mod.get("netnames", {}).items():
        if ninfo.get("hide_name", 0) or nname.startswith("$"):
            continue
        nbits = ninfo.get("bits", [])
        is_vec = len(nbits) > 1
        for idx, b in enumerate(nbits):
            if isinstance(b, int) and b not in bit_driver and b not in net_hints:
                net_hints[b] = "{}.b{}".format(nname, idx) if is_vec else nname

    # First resolve any $_BUF_ aliases iteratively
    buf_alias = {}  # type: Dict[int, object]
    for c in cells.values():
        if c.get("type") == "$_BUF_":
            y_bits = c.get("connections", {}).get("Y", [])
            a_bits = c.get("connections", {}).get("A", [])
            if len(y_bits) == 1 and len(a_bits) == 1 and isinstance(y_bits[0], int):
                buf_alias[y_bits[0]] = a_bits[0]

    def resolve_bit(b: object) -> object:
        seen = set()
        cur = b
        while isinstance(cur, int) and cur in buf_alias and cur not in seen:
            seen.add(cur)
            cur = buf_alias[cur]
        return cur

    # Pre-allocate gate output names for every non-BUF cell bit
    raw_gates = []  # type: List[Tuple[str, str, List[object], bool]]  # (gname, op, raw_in_bits, is_dff)
    gate_idx = 0

    def alloc_gate_name(out_bit: Optional[int], fallback_prefix: str) -> str:
        nonlocal gate_idx
        gate_idx += 1
        if out_bit is not None and out_bit in net_hints:
            return unique_name(net_hints[out_bit])
        return unique_name("{}{}".format(fallback_prefix, gate_idx))

    # Assign primary output names for every cell first so cyclic DFF feedback resolves cleanly
    cell_items = []
    for cname, c in cells.items():
        ctype = c.get("type", "")
        if ctype == "$_BUF_":
            continue
        conns = c.get("connections", {})
        y_key = "Q" if ctype == "$_DFF_P_" else "Y"
        y_list = conns.get(y_key, [])
        if len(y_list) != 1 or not isinstance(y_list[0], int):
            raise ValueError("Unexpected output connection on cell {!r} ({})".format(cname, ctype))
        y_bit = y_list[0]
        prefix = "reg.q" if ctype == "$_DFF_P_" else "g.n"
        gname = alloc_gate_name(y_bit, prefix)
        bit_driver[y_bit] = gname
        cell_items.append((cname, ctype, conns, y_bit, gname))

    const_gates = []  # type: List[Tuple[str, str, List[str]]]
    const_zero_name = None  # type: Optional[str]
    const_one_name = None   # type: Optional[str]

    def get_const_driver(val: str) -> str:
        nonlocal const_zero_name, const_one_name
        if const_zero_name is None:
            const_zero_name = unique_name("const.zero")
            const_gates.append((const_zero_name, "XOR", [input_pins[0], input_pins[0]]))
        if val == "0":
            return const_zero_name
        if val == "1":
            if const_one_name is None:
                const_one_name = unique_name("const.one")
                const_gates.append((const_one_name, "NOT", [const_zero_name]))
            return const_one_name
        if val in ("x", "z"):
            return const_zero_name
        raise ValueError("Unsupported constant bit literal {!r}".format(val))

    def map_sig(raw_bit: object) -> str:
        rb = resolve_bit(raw_bit)
        if isinstance(rb, str):
            return get_const_driver(rb)
        if isinstance(rb, int) and rb in bit_driver:
            return bit_driver[rb]
        raise ValueError("Unresolved net bit {!r} in module {!r}".format(raw_bit, mod_name))

    # 2. Emit exact Regrow-8 primitive gates ({NOT, AND, OR, XOR, MUX, DFF})
    emitted_gates = []  # type: List[Tuple[str, str, List[str]]]
    for cname, ctype, conns, y_bit, gname in cell_items:
        if ctype == "$_NOT_":
            emitted_gates.append((gname, "NOT", [map_sig(conns["A"][0])]))
        elif ctype == "$_AND_":
            emitted_gates.append((gname, "AND", [map_sig(conns["A"][0]), map_sig(conns["B"][0])]))
        elif ctype == "$_OR_":
            emitted_gates.append((gname, "OR", [map_sig(conns["A"][0]), map_sig(conns["B"][0])]))
        elif ctype == "$_XOR_":
            emitted_gates.append((gname, "XOR", [map_sig(conns["A"][0]), map_sig(conns["B"][0])]))
        elif ctype == "$_MUX_":
            # Yosys $_MUX_: Y = S ? B : A -> Regrow-8 MUX(select, whenZero, whenOne) = MUX S A B
            emitted_gates.append((
                gname,
                "MUX",
                [map_sig(conns["S"][0]), map_sig(conns["A"][0]), map_sig(conns["B"][0])],
            ))
        elif ctype == "$_DFF_P_":
            emitted_gates.append((gname, "DFF", [map_sig(conns["D"][0])]))
        elif ctype in ("$_NAND_", "$_NOR_", "$_XNOR_"):
            base_op = {"$_NAND_": "AND", "$_NOR_": "OR", "$_XNOR_": "XOR"}[ctype]
            mid = alloc_gate_name(None, "g.mid")
            emitted_gates.append((mid, base_op, [map_sig(conns["A"][0]), map_sig(conns["B"][0])]))
            emitted_gates.append((gname, "NOT", [mid]))
        elif ctype in ("$_ANDNOT_", "$_ORNOT_"):
            base_op = "AND" if ctype == "$_ANDNOT_" else "OR"
            inv_b = alloc_gate_name(None, "g.inv")
            emitted_gates.append((inv_b, "NOT", [map_sig(conns["B"][0])]))
            emitted_gates.append((gname, base_op, [map_sig(conns["A"][0]), inv_b]))
        else:
            raise ValueError("Unsupported synthesized Yosys cell type {!r} ({})".format(ctype, cname))

    resolved_outputs = [(out_pin, map_sig(raw_b)) for out_pin, raw_b in output_specs]

    # Guard against edge-case pass-through modules with 0 logic gates (Regrow-8 requires >= 1 non-empty group)
    if not const_gates and not emitted_gates:
        buf_inv = unique_name("pass.inv")
        buf_out = unique_name("pass.buf")
        first_out_pin, first_drv = resolved_outputs[0]
        emitted_gates.append((buf_inv, "NOT", [first_drv]))
        emitted_gates.append((buf_out, "NOT", [buf_inv]))
        resolved_outputs[0] = (first_out_pin, buf_out)

    # 3. Cluster gates by DFF / output logic cones so Regrow-8's serpentine placer co-locates local logic
    gate_by_name = {g[0]: g for g in emitted_gates}
    assigned = set()  # type: Set[str]
    groups = []       # type: List[Tuple[str, List[Tuple[str, str, List[str]]]]]

    if const_gates:
        groups.append(("consts", list(const_gates)))

    def collect_comb_cone(seed_sig: str, bucket: List[Tuple[str, str, List[str]]]) -> None:
        if seed_sig in assigned or seed_sig not in gate_by_name:
            return
        g = gate_by_name[seed_sig]
        if g[1] == "DFF":
            return
        assigned.add(seed_sig)
        for dep in g[2]:
            collect_comb_cone(dep, bucket)
        bucket.append(g)

    used_group_names = {"consts"}

    def unique_group(base: str) -> str:
        cand = sanitize_recipe_sig(base)
        if cand not in used_group_names:
            used_group_names.add(cand)
            return cand
        idx = 2
        while "{}_{}".format(cand, idx) in used_group_names:
            idx += 1
        out = "{}_{}".format(cand, idx)
        used_group_names.add(out)
        return out

    def append_chunked_group(base_label: str, items: List[Tuple[str, str, List[str]]]) -> None:
        if not items:
            return
        for offset in range(0, len(items), group_size):
            chunk = items[offset:offset + group_size]
            suffix = base_label if offset == 0 else "{}_p{}".format(base_label, offset // group_size + 1)
            groups.append((unique_group(suffix), chunk))

    # First group each DFF with its combinational D-input cone
    for gname, op, refs in emitted_gates:
        if op == "DFF" and gname not in assigned:
            cone = []  # type: List[Tuple[str, str, List[str]]]
            collect_comb_cone(refs[0], cone)
            assigned.add(gname)
            cone.append((gname, op, refs))
            append_chunked_group("seq_{}".format(gname.replace(".", "_")), cone)

    # Next group each primary output's remaining combinational cone
    for out_pin, drv in resolved_outputs:
        cone = []
        collect_comb_cone(drv, cone)
        append_chunked_group("out_{}".format(out_pin), cone)

    # Catch any remaining combinational gates
    leftovers = [g for g in emitted_gates if g[0] not in assigned]
    append_chunked_group("comb", leftovers)

    # 4. Format clean declarative `.txt` recipe
    total_gates = sum(len(items) for _, items in groups)
    lines = [
        "# Auto-generated by host/verilog_to_regrow8_recipe.py (MIT clean-room Yosys compiler)",
        "# Source module: {} | Inputs: {} | Outputs: {} | Gates: {} | Groups: {}".format(
            mod_name, len(input_pins), len(resolved_outputs), total_gates, len(groups)
        ),
        "inputs {}".format(" ".join(input_pins)),
        "",
    ]
    for grp_name, items in groups:
        lines.append("group {}".format(grp_name))
        for gname, op, refs in items:
            lines.append("  gate {} {} {}".format(gname, op, " ".join(refs)))
        lines.append("")

    for out_pin, drv in resolved_outputs:
        lines.append("output {} {}".format(out_pin, drv))
    lines.append("")

    recipe_txt = "\n".join(lines)
    # Self-validate against the exact Regrow-8 recipe parser before returning
    parse_recipe(recipe_txt)
    return recipe_txt


def compile_verilog_to_recipe(
    verilog_files: List[str],
    top_module: Optional[str] = None,
    clock_port: Optional[str] = None,
    group_size: int = 16,
    yosys_bin: Optional[str] = None,
) -> str:
    netlist = run_yosys_to_json(verilog_files, top_module=top_module, yosys_bin=yosys_bin)
    mod_name, mod = select_top_module(netlist, requested_top=top_module)
    return compile_yosys_module_to_recipe(
        mod_name=mod_name,
        mod=mod,
        clock_port=clock_port,
        group_size=group_size,
    )


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Clean-room MIT compiler: Behavioral Verilog-2001 -> Regrow-8 declarative .txt recipe (via Yosys)"
    )
    ap.add_argument("verilog", nargs="+", help="Input Verilog-2001 source file(s)")
    ap.add_argument("-o", "--out", required=True, help="Output Regrow-8 .txt recipe path")
    ap.add_argument("--top", default=None, help="Top module name (auto-detected if omitted)")
    ap.add_argument("--clock", default=None, help="Clock input port name for synchronous DFFs (auto-detected if omitted)")
    ap.add_argument("--group-size", type=int, default=16, help="Max gates per spatial placement group (default: 16)")
    ap.add_argument("--yosys", default=None, help="Explicit path to `yosys` executable")
    args = ap.parse_args()

    recipe_txt = compile_verilog_to_recipe(
        verilog_files=args.verilog,
        top_module=args.top,
        clock_port=args.clock,
        group_size=args.group_size,
        yosys_bin=args.yosys,
    )
    out_dir = os.path.dirname(os.path.abspath(args.out))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(recipe_txt)

    parsed = parse_recipe(recipe_txt)
    print(
        "[verilog_to_regrow8_recipe] Wrote {} ({} inputs, {} outputs, {} gates)".format(
            args.out, len(parsed["inputs"]), len(parsed["outputs"]), len(parsed["gates"])
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
