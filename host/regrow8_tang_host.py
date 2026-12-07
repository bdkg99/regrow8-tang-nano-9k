#!/usr/bin/env python3
"""
Regrow-8 FPGA Phase 2 Host Controller & Self-Repair Bridge for Tang Nano 9K

Architectural inspiration: quietmaintainer/Regrow-8 (https://github.com/quietmaintainer/Regrow-8).
100% clean-room MIT implementation (zero upstream files or Node.js required; uses
`cleanroom_placer_router.py` directly).

Talks to the bare-metal `tang_nano_9k_regrow8_dual_top.v` bitstream over the
Tang Nano 9K BL702 USB-UART bridge (/dev/ttyUSB2 @ 115,200 8N1), OR runs against
a bit-accurate software mirror (`--sim`) of the dual-core hardware FSM.

Capabilities:
  - Encodes/streams Regrow-8 tile layouts (produced by upstream `grow.mjs` via
    Node 22 or Python builder) into Core 0 & Core 1 BSRAMs via delta-only `W` writes.
  - Injects permanent stuck-at-0 faults (`D`), verifies hardware write-rejection
    (`W:<C>:DEAD`), surveys healthy tiles (`B`), and executes live alternating
    Core 0 <-> Core 1 peer healing demos (`--dual-peer-demo`).

Python 3.6+ compatible (zero external dependencies).
"""
import argparse
import json
import os
import select
import shutil
import subprocess
import sys
import termios
import time
from typing import Dict, List, Optional, Tuple

OP_BLANK, OP_IN, OP_OUT, OP_NOT, OP_AND, OP_OR, OP_XOR, OP_MUX, OP_DFF = range(9)
TRACKS = 12


def pack_tile_cfg(kind: int, s0: int = 0, s1: int = 0, s2: int = 0, pad: int = 0) -> int:
    return ((pad & 0xF) << 16) | ((s2 & 0xF) << 12) | ((s1 & 0xF) << 8) | ((s0 & 0xF) << 4) | (kind & 0xF)


def pack_wire_vec(codes: List[int]) -> int:
    val = 0
    for idx in range(min(TRACKS, len(codes))):
        val |= (codes[idx] & 0x3F) << (idx * 6)
    return val


def format_write_cmd(core: int, tile_idx: int, cfg20: int, wire72: int) -> str:
    return "W{:d}{:03X}{:05X}{:018X}".format(core, tile_idx & 0xFFF, cfg20 & 0xFFFFF, wire72 & ((1 << 72) - 1))


class PosixSerialPort:
    def __init__(self, device: str, baud: int = 115200, timeout: float = 1.0):
        self.device = device
        self.timeout = timeout
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                      termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
        attrs[1] &= ~termios.OPOST
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        time.sleep(0.05)
        try:
            os.write(self.fd, b"\n")
        except BlockingIOError:
            pass
        time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def transact(self, command: str, timeout: Optional[float] = None) -> str:
        wait = self.timeout if timeout is None else timeout
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, (command.strip() + "\n").encode("ascii"))
        buf = bytearray()
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            r, _, _ = select.select([self.fd], [], [], min(max(0.0, deadline - time.monotonic()), 0.05))
            if r:
                chunk = os.read(self.fd, 128)
                if chunk:
                    buf.extend(chunk)
                    if b"\n" in buf:
                        return buf.split(b"\n", 1)[0].decode("ascii", errors="replace").strip("\r")
        raise TimeoutError("Timeout on {} for {!r}".format(self.device, command))

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class SimSoftFabricCore:
    """Bit-accurate Python mirror of regrow8_soft_fabric_core.v."""

    def __init__(self, side: int = 32):
        self.side = side
        self.n = side * side
        self.clear()

    def clear(self) -> None:
        self.cfg = [0] * self.n
        self.wires = [[0] * TRACKS for _ in range(self.n)]
        self.tracks = [[0] * TRACKS for _ in range(self.n)]
        self.gate = [0] * self.n
        self.dff = [0] * self.n
        self.dead = [0] * self.n
        self.in_pads = 0
        self.out_pads = 0
        self.faults = 0
        self.ticks = 0

    def write_tile(self, idx: int, cfg20: int, wire72: int) -> bool:
        if self.dead[idx]:
            return False
        old_kind = self.cfg[idx] & 0xF
        new_kind = cfg20 & 0xF
        self.cfg[idx] = cfg20
        if old_kind != new_kind:
            self.dff[idx] = 0
            self.gate[idx] = 0
        self.wires[idx] = [(wire72 >> (t * 6)) & 0x3F for t in range(TRACKS)]
        return True

    def damage(self, idx: int) -> None:
        if not self.dead[idx]:
            self.faults += 1
        self.dead[idx] = 1
        self.cfg[idx] = 0
        self.wires[idx] = [0] * TRACKS
        self.tracks[idx] = [0] * TRACKS
        self.gate[idx] = 0
        self.dff[idx] = 0

    def step(self, is_rise: bool = False) -> None:
        side = self.side
        nxt_tracks = [[0] * TRACKS for _ in range(self.n)]
        nxt_gate = [0] * self.n
        nxt_dff = list(self.dff)
        out_val = self.out_pads

        for p in range(self.n):
            if self.dead[p]:
                nxt_dff[p] = 0
                nxt_gate[p] = 0
                continue
            x, y = p % side, p // side
            w = self.tracks[p - 1] if x > 0 else [0] * TRACKS
            e = self.tracks[p + 1] if x < side - 1 else [0] * TRACKS
            n = self.tracks[p - side] if y > 0 else [0] * TRACKS
            s = self.tracks[p + side] if y < side - 1 else [0] * TRACKS

            if is_rise:
                nxt_tracks[p] = list(self.tracks[p])
            else:
                for t in range(TRACKS):
                    code = self.wires[p][t]
                    if code == 0:
                        v = 0
                    elif code == 1:
                        v = self.gate[p]
                    elif code <= 13:
                        v = w[code - 2]
                    elif code <= 25:
                        v = e[code - 14]
                    elif code <= 37:
                        v = n[code - 26]
                    elif code <= 49:
                        v = s[code - 38]
                    else:
                        v = 0
                    nxt_tracks[p][t] = v

            c = self.cfg[p]
            kind = c & 0xF
            s0, s1, s2 = (c >> 4) & 0xF, (c >> 8) & 0xF, (c >> 12) & 0xF
            pad = (c >> 16) & 0xF
            a = self.tracks[p][s0 - 1] if 1 <= s0 <= TRACKS else 0
            b = self.tracks[p][s1 - 1] if 1 <= s1 <= TRACKS else 0
            d = self.tracks[p][s2 - 1] if 1 <= s2 <= TRACKS else 0

            if kind == OP_IN:
                g = (self.in_pads >> pad) & 1
            elif kind == OP_OUT:
                g = a
                if g:
                    out_val |= (1 << pad)
                else:
                    out_val &= ~(1 << pad)
            elif kind == OP_NOT:
                g = 1 - a
            elif kind == OP_AND:
                g = a & b
            elif kind == OP_OR:
                g = a | b
            elif kind == OP_XOR:
                g = a ^ b
            elif kind == OP_MUX:
                g = d if a else b
            elif kind == OP_DFF:
                if is_rise:
                    nxt_dff[p] = a
                    g = a
                else:
                    g = self.dff[p]
            else:
                g = 0
            nxt_gate[p] = g

        self.tracks = nxt_tracks
        self.gate = nxt_gate
        self.dff = nxt_dff
        self.out_pads = out_val
        if not is_rise:
            self.ticks = (self.ticks + 1) & 0xFFFF


class SimTangDualRegrow8:
    """Bit-accurate software mirror of tang_nano_9k_regrow8_dual_top.v."""

    def __init__(self, side: int = 32):
        self.side = side
        self.cores = [SimSoftFabricCore(side), SimSoftFabricCore(side)]

    def transact(self, command: str, timeout: Optional[float] = None) -> str:
        cmd = command.strip()
        if not cmd:
            return "?"
        op = cmd[0].upper()
        if op == "P":
            return "P:RG8_2X{:d}".format(self.side)
        if op == "Z" and len(cmd) == 2 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            self.cores[c].clear()
            return "Z:{:d}:OK".format(c)
        if op == "W" and len(cmd) == 28 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            idx = int(cmd[2:5], 16) % self.cores[c].n
            cfg = int(cmd[5:10], 16)
            wvec = int(cmd[10:28], 16)
            ok = self.cores[c].write_tile(idx, cfg, wvec)
            return "W:{:d}:{}".format(c, "OK" if ok else "DEAD")
        if op == "D" and len(cmd) == 5 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            idx = int(cmd[2:5], 16) % self.cores[c].n
            self.cores[c].damage(idx)
            return "D:{:d}:OK".format(c)
        if op == "B" and len(cmd) == 5 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            idx = int(cmd[2:5], 16) % self.cores[c].n
            return "B:{:d}:{:d}".format(c, 0 if self.cores[c].dead[idx] else 1)
        if op == "I" and len(cmd) == 6 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            self.cores[c].in_pads = int(cmd[2:6], 16)
            return "I:{:d}:OK".format(c)
        if op == "O" and len(cmd) == 2 and cmd[1] in ("0", "1"):
            c = int(cmd[1])
            return "O:{:d}:{:04X}".format(c, self.cores[c].out_pads)
        if op == "K" and len(cmd) == 3:
            steps = int(cmd[1:3], 16)
            for _ in range(steps):
                self.cores[0].step(False)
                self.cores[1].step(False)
            return "K:OK"
        if op == "R":
            self.cores[0].step(True)
            self.cores[1].step(True)
            return "R:OK"
        if op == "S":
            return "S:{:04X}:{:04X}:{:04X}:{:04X}:{:04X}".format(
                self.cores[0].out_pads, self.cores[1].out_pads,
                self.cores[0].faults, self.cores[1].faults, self.cores[0].ticks
            )
        return "?"

    def close(self) -> None:
        pass


from cleanroom_placer_router import place_and_route_recipe


def load_cleanroom_layout(
    recipe_path: str,
    side: int = 32,
    damage_sites: Optional[List[int]] = None,
) -> dict:
    """Places and routes `recipe_path` onto `side x side` avoiding `damage_sites` in pure Python."""
    with open(recipe_path, "r", encoding="utf-8") as f:
        src = f.read()
    return place_and_route_recipe(src, side=side, damage_sites=damage_sites)


def stream_layout_to_core(transport, core: int, layout: dict) -> int:
    writes = 0
    for t in layout["tiles"]:
        cfg20 = pack_tile_cfg(t["k"], t["s0"], t["s1"], t["s2"], t["pad"])
        wire72 = pack_wire_vec(t["w"])
        resp = transport.transact(format_write_cmd(core, t["p"], cfg20, wire72))
        if resp != "W:{:d}:OK".format(core):
            raise RuntimeError("Tile write failed on core {} tile {}: {}".format(core, t["p"], resp))
        writes += 1
    return writes


def run_dual_peer_counter_demo(transport, side: int = 32, recipe_path: Optional[str] = None) -> dict:
    """
    End-to-end dual-core self-healing test:
      1. Grows clean-room `recipes/counter.txt` onto BOTH Core 0 and Core 1 (32x32)
      2. Verifies 16/16 counter transitions (0..15..0) on BOTH cores simultaneously
      3. Permanently damages an active routed tile on Core 0, verifies hardware
         write-rejection (`W:0:DEAD`) & Core 0 break while Core 1 stays 100% healthy
      4. Uses `cleanroom_placer_router.py` to regrow Core 0 around the dead tile,
         streams delta writes to Core 0, and verifies 16/16 counter recovery!
    """
    repo_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    if not recipe_path:
        recipe_path = os.path.join(repo_dir, "recipes", "counter.txt")

    ping = transport.transact("P")
    assert ping == "P:RG8_2X{:d}".format(side), "Unexpected ping: {}".format(ping)

    layout = load_cleanroom_layout(recipe_path, side=side)
    settle_ticks = max(16, min(255, layout["criticalTicks"] + 8))

    transport.transact("Z0")
    transport.transact("Z1")
    w0 = stream_layout_to_core(transport, 0, layout)
    w1 = stream_layout_to_core(transport, 1, layout)

    # Verify 16/16 transitions on BOTH cores (in_pads bit0=enable=1, bit1=rst=0 -> 0x0001)
    transport.transact("I00001")
    transport.transact("I10001")
    for step in range(1, 17):
        transport.transact("K{:02X}".format(settle_ticks))
        transport.transact("R")
        transport.transact("K{:02X}".format(settle_ticks))
        o0 = int(transport.transact("O0").split(":")[2], 16) & 0xF
        o1 = int(transport.transact("O1").split(":")[2], 16) & 0xF
        assert o0 == (step & 0xF) and o1 == (step & 0xF), "Pre-fault mismatch step {}: c0={} c1={}".format(step, o0, o1)

    # Pick an active interior gate site on Core 0 to permanently destroy
    victim = next(t["p"] for t in layout["tiles"] if t["k"] >= OP_NOT)
    transport.transact("D0{:03X}".format(victim))
    assert transport.transact("B0{:03X}".format(victim)) == "B:0:0"
    assert transport.transact("B1{:03X}".format(victim)) == "B:1:1"
    rej = transport.transact(format_write_cmd(0, victim, pack_tile_cfg(OP_NOT), 0))
    assert rej == "W:0:DEAD", "Expected hardware rejection, got {}".format(rej)

    # Step once: Core 1 must continue cleanly to 1 while Core 0 is damaged
    transport.transact("K{:02X}".format(settle_ticks))
    transport.transact("R")
    transport.transact("K{:02X}".format(settle_ticks))
    o1_healthy = int(transport.transact("O1").split(":")[2], 16) & 0xF
    assert o1_healthy == 1, "Core 1 should remain unaffected (expected 1, got {})".format(o1_healthy)

    # Regrow Core 0 around the permanently dead site using clean-room Steiner-BFS router!
    repaired = load_cleanroom_layout(recipe_path, side=side, damage_sites=[victim])
    rep_settle = max(16, min(255, repaired["criticalTicks"] + 8))

    # Wipe surviving healthy tiles not in repaired plan + write repaired tiles (skipping dead site!)
    rep_by_p = {t["p"]: t for t in repaired["tiles"]}
    delta_writes = 0
    for t in layout["tiles"]:
        p = t["p"]
        if p == victim:
            continue
        if p not in rep_by_p:
            resp = transport.transact(format_write_cmd(0, p, 0, 0))
            assert resp == "W:0:OK"
            delta_writes += 1
    delta_writes += stream_layout_to_core(transport, 0, repaired)

    # Synchronous recipe reset on Core 0 (in_pads bit1=rst=1 -> 0x0002), then verify 16/16 recovery!
    transport.transact("I00002")
    transport.transact("K{:02X}".format(rep_settle))
    transport.transact("R")
    transport.transact("K{:02X}".format(rep_settle))
    assert (int(transport.transact("O0").split(":")[2], 16) & 0xF) == 0

    transport.transact("I00001")
    for step in range(1, 17):
        transport.transact("K{:02X}".format(rep_settle))
        transport.transact("R")
        transport.transact("K{:02X}".format(rep_settle))
        o0 = int(transport.transact("O0").split(":")[2], 16) & 0xF
        assert o0 == (step & 0xF), "Post-repair mismatch step {}: got {}".format(step, o0)

    status = transport.transact("S")
    return {
        "ping": ping,
        "side": side,
        "initial_writes_per_core": w0,
        "initial_critical_ticks": layout["criticalTicks"],
        "victim_tile": victim,
        "hardware_write_reject": rej,
        "repaired_critical_ticks": repaired["criticalTicks"],
        "repair_delta_writes": delta_writes,
        "pre_fault_vectors": "16/16 (Core 0 & Core 1)",
        "post_repair_vectors": "16/16 (Core 0 recovered, Core 1 uninterrupted)",
        "status": status,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Regrow-8 FPGA Tang Nano 9K Dual-Core Regrow-8 Host Controller")
    parser.add_argument("--port", default="/dev/ttyUSB2", help="Serial port (default: /dev/ttyUSB2)")
    parser.add_argument("--sim", action="store_true", help="Run against bit-accurate software mirror")
    parser.add_argument("--side", type=int, default=32, choices=[16, 32], help="Fabric side (default: 32)")
    parser.add_argument("--dual-peer-demo", action="store_true", help="Run full dual-core grow/zap/repair benchmark")
    parser.add_argument("--cmd", default="", help="Send single raw ASCII command")
    parser.add_argument("--recipe", default="", help="Optional custom .txt recipe path (default: recipes/counter.txt)")
    args = parser.parse_args()

    transport = SimTangDualRegrow8(side=args.side) if args.sim else PosixSerialPort(args.port)
    try:
        if args.cmd:
            print(transport.transact(args.cmd))
        elif args.dual_peer_demo:
            report = run_dual_peer_counter_demo(transport, side=args.side, recipe_path=args.recipe or None)
            print(json.dumps(report, indent=2))
        else:
            print("Ping:", transport.transact("P"))
            print("Status:", transport.transact("S"))
    finally:
        transport.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
