#!/usr/bin/env python3
"""
regrow8-tang-nano-9k: Clean-Room Fault-Aware Placer & Steiner-BFS Switchbox Router

100% original clean-room MIT Python implementation targeting the 12-track tile
switchbox of `rtl/phase2_soft_fabric/regrow8_soft_fabric_core.v`:
  - Tile opcodes: 0=BLANK, 1=IN, 2=OUT, 3=NOT, 4=AND, 5=OR, 6=XOR, 7=MUX, 8=DFF
  - 12 switched wire tracks per tile (codes 0..49):
      0      : unused / tied 0
      1      : local tile gate / input-pad output
      2..13  : copy West  neighbor (x-1, y) track 0..11
      14..25 : copy East  neighbor (x+1, y) track 0..11
      26..37 : copy North neighbor (x, y-1) track 0..11
      38..49 : copy South neighbor (x, y+1) track 0..11

Places any parsed `.txt` recipe onto a `side x side` grid while avoiding all
permanently damaged (`dead`) tiles, routes multi-fanout nets via congestion-aware
Steiner-tree BFS over free track slots, and computes exact worst-case combinational
settle ticks (`criticalTicks`). Zero Node.js or external packages required.

License: MIT (Copyright (c) 2026 Baruch Gurwitz, Polylithic Research Lab)
"""
from collections import deque
from typing import Dict, Iterable, List, Optional, Set, Tuple

from regrow8_recipe_to_verilog import parse_recipe

TRACKS = 12
OP_CODES = {
    "BLANK": 0,
    "IN": 1,
    "OUT": 2,
    "NOT": 3,
    "AND": 4,
    "OR": 5,
    "XOR": 6,
    "MUX": 7,
    "DFF": 8,
}


def _incoming_wire_code(src_p: int, dst_p: int, src_track: int, side: int) -> int:
    """Returns the 6-bit mux code on `dst_p` that copies `src_track` from cardinal neighbor `src_p`."""
    sx, sy = src_p % side, src_p // side
    dx, dy = dst_p % side, dst_p // side
    if sx == dx - 1 and sy == dy:
        return 2 + src_track   # West neighbor
    if sx == dx + 1 and sy == dy:
        return 14 + src_track  # East neighbor
    if sx == dx and sy == dy - 1:
        return 26 + src_track  # North neighbor
    if sx == dx and sy == dy + 1:
        return 38 + src_track  # South neighbor
    raise ValueError("Non-adjacent tiles {} -> {}".format(src_p, dst_p))


def _neighbors(p: int, side: int) -> List[int]:
    x, y = p % side, p // side
    out = []
    if x > 0:
        out.append(p - 1)
    if x + 1 < side:
        out.append(p + 1)
    if y > 0:
        out.append(p - side)
    if y + 1 < side:
        out.append(p + side)
    return out


def place_and_route_recipe(
    recipe_source: str,
    side: int = 32,
    damage_sites: Optional[Iterable[int]] = None,
) -> dict:
    """
    Places and routes `recipe_source` onto a `side x side` grid avoiding `damage_sites`.
    Returns a dictionary directly consumable by `stream_layout_to_core()` and `SimSoftFabricCore`.
    """
    if side < 8:
        raise ValueError("side must be >= 8")
    n_tiles = side * side
    dead = {int(p) for p in (damage_sites or []) if 0 <= int(p) < n_tiles}

    parsed = parse_recipe(recipe_source)
    inputs = parsed["inputs"]          # List[str]
    outputs = parsed["outputs"]        # List[Tuple[str, str]]
    gates = parsed["gates"]            # List[Tuple[str, str, List[str], str]]

    if len(inputs) > 16 or len(outputs) > 16:
        raise ValueError("Hardware core supports at most 16 input pads and 16 output pads")

    kind = [0] * n_tiles
    pad_idx = [0] * n_tiles
    sockets = [[0, 0, 0] for _ in range(n_tiles)]
    wires = [[0] * TRACKS for _ in range(n_tiles)]
    used_tracks = [0] * n_tiles

    def pick_nearest_healthy(tx: float, ty: float, prefer_interior: bool = False) -> int:
        best_p = -1
        best_cost = 10 ** 9
        for p in range(n_tiles):
            if p in dead or kind[p] != 0:
                continue
            x, y = p % side, p // side
            edge_pen = 0
            if prefer_interior and (x in (0, side - 1) or y in (0, side - 1)):
                edge_pen = side * 2
            cost = int(abs(x - tx) * 4 + abs(y - ty) * 4) + edge_pen
            if cost < best_cost:
                best_cost = cost
                best_p = p
        if best_p < 0:
            raise RuntimeError("No healthy free tile sites left on {}x{} grid".format(side, side))
        return best_p

    driver_site = {}  # type: Dict[str, int]

    # 1. Place virtual input pads evenly along left margin (x = 1)
    for idx, in_name in enumerate(inputs):
        ty = (idx + 0.5) * side / max(1, len(inputs))
        p = pick_nearest_healthy(1.0, ty, prefer_interior=False)
        kind[p] = OP_CODES["IN"]
        pad_idx[p] = idx
        driver_site[in_name] = p

    # 2. Place virtual output pads evenly along right margin (x = side - 2)
    output_sites = []  # type: List[Tuple[str, str, int]]
    for idx, (out_name, drv_name) in enumerate(outputs):
        ty = (idx + 0.5) * side / max(1, len(outputs))
        p = pick_nearest_healthy(float(side - 2), ty, prefer_interior=False)
        kind[p] = OP_CODES["OUT"]
        pad_idx[p] = idx
        output_sites.append((out_name, drv_name, p))

    # 3. Group logic gates by recipe group and place in serpentine interior clusters
    group_order = []  # type: List[str]
    group_buckets = {}  # type: Dict[str, List[Tuple[str, str, List[str]]]]
    for gname, op, refs, grp in gates:
        if grp not in group_buckets:
            group_order.append(grp)
            group_buckets[grp] = []
        group_buckets[grp].append((gname, op, refs))

    n_groups = max(1, len(group_order))
    g_cols = max(1, int(n_groups ** 0.5 + 0.999))
    g_rows = max(1, (n_groups + g_cols - 1) // g_cols)
    usable_w = max(4.0, float(side - 6))
    usable_h = max(4.0, float(side - 4))

    gate_sites = []  # type: List[Tuple[str, str, List[str], int]]
    for g_idx, grp in enumerate(group_order):
        r = g_idx // g_cols
        c = (g_cols - 1 - (g_idx % g_cols)) if (r % 2 == 1) else (g_idx % g_cols)
        cx = 3.0 + (c + 0.5) * usable_w / g_cols
        cy = 2.0 + (r + 0.5) * usable_h / g_rows
        items = group_buckets[grp]
        cluster_w = max(1, int(len(items) ** 0.5 + 0.999))
        for j, (gname, op, refs) in enumerate(items):
            ox = (j % cluster_w) - (cluster_w // 2)
            oy = (j // cluster_w) - (cluster_w // 2)
            p = pick_nearest_healthy(cx + ox, cy + oy, prefer_interior=True)
            kind[p] = OP_CODES[op]
            driver_site[gname] = p
            gate_sites.append((gname, op, refs, p))

    # 4. Collect all routing demands per net driver: drv_name -> List[(dst_tile, socket_port)]
    net_sinks = {drv: [] for drv in driver_site}  # type: Dict[str, List[Tuple[int, int]]]
    for gname, op, refs, dst_p in gate_sites:
        for port_i, ref in enumerate(refs):
            net_sinks[ref].append((dst_p, port_i))
    for out_name, drv_name, dst_p in output_sites:
        net_sinks[drv_name].append((dst_p, 0))

    # Order shorter local spans first to keep switchboxes uncongested
    net_order = sorted(
        [drv for drv, sinks in net_sinks.items() if sinks],
        key=lambda d: sum(
            abs((driver_site[d] % side) - (sp % side)) + abs((driver_site[d] // side) - (sp // side))
            for sp, _ in net_sinks[d]
        ),
    )

    def alloc_free_track(tile_p: int) -> int:
        for t in range(TRACKS):
            if wires[tile_p][t] == 0:
                return t
        return -1

    # Store per-net Steiner tree: tile_p -> (track_idx, hop_depth_from_driver)
    net_trees = {}  # type: Dict[str, Dict[int, Tuple[int, int]]]

    for drv in net_order:
        src_p = driver_site[drv]
        src_t = alloc_free_track(src_p)
        if src_t < 0:
            raise RuntimeError("Switchbox full at source tile {} for net {!r}".format(src_p, drv))
        wires[src_p][src_t] = 1  # local gate/pad output onto src_t
        used_tracks[src_p] += 1
        tree = {src_p: (src_t, 1)}  # 1 tick to latch gate output onto local track

        # Route nearest sinks first so long fanouts branch off existing Steiner tree
        sinks_sorted = sorted(
            net_sinks[drv],
            key=lambda item: abs((src_p % side) - (item[0] % side)) + abs((src_p // side) - (item[0] // side)),
        )
        for dst_p, port_i in sinks_sorted:
            if dst_p in tree:
                t_local, _ = tree[dst_p]
                sockets[dst_p][port_i] = t_local + 1
                continue

            # Multi-pass congestion-aware BFS from existing Steiner tree tiles to `dst_p`
            found_goal = False
            parent = {}  # type: Dict[int, int]
            for cap_limit in (TRACKS // 2, (3 * TRACKS) // 4, TRACKS):
                q = deque(tree.keys())
                visited = set(tree.keys())
                parent = {}
                while q:
                    u = q.popleft()
                    if u == dst_p:
                        found_goal = True
                        break
                    for v in _neighbors(u, side):
                        if v in visited or v in dead:
                            continue
                        if v != dst_p and used_tracks[v] >= cap_limit:
                            continue
                        if used_tracks[v] >= TRACKS:
                            continue
                        visited.add(v)
                        parent[v] = u
                        q.append(v)
                if found_goal:
                    break

            if not found_goal:
                raise RuntimeError(
                    "Unable to route net {!r} from tile {} to tile {} on {}x{} grid".format(
                        drv, src_p, dst_p, side, side
                    )
                )

            # Reconstruct tile path from tree branch root -> ... -> dst_p
            rev_chain = []
            cur = dst_p
            while cur not in tree:
                rev_chain.append(cur)
                cur = parent[cur]
            branch_root = cur
            prev_t, prev_depth = tree[branch_root]
            prev_p = branch_root

            for step_p in reversed(rev_chain):
                t_here = alloc_free_track(step_p)
                if t_here < 0:
                    raise RuntimeError("Track exhaustion at tile {} while routing {!r}".format(step_p, drv))
                wires[step_p][t_here] = _incoming_wire_code(prev_p, step_p, prev_t, side)
                used_tracks[step_p] += 1
                prev_depth += 1
                tree[step_p] = (t_here, prev_depth)
                prev_p = step_p
                prev_t = t_here

            sockets[dst_p][port_i] = prev_t + 1

        net_trees[drv] = tree

    # 5. Compute exact worst-case combinational propagation settle ticks (`criticalTicks`)
    memo_depth = {}  # type: Dict[str, int]
    visiting = set()  # type: Set[str]
    gate_lookup = {gname: (op, refs, dst_p) for gname, op, refs, dst_p in gate_sites}

    def sig_ready_ticks(sig: str) -> int:
        if sig in memo_depth:
            return memo_depth[sig]
        if sig in inputs:
            memo_depth[sig] = 1
            return 1
        op, refs, gp = gate_lookup[sig]
        if op == "DFF":
            memo_depth[sig] = 1
            return 1
        if sig in visiting:
            raise ValueError("Combinational feedback loop involving {!r}".format(sig))
        visiting.add(sig)
        worst_in = 0
        for ref in refs:
            wire_hops = net_trees[ref][gp][1]
            worst_in = max(worst_in, sig_ready_ticks(ref) + wire_hops)
        visiting.remove(sig)
        total = worst_in + 1
        memo_depth[sig] = total
        return total

    critical_ticks = 4
    for gname, op, refs, gp in gate_sites:
        if op == "DFF":
            ref = refs[0]
            critical_ticks = max(critical_ticks, sig_ready_ticks(ref) + net_trees[ref][gp][1] + 2)
    for out_name, drv_name, op_p in output_sites:
        critical_ticks = max(critical_ticks, sig_ready_ticks(drv_name) + net_trees[drv_name][op_p][1] + 2)

    tiles = []
    for p in range(n_tiles):
        if p in dead:
            continue
        wvec = wires[p]
        if kind[p] != 0 or any(wvec):
            tiles.append({
                "p": p,
                "k": kind[p],
                "s0": sockets[p][0],
                "s1": sockets[p][1],
                "s2": sockets[p][2],
                "pad": pad_idx[p],
                "w": wvec,
            })

    return {
        "side": side,
        "inputs": list(inputs),
        "outputs": [o[0] for o in outputs],
        "gatesPlaced": len(gate_sites),
        "criticalTicks": int(critical_ticks),
        "tiles": tiles,
    }
