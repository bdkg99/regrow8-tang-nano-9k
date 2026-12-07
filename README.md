# regrow8-tang-nano-9k

Bare-metal **Sipeed Tang Nano 9K (`Gowin GW1NR-9`)** Verilog adaptation and runtime-reconfigurable dual-core `32 × 32` BSRAM soft-fabric overlay for [**`quietmaintainer/Regrow-8`**](https://github.com/quietmaintainer/Regrow-8), synthesized entirely with open-source FPGA tooling (`Yosys` + `nextpnr-himbaechel` + `Project Apicula` + `openFPGALoader`) and verified on physical silicon.

* **Upstream project:** https://github.com/quietmaintainer/Regrow-8
* **Interactive browser visualizer & silicon bench:** https://polylithic.io/demos/psc_85_tang_nano_grower.html
* **Research notes:** https://polylithic.io/ (Baruch Gurwitz · Polylithic Research Lab)

---

## Architectural Credit & Clean-Room Licensing Note

All credit for the underlying **Regrow-8** cellular-automata circuit recipe concept, 12-track tile switchbox topology, and stuck-at-0 fault-rerouting model belongs to [**`quietmaintainer`**](https://github.com/quietmaintainer):

* [`quietmaintainer/Regrow-8`](https://github.com/quietmaintainer/Regrow-8) — Self-repairing `64 × 64` logic fabric simulator and declarative circuit recipe model (`docs/automaton-worm-LICENSE.txt` covers its [`automaton-worm`](https://github.com/quietmaintainer/automaton-worm) archive-protection component under MIT; [`grfp`](https://github.com/quietmaintainer/grfp) is also MIT).
* **100% Clean-Room Implementation:** Because `Regrow-8` and [`CRC`](https://github.com/quietmaintainer/CRC) do not currently include root `LICENSE` files, **zero source files, JavaScript planners, or `.txt` recipes from `Regrow-8` or `CRC` are copied or redistributed in this repository**. Every Verilog module (`rtl/`, `examples/`), Yosys Verilog-to-Recipe compiler (`host/verilog_to_regrow8_recipe.py`), clean-room Steiner-BFS placer/router (`host/cleanroom_placer_router.py`), and compiled recipe (`recipes/counter.txt`, `recipes/crc4_sieve.txt`) in this repository was written and generated from scratch under the [MIT License](LICENSE).

---

## AI Assistance & Physical Silicon Verification Disclosure

In the spirit of transparent open-source engineering:

* **AI-Assisted Drafting:** AI coding tools assisted in drafting the Verilog-2001 RTL scaffolding (`rtl/`), UART command state machines, and the zero-dependency Python serial host controller (`host/`).
* **Human-in-the-Loop Hardware Verification:** Every module in this repository was reviewed, simulated in Icarus Verilog (`iverilog`/`vvp`), synthesized via open-source `OSS CAD Suite` (`Yosys` -> `nextpnr-himbaechel` -> `gowin_pack`), SRAM-loaded onto a physical **Sipeed Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`, JTAG IDCODE `0x100481b`)** with zero external jumper wires, and verified bit-for-bit over the onboard BL702 `115,200` 8N1 USB-UART bridge (`/dev/ttyUSB2`).

---

## What Is Inside (Two Hardware Phases)

### Phase 1 — Direct Recipe-to-Verilog Synthesis (`rtl/phase1_direct/`)
* `host/regrow8_recipe_to_verilog.py` parses declarative `.txt` recipes (`recipes/counter.txt`, `recipes/crc4_sieve.txt`) over `{NOT, AND, OR, XOR, MUX, DFF}` into clean synthesizable Verilog-2001 modules.
* `tang_nano_9k_regrow8_p1_top.v` (`P:RG8_P1`) wires the Yosys-compiled 4-bit synchronous counter (`examples/counter4_behav.v` -> `recipes/counter.txt`) directly to the 27 MHz onboard crystal, 6 active-LOW LEDs, S1/S2 pushbuttons, and UART single-step/inspect console (`16/16` transitions verified on hardware).

### Phase 2 — Dual-Core `32 × 32` BSRAM Self-Healing Soft-Fabric (`rtl/phase2_soft_fabric/`)
* Instantiates **two independent `32 × 32` reconfigurable tile cores** (`Core 0` and `Core 1`, `1,024` tiles × `12` wire tracks each) backed by Gowin `DPB` Block SRAMs (`synth_gowin -nodram`, **`22 / 26` BSRAMs**, **`Fmax = 38.07 MHz`** vs. `27.00 MHz` onboard clock).
* Each core maintains a hardware `dead_ram` stuck-at-0 fault mask:
  1. `host/cleanroom_placer_router.py` places and routes `recipes/counter.txt` onto both `Core 0` and `Core 1` in pure Python (zero Node.js required) and verifies `16 / 16` synchronous counter transitions on both cores simultaneously.
  2. Host or onboard button `S2` injects a permanent stuck-at-0 fault on an active interior logic gate tile of `Core 0`.
  3. Hardware immediately rejects attempts to overwrite the dead tile (`W:0:DEAD`), while `Core 1` continues counting uninterrupted.
  4. Without re-synthesizing or re-flashing the FPGA, `host/cleanroom_placer_router.py` reroutes around the dead tile via Steiner-tree BFS and streams delta tile writes over UART, verifying **`16 / 16` bit-exact counter recovery** on `Core 0`.

### Clean-Room Verilog-to-Recipe Compiler (`host/verilog_to_regrow8_recipe.py`)
* Compiles standard behavioral Verilog-2001 modules (`examples/counter4_behav.v`, `examples/crc4_sieve.v`) into cone-clustered declarative `.txt` recipes (`NOT`, `AND`, `OR`, `XOR`, `MUX`, `DFF`) via open-source `Yosys` (`synth`, `async2sync`, `dfflegalize -cell $_DFF_P_ 0`, `abc -g AND,OR,XOR,MUX`).
* Paired with `host/regrow8_recipe_to_verilog.py` and `host/cleanroom_placer_router.py`, this completes a 100% clean-room **Behavioral Verilog -> `.txt` Recipe -> Self-Healing Soft-Fabric / Gowin Bitstream** pipeline verified cycle-for-cycle in `host/test_verilog_to_recipe.py` (including 10% permanent stuck-at-0 fault survival on the `32 × 32` soft-fabric).

```bash
# Compile any behavioral Verilog-2001 module into a Regrow-8 recipe
python3 host/verilog_to_regrow8_recipe.py examples/crc4_sieve.v -o recipes/crc4_sieve.txt
```

### Measured Gowin `GW1NR-9` Synthesis & Bench Summary

| Target | Resource Usage (`GW1NR-LV9QN88PC6/I5`) | `nextpnr` Max Clock (`Fmax`) | Hardware Bench Result (`27 MHz` / `115,200` 8N1) |
| :--- | :--- | :---: | :--- |
| **Phase 1 (`P:RG8_P1`)** | LUT4 + FF direct netlist (`0` BSRAM) | `> 80 MHz` | `16 / 16` counter states verified on LEDs + UART |
| **Phase 2 (`P:RG8_2X32`)** | **`22 / 26` `DPB` BSRAMs** (`-nodram`) | **`38.07 MHz`** | `W:0:DEAD` hardware reject -> `156` delta writes -> **`16 / 16` recovery** |

---

## Quick Start

### 1. Run All RTL Simulations & Self-Healing Demo (~3 Seconds, No Board Needed)

Requires only `iverilog` (`Icarus Verilog`) and `python3` (standard library only; no `pip` or `npm` packages required):

```bash
make test
```

Expected output from the dual-core self-healing test:

```json
{
  "ping": "P:RG8_2X32",
  "side": 32,
  "initial_writes_per_core": 154,
  "initial_critical_ticks": 66,
  "victim_tile": 264,
  "hardware_write_reject": "W:0:DEAD",
  "repaired_critical_ticks": 68,
  "repair_delta_writes": 174,
  "pre_fault_vectors": "16/16 (Core 0 & Core 1)",
  "post_repair_vectors": "16/16 (Core 0 recovered, Core 1 uninterrupted)",
  "status": "S:0000:0002:0001:0000:13EC"
}
```

### 2. Synthesize, Flash & Run on a Sipeed Tang Nano 9K

With [OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) (`yosys`, `nextpnr-himbaechel`, `gowin_pack`, `openFPGALoader`) in your `PATH` and a Tang Nano 9K plugged in over USB-C (zero jumper wires required):

```bash
# Synthesize & pack Phase 2 Dual-Core 32x32 BSRAM bitstream
make build-p2

# Load into Tang Nano 9K SRAM (volatile — leaves onboard SPI flash untouched)
make flash-p2

# Run live hardware grow -> zap -> hardware-reject -> regrow verification over USB-UART
make hw-demo PORT=/dev/ttyUSB2
```

---

## UART ASCII Protocol (`115,200` 8N1, Pins 17/18)

| Command | Response | Description |
| :--- | :--- | :--- |
| `P` | `P:RG8_2X32` | Identify bitstream and per-core grid dimension |
| `Z<C>` | `Z:<C>:OK` | Clear tiles and state on core `C` (`0` or `1`) |
| `W<C><TTT><CCCCC><18-hex>` | `W:<C>:OK` / `W:<C>:DEAD` | Write 20-bit gate config + 72-bit wire muxes to tile `TTT` (hardware-rejected if dead) |
| `D<C><TTT>` | `D:<C>:OK` | Inject permanent stuck-at-0 fault at tile `TTT` on core `C` |
| `B<C><TTT>` | `B:<C>:<0\|1>` | Probe hardware tile health (`1` = healthy, `0` = dead) |
| `I<C><HHHH>` | `I:<C>:OK` | Drive 16-bit virtual input pads on core `C` |
| `O<C>` | `O:<C>:<HHHH>` | Read 16-bit virtual output pads on core `C` |
| `K<NN>` | `K:OK` | Advance `NN` (hex) wire-propagation sub-ticks on both cores |
| `R` | `R:OK` | Pulse synchronous recipe `DFF` rising clock edge on both cores |
| `S` | `S:<O0>:<O1>:<F0>:<F1>:<T0>` | Read outputs, cumulative fault counters, and tick counter |

---

## License

MIT License · Copyright (c) 2026 Baruch Gurwitz (Polylithic Research Lab). Architectural inspiration credited to [`quietmaintainer/Regrow-8`](https://github.com/quietmaintainer/Regrow-8) (zero upstream code or recipe files redistributed).
