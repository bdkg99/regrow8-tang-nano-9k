# ============================================================================
# regrow8-tang-nano-9k — Top-Level Simulation, Synthesis & Flash Makefile
# ============================================================================

PORT ?= /dev/ttyUSB2

.PHONY: test sim build build-p1 build-p2 flash-p1 flash-p2 hw-demo clean

test: sim
	python3 host/regrow8_tang_host.py --sim --side 32 --dual-peer-demo
	python3 host/regrow8_recipe_to_verilog.py recipes/counter.txt --out /tmp/regrow8_smoke_counter.v && rm -f /tmp/regrow8_smoke_counter.v
	python3 host/test_verilog_to_recipe.py -v

sim:
	$(MAKE) -C rtl/phase1_direct sim
	$(MAKE) -C rtl/phase2_soft_fabric sim

build: build-p1 build-p2

build-p1:
	$(MAKE) -C rtl/phase1_direct build

build-p2:
	$(MAKE) -C rtl/phase2_soft_fabric build

flash-p1:
	$(MAKE) -C rtl/phase1_direct flash

flash-p2:
	$(MAKE) -C rtl/phase2_soft_fabric flash

hw-demo:
	python3 host/regrow8_tang_host.py --port $(PORT) --side 32 --dual-peer-demo

clean:
	$(MAKE) -C rtl/phase1_direct clean
	$(MAKE) -C rtl/phase2_soft_fabric clean
