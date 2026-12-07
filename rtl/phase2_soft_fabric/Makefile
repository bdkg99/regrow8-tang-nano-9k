BOARD     = tangnano9k
DEVICE    = GW1NR-LV9QN88PC6/I5
FAMILY    = GW1N-9C
TOP       = tang_nano_9k_regrow8_dual_top
BUILD_DIR = build_out
CST_FILE  = ../../constraints/tang_nano_9k.cst

VERILOG_SRCS = \
	../common/uart_rx.v \
	../common/uart_tx.v \
	regrow8_soft_fabric_core.v \
	tang_nano_9k_regrow8_dual_top.v

JSON = $(BUILD_DIR)/$(TOP).json
PNR  = $(BUILD_DIR)/$(TOP)_pnr.json
FS   = $(BUILD_DIR)/$(TOP).fs
SIM  = $(BUILD_DIR)/tb_regrow8_dual.vvp

.PHONY: all build flash flash-perm sim clean

all: build

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(JSON): $(VERILOG_SRCS) | $(BUILD_DIR)
	yosys -p "synth_gowin -nodram -top $(TOP) -json $(JSON)" $(VERILOG_SRCS)

$(PNR): $(JSON) $(CST_FILE)
	nextpnr-himbaechel --json $(JSON) --write $(PNR) --device $(DEVICE) --vopt family=$(FAMILY) --vopt cst=$(CST_FILE)

$(FS): $(PNR)
	gowin_pack -d $(FAMILY) -o $(FS) $(PNR)

build: $(FS)

flash: $(FS)
	openFPGALoader -b $(BOARD) $(FS)

flash-perm: $(FS)
	openFPGALoader -b $(BOARD) -f $(FS)

sim: $(VERILOG_SRCS) tb_regrow8_dual.v | $(BUILD_DIR)
	iverilog -g2001 -Wall -o $(SIM) $(VERILOG_SRCS) tb_regrow8_dual.v
	vvp $(SIM)

clean:
	rm -rf $(BUILD_DIR)
