# Open-source flow: yosys + nextpnr-himbaechel (gowin) + apicula.
# Works with the oss-cad-suite binaries or the pip "yowasp-*" packages:
#   pip install yowasp-yosys yowasp-nextpnr-himbaechel-gowin apycula
# For yowasp:  make YOSYS=yowasp-yosys NEXTPNR=yowasp-nextpnr-himbaechel-gowin

YOSYS    ?= yosys
NEXTPNR  ?= nextpnr-himbaechel
PACK     ?= gowin_pack
LOADER   ?= openFPGALoader

DEVICE   = GW2AR-LV18QN88C8/I7
FAMILY   = GW2A-18C
TOP      = sdr_top
SRC      = src/sdr_top.v src/ddc.v src/cic_decim.v src/cic_decim_var.v src/cfir_dec2.v src/ch_fir.v src/fm_demod.v src/nb_wide.v src/sine_rom.v src/async_fifo.v src/spi_quad_slave.v src/i2c_master.v
BUILD    = build

all: $(BUILD)/$(TOP).fs

$(BUILD)/$(TOP).json: $(SRC) src/sine_rom_init.vh src/cfir_coef.vh src/wfm_coef.vh src/rds_nco.vh
	mkdir -p $(BUILD)
	$(YOSYS) -q -l $(BUILD)/yosys.log -p "read_verilog -Isrc $(SRC); synth_gowin -family gw2a -top $(TOP) -json $@"

$(BUILD)/$(TOP)_pnr.json: $(BUILD)/$(TOP).json tangnano20k.cst
	$(NEXTPNR) --json $< --write $@ --device $(DEVICE) --vopt family=$(FAMILY) \
		--vopt cst=tangnano20k.cst --freq 62 -l $(BUILD)/nextpnr.log

$(BUILD)/$(TOP).fs: $(BUILD)/$(TOP)_pnr.json
	$(PACK) -d $(FAMILY) --mspi_as_gpio -o $@ $<

src/sine_rom_init.vh:
	python3 tools/gen_sine.py

load: $(BUILD)/$(TOP).fs
	$(LOADER) -b tangnano20k $<

flash: $(BUILD)/$(TOP).fs
	$(LOADER) -b tangnano20k -f $<

sim:
	$(MAKE) -C sim

clean:
	rm -rf $(BUILD)

.PHONY: all load flash sim clean
