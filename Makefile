# Fomu UART-over-USB PoC — build / test / synth flow.
#
# HARD RULE (plan §0 rule 5, §6): there is NO upload/flash target in this
# Makefile and there must never be one.  `vir upload` now builds a
# bitstream (src/top.vir carries the platform export) but flashing/
# hardware bring-up is the operator's call — nothing here runs it.

VIR      := $(HOME)/.local/virdant/bin/vir
VERILATOR := verilator
YOSYS    := yosys
NEXTPNR  := nextpnr-ice40
PANDOC   := pandoc

# Verilator flags: --binary compiles TB + DUT into one executable,
# --timing enables the event-driven TB constructs (# delays, @, wait).
# -Wno-fatal: the TBs use loose Verilog-2005 width idioms; keep them as
# warnings so they don't abort the build.
VFLAGS   := --binary --timing -Wno-fatal -CFLAGS -O2

# Wiki sources and rendered output (see `make html`).
WIKI_SRC := $(wildcard wiki/*.md)
WIKI_OUT := $(patsubst wiki/%.md,build/html/%.html,$(WIKI_SRC))
WIKI_CSS := wiki/style.css

SHELL := /bin/bash

# The only hand-written Verilog: the SB_IO pad pair (the only `inout`).
PADS_SV  := ext/usb_pads.sv
EXT_SRVS := $(PADS_SV)
# Generated Verilog, grouped by the src/ filename prefixes.  Core = the
# USB device (usb_*, cdc_*, lib_*), enough for the crc and phy TBs;
# USB_BUILD adds the board and application code for the serial TB and
# synth.
# (usb_types holds no mods, so it emits no Verilog.)
USB_BUILD_CORE := build/builtin.sv $(filter-out build/usb_types.sv,$(patsubst src/%.vir,build/%.sv,$(wildcard src/usb_*.vir src/cdc_*.vir src/lib_*.vir)))
USB_BUILD := $(USB_BUILD_CORE) $(patsubst src/%.vir,build/%.sv,$(wildcard src/board_*.vir src/app_*.vir))

# Testbench sources.  tb/usb_host_bfm.v is an include file (tasks/macros
# meant to be `include`d inside a TB module) and is never compiled on its own.
TB_SIM_BFM_INC := tb/usb_host_bfm.v

# Simulation models of the iCE40 SB_RAM40_4K and SB_IO cells (yosys and
# nextpnr treat them as native cells).
SB_RAM_SIM := tb/sb_ram_sim.v

## html — render wiki/*.md to build/html/*.html for browser reading.
## One page per module plus the overview pages; Home.html is the index.
## The dark stylesheet (wiki/style.css) is INLINED into every page via
## --include-in-header, so each file is self-contained (a separate
## style.css once silently failed to copy and the pages rendered white).
## Mermaid diagrams are emitted as plain code blocks (no JS in the output).
html: $(WIKI_OUT) | build/html

build/html:
	mkdir -p build/html

build/html/style.header.html: $(WIKI_CSS) | build/html
	printf '<style>\n' > $@
	cat $(WIKI_CSS) >> $@
	printf '</style>\n' >> $@

build/html/%.html: wiki/%.md build/html/style.header.html | build/html
	$(PANDOC) --from gfm --to html5 --standalone --toc --toc-depth=2 \
	    --include-in-header=build/html/style.header.html \
	    --metadata title="$*" \
	    --metadata pagetitle="$*" $< \
	    | sed -E 's/href="([^"#?]*)\.md"/href="\1.html"/g' > $@

.PHONY: all build test synth tools clean html descriptors
.DEFAULT_GOAL := all

all: build test synth

## build — vir build, checking that the platform wrapper (build/top.sv,
## from src/top.vir's `Top for ice40::Fomu`) was emitted.
build:
	python3 scripts/gen_descriptors.py --check
	$(VIR) build
	@test -s build/top.sv || { \
	    echo 'FAIL: build/top.sv is empty -- no platform wrapper emitted'; \
	    exit 1; }
	# NOTE: vir build copies the ext sources into build/ext/ itself and
	# its generated script reads them from there -- do NOT copy ext/*.sv
	# into build/ manually (a stale manual copy once made vir upload
	# synthesize old RTL, and a fresh one now collides with vir's own
	# copy: 'Re-definition of module').

## descriptors — regenerate mem/desc_rom.bin and src/usb_desc_table.vir
## from scripts/gen_descriptors.py (the single descriptor source).  Both
## outputs are checked in; `build` fails if they are stale.
descriptors:
	python3 scripts/gen_descriptors.py

## test — the PoC's primary acceptance: all Verilator testbenches pass.
test: build test-crc test-usb-phy test-usb-serial

test-crc: tools
	$(VERILATOR) $(VFLAGS) --top-module tb_crc -o tb_crc_ver \
	    --Mdir build/obj_verilator_crc $(SB_RAM_SIM) \
	    $(USB_BUILD_CORE) tb/tb_crc.v
	build/obj_verilator_crc/tb_crc_ver

test-usb-phy: tools
	$(VERILATOR) $(VFLAGS) --top-module tb_usb_phy -o tb_usb_phy_ver \
	    --Mdir build/obj_verilator_phy \
	    $(SB_RAM_SIM) $(USB_BUILD_CORE) tb/usb_host_bfm.v tb/tb_usb_phy.v
	build/obj_verilator_phy/tb_usb_phy_ver

test-usb-serial: tools
	$(VERILATOR) $(VFLAGS) --top-module tb_usb_serial -o tb_usb_serial_ver \
	    --Mdir build/obj_verilator_serial \
	    $(EXT_SRVS) $(USB_BUILD) \
	    tb/sb_io_sim.v tb/sb_ram_sim.v tb/usb_host_bfm.v \
	    tb/tb_usb_serial.v
	build/obj_verilator_serial/tb_usb_serial_ver

## synth — yosys synth_ice40 + nextpnr UP5K at 48 MHz on the same design
## `vir upload` would flash: the platform wrapper (build/top.sv) + the SB_IO
## pads + the descriptor/FIFO memories.  Plain tool flow for timing
## measurement; still NO upload target (see header).
synth: build tools
	mkdir -p build
	set -o pipefail; \
	$(YOSYS) -p "read_verilog $(EXT_SRVS) $(USB_BUILD) build/top.sv; synth_ice40 -top top::Top -json build/top.json" \
	    | tee build/yosys.log
	set -o pipefail; \
	$(NEXTPNR) --up5k --package uwg30 --json build/top.json \
	    --pcf fomu.pcf --asc build/top.asc --freq 48 2>&1 | tee build/nextpnr.log

## tools — verify the toolchain is present before using it.
tools:
	@command -v $(VERILATOR) >/dev/null || { echo 'FAIL: verilator not on PATH'; exit 1; }
	@command -v $(YOSYS)    >/dev/null || { echo 'FAIL: yosys not on PATH'; exit 1; }
	@command -v $(NEXTPNR)  >/dev/null || { echo 'FAIL: nextpnr-ice40 not on PATH'; exit 1; }
	@test -x $(VIR) || { echo 'FAIL: vir not at $(VIR)'; exit 1; }

clean:
	rm -f build/top.json build/top.asc build/*.log
	rm -rf build/obj_verilator_*
	rm -rf build/html
