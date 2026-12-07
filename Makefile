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
# -Wno-fatal: the TBs are Verilog-2005 width idioms iverilog tolerated;
# keep them as warnings so they don't abort the build.
VFLAGS   := --binary --timing -Wno-fatal -CFLAGS -O2

# Wiki sources and rendered output (see `make html`).
WIKI_SRC := $(wildcard wiki/*.md)
WIKI_OUT := $(patsubst wiki/%.md,build/html/%.html,$(WIKI_SRC))
WIKI_CSS := wiki/style.css

SHELL := /bin/bash

# The one remaining ext body of the Virdant/Verilog split (src/usb.vir):
# the SB_IO pad pair (the only `inout` in the design).  The POR and the
# indexed memories (the two FIFOs and the descriptor ROM) are plain
# Virdant mods now (usb::UsbPor; usb::TxFifo / usb::RxFifo / usb::DescRom
# over the `memory` construct, DescRom's image in mem/desc_rom.hex); the
# old ext/usb_uart.sv and ext/echo_fifo.sv are gone -- keep them out of
# any compile or iverilog rejects the duplicate module.
PADS_SV  := ext/usb_pads.sv
EXT_SRVS := $(PADS_SV)
# crc.sv / endpoint.sv / phy.sv / nrzi.sv / bitstuffing.sv come from
# src/crc.vir / src/endpoint.vir / src/phy.vir / src/nrzi.vir /
# src/bitstuffing.vir (see also the import lines at the top of
# src/usb.vir and src/phy.vir).
# Core = everything a TB that doesn't drive the echo path can elaborate
# without build/echo.sv; USB_BUILD adds echo/uart on top for the serial
# TB and synth.
USB_BUILD_CORE := build/builtin.sv build/crc.sv build/endpoint.sv build/rx.sv build/tx.sv build/mem.sv build/usb.sv build/usb_descriptors.sv build/usb_desc_table.sv build/usb_router.sv build/phy.sv build/nrzi.sv build/bitstuffing.sv build/lib_bram.sv build/lib_fifo.sv
USB_BUILD := $(USB_BUILD_CORE) build/board_por.sv build/board_pads.sv build/echo.sv build/uart.sv

# Testbench sources.  tb/usb_host_bfm.v is an include file (tasks/macros
# meant to be `include`d inside a TB module) and is never compiled on its own.
TB_SIM_BFM_INC := tb/usb_host_bfm.v

# iverilog-only behavioural cell models: yosys/nextpnr treat SB_IO and
# SB_RAM40_4K as native cells, iverilog needs a simulation model (same
# pattern as sb_io_sim.v).  sb_ram_sim.v is needed by every test target
# that compiles build/usb.sv -- usb::RxRam / usb::SnapRam are plain
# Virdant mods over ice40::SbRam40_4k cells now.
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

## build — Virdant-side green check.  src/top.vir now carries a real
## `export mod Top for ice40::Fomu` (platform wrapper), so vir build
## emits the wrapper `module Top` (instantiating the ext mod
## \top::FomuTop) into build/top.sv plus the manifest.  The check is
## that the wrapper EXISTS — the old "top.sv must stay empty"
## invariant guarded against the ext mod drifting into codegen and
## died with the platform export.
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

## test — the PoC's primary acceptance: all iverilog testbenches pass.
test: build test-crc test-usb-phy test-usb-serial

# The crc and usb-phy TBs need only the modules they drive directly +
# the ones instantiated inside usb.sv -- NOT echo/uart (build/echo.sv
# instantiates the uart::UartSender/UartReceiver mods, which only land
# in build/uart.sv).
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
