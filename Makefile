SHELL := /bin/sh
IVERILOG ?= iverilog
VVP ?= vvp
YOSYS ?= yosys
BUILD ?= build
RTL := $(sort $(wildcard rtl/*.v rtl/*/*.v))
UNITS := buffer_tb operations_tb receiver_tb compensation_tb
UNIT_RUNS := $(addprefix $(BUILD)/,$(UNITS))
.PHONY: all test synth acceptance clean
all: test synth
$(BUILD):
	mkdir -p "$@"
$(BUILD)/%: tests/%.v $(RTL) | $(BUILD)
	$(IVERILOG) -g2012 -Wall -Wno-timescale -s $* -o "$@" $(RTL) "$<"
test: $(UNIT_RUNS) $(BUILD)/capture_tb
	set -e; for test in $(UNIT_RUNS) $(BUILD)/capture_tb; do $(VVP) "$$test"; done
acceptance: $(BUILD)/capture_tb
	$(VVP) "$<" +waves="$(BUILD)/capture.vcd"
	test -s "$(BUILD)/capture.vcd"
synth: | $(BUILD)
	$(YOSYS) -Q -q -l "$(BUILD)/synthesis.log" -p 'read_verilog $(RTL); hierarchy -check -top capture_hub; synth -flatten -top capture_hub -noabc; check -assert; select -assert-none t:$$*latch* t:$$_*LATCH*; select -assert-max 25000 t:*; select -assert-max 5700 t:*DFF*; stat; write_json $(BUILD)/capture.json'
	tail -n 22 "$(BUILD)/synthesis.log"
clean:
	rm -f "$(UNIT_RUNS)" "$(BUILD)/capture_tb" "$(BUILD)/capture.vcd" "$(BUILD)/capture.json" "$(BUILD)/synthesis.log"
