PYTHON ?= python3
VERILATOR ?= verilator

.DEFAULT_GOAL := rtl-lint

MICROCODE_RTL_STAMP := .build/microcode-rtl/.stamp
MICROCODE_RTL_DEPS  := $(wildcard microcode/src/*.asm microcode/tools/*.py)

.PHONY: microcode microcode-rtl microcode-check rtl-lint clean

microcode: microcode-rtl

$(MICROCODE_RTL_STAMP): $(MICROCODE_RTL_DEPS)
	$(PYTHON) microcode/tools/build.py --output .build/microcode-rtl
	@echo "open" > $@

microcode-rtl: $(MICROCODE_RTL_STAMP)

microcode-check:
	$(MAKE) -C microcode check

rtl-lint: $(MICROCODE_RTL_STAMP)
	mkdir -p .build/rtl
	$(VERILATOR) --lint-only --timing --assert --top-module z86 -f rtl/files.f
	$(VERILATOR) --lint-only --timing --assert --top-module z86_top -DZ86_L2 -DZ86_HARDWARE -f rtl/files.f
	$(VERILATOR) --lint-only --timing --assert --top-module z86_top -DZ86_L2 -DZ86_HARDWARE -DZ86_PROFILE_LITE -f rtl/files.f

clean:
	rm -rf .build microcode/.build
