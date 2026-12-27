# Builds the firmware for the EV3 without Code Composer Studio.
#
#     make PRU_CGT=/path/to/ti-cgt-pru_2.2.1
#
# The result is ev3-pru1.fw, which goes to ev3/firmware/ in lego-linux-drivers.

PRU_CGT ?= $(HOME)/bin/ti-cgt-pru_2.2.1
BUILD ?= build
VERSION ?= $(shell git describe --tags --match "ev3-pru1-v*" --dirty)

CLPRU := $(PRU_CGT)/bin/clpru
STRIPPRU := $(PRU_CGT)/bin/strippru

SSP := pru-software-support-package
RPMSG := $(SSP)/lib/src/rpmsg_lib

# The PRU in the AM1808 is the oldest version and does not have a multiplier.
CFLAGS := --silicon_version=1 -O2 --define=AM18XX --diag_warning=225 --display_error_number \
	--endian=little --include_path=$(PRU_CGT)/include \
	--include_path=include --include_path=$(SSP)/include
LIB_CFLAGS := --opt_for_speed=0
LDFLAGS := --heap_size=0x100 --stack_size=0x100 --search_path=$(PRU_CGT)/lib \
	--warn_sections --ram_model

HEADERS := $(wildcard ev3-pru1/*.h include/am18xx/*.h $(SSP)/include/*.h)

all: ev3-pru1.fw

ev3-pru1.fw: $(BUILD)/ev3-pru1.out
	$(STRIPPRU) --postlink --outfile=$@ $<

$(BUILD)/ev3-pru1.out: $(addprefix $(BUILD)/,main.obj version.obj pru_rpmsg.obj pru_virtqueue.obj) ev3-pru1/AM18xx_PRU.cmd
	$(CLPRU) $(CFLAGS) --run_linker $(LDFLAGS) --map_file=$(@:.out=.map) \
		--output_file=$@ $^ --library=libc.a

$(BUILD)/main.obj: ev3-pru1/main.c $(HEADERS) | $(BUILD)
	$(CLPRU) $(CFLAGS) --output_file=$@ $<

# The linker puts this in the file, but it is not loaded into the PRU.
$(BUILD)/version.asm: FORCE | $(BUILD)
	@test -n "$(VERSION)" || { echo "error: set VERSION, there is no git tag" >&2; exit 1; }
	@printf '\t.sect ".version"\n\t.retain\n\t.cstring "%s"\n' "$(VERSION)" > $@

$(BUILD)/version.obj: $(BUILD)/version.asm
	$(CLPRU) $(CFLAGS) --output_file=$@ $<

$(BUILD)/%.obj: $(RPMSG)/%.c $(HEADERS) | $(BUILD)
	$(CLPRU) $(CFLAGS) $(LIB_CFLAGS) --output_file=$@ $<

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD) ev3-pru1.fw

FORCE:

.PHONY: all clean FORCE
