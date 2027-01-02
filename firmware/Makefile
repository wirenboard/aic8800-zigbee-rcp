# The resident stub. Builds build/{stub.bin,stub.elf,stub.base,offs.json,layout.json}; needs arm-none-eabi-gcc, gcc.
#   LAYOUT=small (default, the one used in all measurements): 20 KB at 0x1DA000, in RAM the RF test firmware keeps for
#       USB aggregation and does not use in this mode
#   LAYOUT=big:  38 KB at 0x165800, behind the firmware image; has room for the more sensitive preamble detector of
#       det.c. Experimental.
#   LAYOUT=soft: the place of `big`, the detector of `small`, the preamble search of zbacq.c, the soft-decision frame
#       decoder of zbsoft.c and the code for the spare core, core2.c, which also uses the place of `small` (0x1DA000).
#       Experimental, only run in the emulator.
LAYOUT ?= small
O ?= build
ifeq ($(LAYOUT),big)
BASE = 0x165800
CB = 0x9800
LAY = {"cb": 38912, "out": 39936, "out_cap": 1024, "out_cap_listen": 2048, "rcp": 215040, "det": 2}
DEFS = -DDET2 -DZB_HAS_MF
else ifeq ($(LAYOUT),soft)
BASE = 0x165800
CB = 0x9800
LAY = {"cb": 38912, "out": 39936, "out_cap": 1024, "out_cap_listen": 2048, "rcp": 215040, "core2": 1}
DEFS = -DZB_SOFTDEC -DZB_HAS_MF -DZB_ACQ -DAQ_ASM
SOFTS = zbsoftk.S zbacqs.S
SOFTO = zbacq.o core2.o
else
BASE = 0x1DA000
CB = 0x4400
LAY = {"cb": 17408, "out": 18432, "out_cap": 1024, "out_cap_listen": 2048, "rcp": -262144}
endif
DEFS += -DZB_NO_GENERIC -DZB_NO_SCAN -DZB_FAST5 -DTX_PAD=3
CROSS ?= arm-none-eabi-
CFLAGS = -mcpu=cortex-m4 -mthumb -Os -ffreestanding -fno-builtin -fno-tree-loop-distribute-patterns -ffunction-sections -Wall $(DEFS)
LDFLAGS = -nostdlib -Wl,-T,link.ld -Wl,--defsym,BASE=$(BASE) -Wl,--defsym,CODE_MAX=$(CB) -Wl,--defsym,CB_OFF=$(CB) \
	-Wl,--build-id=none -Wl,--gc-sections
OBJ = $(addprefix $(O)/,stub_main.o rcp.o zbdemod.o $(SOFTO))

all: $(O)/stub.bin
$(O)/%.o: %.c $(wildcard *.h) det.c zbsoft.c Makefile FORCE
	@mkdir -p $(O)
	$(CROSS)gcc $(CFLAGS) -c -o $@ $<
$(O)/stub.elf: $(OBJ) entry.S zbfast.S tx.S $(SOFTS) link.ld
	$(CROSS)gcc $(CFLAGS) $(LDFLAGS) -o $@ entry.S zbfast.S tx.S $(SOFTS) $(OBJ)
	@! $(CROSS)nm -u $@ | grep . || { echo "undefined symbols"; exit 1; }
	@# the linker checks the code; the variables behind it must also end before the control block
	@set -- $$($(CROSS)nm -n -S $@ | awk 'NF == 4 && $$3 ~ /[bBdD]/ {v = $$1; n = $$2} $$NF == "cb" {c = $$1} END {print v, n, c}'); \
	room=$$((0x$$3 - 0x$${1} - 0x$${2})); [ $$room -ge 0 ] || { echo "the variables reach the control block"; exit 1; }; \
	echo "room left before the control block: $$room bytes"
$(O)/stub.bin: $(O)/stub.elf offs.c
	gcc $(DEFS) -o $(O)/offs offs.c && $(O)/offs > $(O)/offs.json
	echo $(BASE) > $(O)/stub.base
	echo '$(LAY)' > $(O)/layout.json
	$(CROSS)objcopy -O binary $< $@
	@$(CROSS)size $<
clean:
	rm -rf $(O)
FORCE:
.PHONY: all clean FORCE
