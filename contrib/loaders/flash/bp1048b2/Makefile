# SPDX-License-Identifier: GPL-2.0-or-later

BIN2C = ../../../../src/helper/bin2char.sh

CROSS_COMPILE ?= nds32le-elf-

CC = $(CROSS_COMPILE)gcc
OBJCOPY = $(CROSS_COMPILE)objcopy
OBJDUMP = $(CROSS_COMPILE)objdump

# Baseline NDS32 V3 without FPU: the FPU may be disabled when the algorithm
# runs. Some toolchain drivers force a hard-float ABI, so cc1 is invoked
# directly. No data, rodata or jump tables: the code must run at any address.
CC1 = $(shell $(CC) -print-prog-name=cc1)
CC1FLAGS = -quiet -march=v3 -mcpu=n1033 -mabi=2 -mno-ext-fpu-sp -mno-ext-fpu-dp \
	-mno-ext-perf -mno-ext-perf2 -mno-ext-string -ffreestanding -fno-builtin \
	-fno-common -fno-jump-tables -Os -Wall -Werror \
	-isystem $(shell $(CC) -print-file-name=include)

all: bp1048b2_flash.inc

.PHONY: all clean

bp1048b2_flash.o: bp1048b2_flash.c
	$(CC1) $(CC1FLAGS) $< -o $*.s
	$(CC) -march=v3 -c $*.s -o $@
	! $(OBJDUMP) -d $@ | grep -E 'fm[tf]sr|\$$f[sd][0-9]'

# Link at two addresses; identical binaries prove position independence
bp1048b2_flash_%.elf: bp1048b2_flash.o bp1048b2.ld
	$(CC) -nostdlib -nostartfiles -Wl,--defsym=LOAD_ADDRESS=$* -T bp1048b2.ld $< -o $@

bp1048b2_flash.bin: bp1048b2_flash_0x20000000.elf bp1048b2_flash_0x20010400.elf
	$(OBJCOPY) -O binary $< $@
	$(OBJCOPY) -O binary $(word 2,$^) $@.check
	cmp $@ $@.check
	rm -f $@.check

%.inc: %.bin
	$(BIN2C) < $< > $@

%.lst: %_0x20000000.elf
	$(OBJDUMP) -d $< > $@

clean:
	-rm -f *.elf *.o *.s *.lst *.bin *.inc
