# SPDX-License-Identifier: GPL-2.0-or-later

BIN2C = ../../../src/helper/bin2char.sh

ARM_CROSS_COMPILE ?= arm-none-eabi-
ARM_AS      ?= $(ARM_CROSS_COMPILE)as
ARM_OBJCOPY ?= $(ARM_CROSS_COMPILE)objcopy

ARM_AFLAGS = -EL

RISCV_CROSS_COMPILE ?= riscv64-unknown-elf-
RISCV_CC      ?= $(RISCV_CROSS_COMPILE)gcc
RISCV_OBJCOPY ?= $(RISCV_CROSS_COMPILE)objcopy
RISCV32_CFLAGS = -march=rv32e -mabi=ilp32e -nostdlib -nostartfiles -Os -fPIC
RISCV64_CFLAGS = -march=rv64i -mabi=lp64 -nostdlib -nostartfiles -Os -fPIC

NDS32_CROSS_COMPILE ?= nds32le-elf-
NDS32_CC      ?= $(NDS32_CROSS_COMPILE)gcc
NDS32_OBJCOPY ?= $(NDS32_CROSS_COMPILE)objcopy
NDS32_OBJDUMP ?= $(NDS32_CROSS_COMPILE)objdump
# Baseline NDS32 V3 without FPU (the FPU may be disabled). Some toolchain
# drivers force a hard-float ABI, so cc1 is invoked directly.
NDS32_CC1      = $(shell $(NDS32_CC) -print-prog-name=cc1)
NDS32_CC1FLAGS = -quiet -march=v3 -mcpu=n1033 -mabi=2 -mno-ext-fpu-sp -mno-ext-fpu-dp \
	-mno-ext-perf -mno-ext-perf2 -mno-ext-string -ffreestanding -fno-builtin \
	-fno-jump-tables -Os -Wall -Werror -isystem $(shell $(NDS32_CC) -print-file-name=include)

all:	arm riscv nds32

arm: armv4_5_crc.inc armv7m_crc.inc

riscv:	riscv32_crc.inc riscv64_crc.inc

nds32:	nds32_crc.inc

armv4_5_%.elf: armv4_5_%.s
	$(ARM_AS) $(ARM_AFLAGS) $< -o $@

armv4_5_%.bin: armv4_5_%.elf
	$(ARM_OBJCOPY) -Obinary $< $@

armv7m_%.elf: armv7m_%.s
	$(ARM_AS) $(ARM_AFLAGS) $< -o $@

armv7m_%.bin: armv7m_%.elf
	$(ARM_OBJCOPY) -Obinary $< $@

%.inc: %.bin
	$(BIN2C) < $< > $@

riscv32_%.elf:	riscv_%.c
	$(RISCV_CC) $(RISCV32_CFLAGS) $< -o $@

riscv64_%.elf:	riscv_%.c
	$(RISCV_CC) $(RISCV64_CFLAGS) $< -o $@

riscv%.bin:	riscv%.elf
	$(RISCV_OBJCOPY) -Obinary $< $@

# Link at two addresses; identical binaries prove position independence
nds32_%.bin:	nds32_%.c nds32.lds
	$(NDS32_CC1) $(NDS32_CC1FLAGS) $< -o nds32_$*.s
	$(NDS32_CC) -march=v3 -c nds32_$*.s -o nds32_$*.o
	! $(NDS32_OBJDUMP) -d nds32_$*.o | grep -E 'fm[tf]sr|\$$f[sd][0-9]'
	$(NDS32_CC) -nostdlib -nostartfiles -Wl,--defsym=LOAD_ADDRESS=0x20000000 -T nds32.lds nds32_$*.o -o nds32_$*_a.elf
	$(NDS32_CC) -nostdlib -nostartfiles -Wl,--defsym=LOAD_ADDRESS=0x20010400 -T nds32.lds nds32_$*.o -o nds32_$*_b.elf
	$(NDS32_OBJCOPY) -Obinary nds32_$*_a.elf $@
	$(NDS32_OBJCOPY) -Obinary nds32_$*_b.elf $@.check
	cmp $@ $@.check
	rm -f $@.check nds32_$*.s nds32_$*.o nds32_$*_a.elf nds32_$*_b.elf

clean:
	-rm -f *.elf *.bin *.inc
