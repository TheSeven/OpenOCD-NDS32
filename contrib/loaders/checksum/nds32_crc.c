// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * CRC32 as used by GDB's qCRC (polynomial 0x04c11db7, MSB first,
 * initial value 0xffffffff, no final XOR) for NDS32 targets.
 * Called with $r0 = address, $r1 = length and $sp pointing to at least
 * 1.5 KiB of stack; returns the CRC in $r0 and stops with "break 0".
 * The lookup table is built on the stack to keep the code position
 * independent.
 */

#include <stdint.h>

uint32_t nds32_crc(const volatile uint8_t *buffer, uint32_t length)
{
	uint32_t table[256];

	for (uint32_t i = 0; i < 256; i++) {
		uint32_t c = i << 24;
		for (unsigned int j = 0; j < 8; j++)
			c = (c & 0x80000000u) ? (c << 1) ^ 0x04c11db7u : (c << 1);
		table[i] = c;
	}

	uint32_t crc = 0xffffffffu;
	while (length--)
		crc = (crc << 8) ^ table[((crc >> 24) ^ *buffer++) & 0xff];
	return crc;
}

__asm__(".section .entry,\"ax\"\n"
	".global _start\n"
	"_start:\n"
	"jal nds32_crc\n"
	"break 0\n"
);
