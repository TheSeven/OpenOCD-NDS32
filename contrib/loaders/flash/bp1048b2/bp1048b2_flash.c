// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * BP1048B2 SPI NOR flash algorithm, run from SRAM by the bp1048b2 flash
 * driver. The code is position independent: it uses no static data and
 * receives a pointer to its parameter block in $r0. It disables interrupts,
 * runs the requested operation through the flash controller at 0x40007000,
 * stores the result and stops with "break 0".
 *
 * The parameter block layout and operation/result codes are shared with
 * src/flash/nor/bp1048b2.c.
 */

#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define FSHC(offset) REG(0x40007000u + (offset))
#define ARBITER REG(0x40030000u)

#define SECTOR_SIZE 4096u
#define PAGE_SIZE 256u

enum {
	OP_INFO = 1,		/* out0 = JEDEC ID, out1 = status register */
	OP_READ = 2,		/* buffer = flash[offset, offset + length) */
	OP_ERASE = 3,		/* erase sectors that are not already blank */
	OP_PROGRAM = 4,		/* make sectors equal to buffer; erase and program as needed */
	OP_HASH = 5,		/* out0 = hash of flash[offset, offset + length) */
	OP_SECTOR_HASH = 6,	/* buffer[i] = hash of sector i in [offset, offset + length) */
};

enum {
	RESULT_OK = 0,
	RESULT_TIMEOUT = -1,
	RESULT_ARGUMENTS = -2,
	RESULT_WRITE_ENABLE = -3,
	RESULT_CONTROLLER = -4,
	RESULT_VERIFY = -5,		/* out0 = flash offset of the first mismatch */
};

struct params {
	uint32_t operation;
	uint32_t offset;
	uint32_t length;
	uint32_t buffer;
	int32_t result;
	uint32_t out0;
	uint32_t out1;
};

enum read_mode {
	READ_STORE,
	READ_COMPARE,
	READ_BLANK,
	READ_HASH,
};

/*
 * 32-bit FNV-1a over little-endian words: much cheaper than CRC32 on this
 * slow core, and every step is a bijection, so a single changed word always
 * changes the hash. Must match bp1048b2_hash() in src/flash/nor/bp1048b2.c.
 */
#define HASH_INIT 0x811c9dc5u
#define HASH_PRIME 0x01000193u

static int wait_mask(uint32_t address, uint32_t mask, uint32_t expected)
{
	for (uint32_t count = 0; count < 12000000; ++count)
		if ((REG(address) & mask) == expected)
			return RESULT_OK;
	return RESULT_TIMEOUT;
}

/* Drains read data of an interrupted transfer and waits for the controller. */
static int controller_idle(void)
{
	for (uint32_t count = 0; count < 12000000; ++count) {
		if ((FSHC(0x28) & 1) && !(FSHC(0x24) & 1)) {
			(void)FSHC(0);
			ARBITER = 0;
		} else if (!(FSHC(0x2c) & 1)) {
			return RESULT_OK;
		}
	}
	return RESULT_TIMEOUT;
}

static void command(uint32_t opcode, uint32_t address_bits, uint32_t mode, uint32_t length)
{
	FSHC(0x10) = opcode;
	FSHC(0x18) = (7u << 6) | address_bits;
	FSHC(0x1c) = mode;
	FSHC(0x0c) = length - 1;
	FSHC(0x20) = 1;
	ARBITER = 0;
	ARBITER = 1;
	ARBITER = 2;
}

static int status(void)
{
	FSHC(0x28) = 1;
	command(0x05, 0, 0x600, 1);
	if (wait_mask(0x40007024, 1, 0))
		return RESULT_TIMEOUT;
	int value = FSHC(0) & 0xff;
	ARBITER = 0;
	if (wait_mask(0x4000702c, 1, 0))
		return RESULT_TIMEOUT;
	FSHC(0x28) = 0;
	return value;
}

static int write_enable(void)
{
	command(0x06, 0, 0x700, 1);
	if (wait_mask(0x4000702c, 1, 0))
		return RESULT_TIMEOUT;
	int value = status();
	if (value < 0)
		return value;
	return (value & 2) ? RESULT_OK : RESULT_WRITE_ENABLE;
}

static int ready(void)
{
	for (unsigned int i = 0; i < 100000; ++i) {
		int value = status();
		if (value < 0)
			return value;
		if (!(value & 1))
			return RESULT_OK;
	}
	return RESULT_TIMEOUT;
}

static int erase_sector(uint32_t offset)
{
	int result = write_enable();
	if (!result) {
		FSHC(0x14) = offset;
		command(0x20, 23, 0x300, 1);
		result = wait_mask(0x4000702c, 1, 0);
	}
	return result ? result : ready();
}

static int program_page(uint32_t offset, const volatile uint32_t *source)
{
	int result = write_enable();
	if (!result) {
		FSHC(0x14) = offset;
		FSHC(4) = source[0];
		command(0x02, 23, 0x340, PAGE_SIZE);
		for (unsigned int i = 1; i < PAGE_SIZE / 4; ++i) {
			if (wait_mask(0x40007024, 8, 0)) {
				result = RESULT_TIMEOUT;
				break;
			}
			FSHC(4) = source[i];
			ARBITER = 0;
		}
		if (!result)
			result = wait_mask(0x4000702c, 1, 0);
	}
	return result ? result : ready();
}

/* Waits for a word in the RX FIFO; inlined because it is on the hot path */
static inline __attribute__((always_inline)) int rx_wait(void)
{
	for (uint32_t count = 12000000; count; --count)
		if (!(FSHC(0x24) & 1))
			return RESULT_OK;
	return RESULT_TIMEOUT;
}

/*
 * Streams flash[offset, offset + length) with single-bit fast reads.
 * Returns a negative result code, 0, or 1 if a compare/blank check found a
 * difference (*value is then the offset of the first difference). READ_HASH
 * updates *value. The CPU, not the SPI bus, limits the throughput, so each
 * mode has its own minimal loop.
 */
static int read_flash(uint32_t offset, uint32_t length, enum read_mode mode,
		volatile uint32_t *data, uint32_t *value)
{
	const uint32_t words = length / 4;
	uint32_t i = 0;

	FSHC(0x14) = offset;
	FSHC(0x28) = 1;
	command(0x0b, 31, 0x380, length);
	switch (mode) {
	case READ_STORE:
		for (; i < words; ++i) {
			if (rx_wait())
				return RESULT_TIMEOUT;
			data[i] = FSHC(0);
			ARBITER = 0;
		}
		break;
	case READ_HASH: {
		uint32_t hash = *value;
		for (; i < words; ++i) {
			if (rx_wait())
				return RESULT_TIMEOUT;
			hash = (hash ^ FSHC(0)) * HASH_PRIME;
			ARBITER = 0;
		}
		*value = hash;
		break;
	}
	case READ_COMPARE:
	case READ_BLANK:
		for (; i < words; ++i) {
			if (rx_wait())
				return RESULT_TIMEOUT;
			uint32_t word = FSHC(0);
			ARBITER = 0;
			if (word != (mode == READ_BLANK ? 0xffffffffu : data[i]))
				break;
		}
		if (i < words) {
			*value = offset + i * 4;
			/* consume the rest of the transfer */
			while (++i < words) {
				if (rx_wait())
					return RESULT_TIMEOUT;
				(void)FSHC(0);
				ARBITER = 0;
			}
			i = words + 1;
		}
		break;
	}
	if (wait_mask(0x4000702c, 1, 0))
		return RESULT_TIMEOUT;
	FSHC(0x28) = 0;
	return i > words;
}

/* Flash is executed in place at address 0; drop stale cached copies of a sector */
static void invalidate_sector(uint32_t offset)
{
	uint32_t icm_cfg, dcm_cfg;

	__asm__ volatile ("mfsr %0, $cr1\n\tmfsr %1, $cr2" : "=r"(icm_cfg), "=r"(dcm_cfg));
	uint32_t iline = (icm_cfg >> 6) & 7;
	uint32_t dline = (dcm_cfg >> 6) & 7;
	if (dline)
		for (uint32_t a = offset; a < offset + SECTOR_SIZE; a += 4u << dline)
			__asm__ volatile ("cctl %0, L1D_VA_INVAL" :: "r"(a) : "memory");
	if (iline)
		for (uint32_t a = offset; a < offset + SECTOR_SIZE; a += 4u << iline)
			__asm__ volatile ("cctl %0, L1I_VA_INVAL" :: "r"(a) : "memory");
	__asm__ volatile ("dsb\n\tisb" ::: "memory");
}

static int erase_if_needed(uint32_t offset)
{
	uint32_t where;
	int result = read_flash(offset, SECTOR_SIZE, READ_BLANK, 0, &where);
	if (result == 1) {
		result = erase_sector(offset);
		invalidate_sector(offset);
	}
	return result;
}

static int program_sector(uint32_t offset, const volatile uint32_t *source, uint32_t *where)
{
	int result = read_flash(offset, SECTOR_SIZE, READ_COMPARE,
			(volatile uint32_t *)source, where);
	if (result != 1)
		return result;
	result = erase_if_needed(offset);
	for (uint32_t page = 0; !result && page < SECTOR_SIZE; page += PAGE_SIZE) {
		const volatile uint32_t *words = source + page / 4;
		for (unsigned int i = 0; i < PAGE_SIZE / 4; ++i) {
			if (words[i] != 0xffffffffu) {
				result = program_page(offset + page, words);
				break;
			}
		}
	}
	invalidate_sector(offset);
	if (!result) {
		result = read_flash(offset, SECTOR_SIZE, READ_COMPARE,
				(volatile uint32_t *)source, where);
		if (result == 1)
			result = RESULT_VERIFY;
	}
	return result;
}

static int run(volatile struct params *params)
{
	uint32_t operation = params->operation;
	uint32_t offset = params->offset;
	uint32_t length = params->length;
	volatile uint32_t *buffer = (volatile uint32_t *)params->buffer;
	uint32_t value = 0;
	int result;

	if (!(FSHC(8) & 1) || (FSHC(0x54) & 1))
		return RESULT_CONTROLLER;
	if (controller_idle())
		return RESULT_TIMEOUT;

	if (operation == OP_INFO) {
		FSHC(0x28) = 1;
		command(0x9f, 0, 0x600, 3);
		result = wait_mask(0x40007024, 1, 0);
		if (result)
			return result;
		params->out0 = FSHC(0) & 0xffffff;
		ARBITER = 0;
		result = wait_mask(0x4000702c, 1, 0);
		if (result)
			return result;
		result = status();
		if (result < 0)
			return result;
		params->out1 = result;
		return RESULT_OK;
	}

	if (!length || (length & 3) || offset > 0x1000000 || length > 0x1000000 - offset)
		return RESULT_ARGUMENTS;

	switch (operation) {
	case OP_READ:
	case OP_HASH:
		/* The controller transfers at most 64 KiB per command */
		value = HASH_INIT;
		for (uint32_t done = 0; done < length; done += 0x10000) {
			uint32_t chunk = length - done > 0x10000 ? 0x10000 : length - done;
			result = read_flash(offset + done, chunk,
					operation == OP_READ ? READ_STORE : READ_HASH,
					buffer + done / 4, &value);
			if (result)
				return result;
		}
		params->out0 = value;
		return RESULT_OK;
	}

	if ((offset | length) & (SECTOR_SIZE - 1))
		return RESULT_ARGUMENTS;

	result = RESULT_ARGUMENTS;
	for (uint32_t done = 0; done < length; done += SECTOR_SIZE) {
		switch (operation) {
		case OP_ERASE:
			result = erase_if_needed(offset + done);
			break;
		case OP_PROGRAM:
			result = program_sector(offset + done, buffer + done / 4, &value);
			if (result == RESULT_VERIFY)
				params->out0 = value;
			break;
		case OP_SECTOR_HASH:
			value = HASH_INIT;
			result = read_flash(offset + done, SECTOR_SIZE, READ_HASH, 0, &value);
			buffer[done / SECTOR_SIZE] = value;
			break;
		}
		if (result)
			break;
	}
	return result;
}

void bp1048b2_flash(volatile struct params *params)
{
	uint32_t saved[7];

	saved[0] = FSHC(0x0c);
	saved[1] = FSHC(0x10);
	saved[2] = FSHC(0x14);
	saved[3] = FSHC(0x18);
	saved[4] = FSHC(0x1c);
	saved[5] = FSHC(0x28);
	saved[6] = ARBITER;

	int result = run(params);

	FSHC(0x0c) = saved[0];
	FSHC(0x10) = saved[1];
	FSHC(0x14) = saved[2];
	FSHC(0x18) = saved[3];
	FSHC(0x1c) = saved[4];
	FSHC(0x28) = saved[5];
	ARBITER = saved[6];
	params->result = result;
	__asm__ volatile ("dsb\n\tbreak 0" ::: "memory");
	for (;;)
		;
}

__asm__(".section .entry,\"ax\"\n"
	".global _start\n"
	"_start:\n"
	"setgie.d\n"
	"dsb\n"
	"j bp1048b2_flash\n"
);
