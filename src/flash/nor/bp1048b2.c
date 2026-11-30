// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Flash driver for the BP1048B2 (Andes NDS32 V3 core) internal SPI NOR
 * flash. The flash is executed in place at address 0 and programmed through
 * the flash controller by an algorithm running from SRAM
 * (contrib/loaders/flash/bp1048b2).
 *
 * Writes compare per-sector hashes first and only transfer, erase and program
 * the 4 KiB sectors whose contents differ; erases skip blank sectors. Verify
 * and erase check also compare hashes computed on the target, which is much
 * faster than reading the flash back through the debug link.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/align.h>
#include <helper/binarybuffer.h>
#include <target/algorithm.h>

#define BP1048B2_SECTOR_SIZE	4096u
#define BP1048B2_DEFAULT_SIZE	0x200000u
#define BP1048B2_MAX_BUFFER	0x10000u
#define BP1048B2_STACK_SIZE	512u

#define BP1048B2_WDT_DISABLE0	0x40020004
#define BP1048B2_WDT_DISABLE1	0x4002000c

/* Must match contrib/loaders/flash/bp1048b2/bp1048b2_flash.c */
enum bp1048b2_operation {
	BP1048B2_OP_INFO = 1,
	BP1048B2_OP_READ = 2,
	BP1048B2_OP_ERASE = 3,
	BP1048B2_OP_PROGRAM = 4,
	BP1048B2_OP_HASH = 5,
	BP1048B2_OP_SECTOR_HASH = 6,
};

enum bp1048b2_param {
	BP1048B2_PARAM_OPERATION,
	BP1048B2_PARAM_OFFSET,
	BP1048B2_PARAM_LENGTH,
	BP1048B2_PARAM_BUFFER,
	BP1048B2_PARAM_RESULT,
	BP1048B2_PARAM_OUT0,
	BP1048B2_PARAM_OUT1,
	BP1048B2_PARAM_COUNT,
};

/* 32-bit FNV-1a over little-endian words, as computed by the algorithm */
static uint32_t bp1048b2_hash(const uint8_t *data, uint32_t length)
{
	uint32_t hash = 0x811c9dc5;

	for (uint32_t i = 0; i < length; i += 4)
		hash = (hash ^ le_to_h_u32(data + i)) * 0x01000193;
	return hash;
}

static const uint8_t bp1048b2_flash_code[] = {
#include "../../../contrib/loaders/flash/bp1048b2/bp1048b2_flash.inc"
};

struct bp1048b2_algorithm {
	struct flash_bank *bank;
	struct working_area *code;		/* code, parameter block and stack */
	struct working_area *buffer;
	target_addr_t params;
};

static const char *bp1048b2_error(int32_t result)
{
	switch (result) {
	case -1:
		return "flash controller timeout";
	case -2:
		return "invalid arguments";
	case -3:
		return "flash write enable failed";
	case -4:
		return "flash controller disabled or busy";
	case -5:
		return "verification failed";
	default:
		return "unknown error";
	}
}

FLASH_BANK_COMMAND_HANDLER(bp1048b2_flash_bank_command)
{
	if (CMD_ARGC < 6)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (!bank->size)
		bank->size = BP1048B2_DEFAULT_SIZE;
	if (bank->size % BP1048B2_SECTOR_SIZE) {
		LOG_ERROR("bp1048b2: flash size must be a multiple of %u bytes", BP1048B2_SECTOR_SIZE);
		return ERROR_FLASH_BANK_INVALID;
	}

	/* writes are sector based and erase as needed */
	bank->write_start_alignment = FLASH_WRITE_ALIGN_SECTOR;
	bank->write_end_alignment = FLASH_WRITE_ALIGN_SECTOR;
	bank->erase_on_write = true;

	return ERROR_OK;
}

/* No target access: GDB probes banks on connect and must not disturb SRAM */
static int bp1048b2_probe(struct flash_bank *bank)
{
	free(bank->sectors);
	bank->num_sectors = bank->size / BP1048B2_SECTOR_SIZE;
	bank->sectors = alloc_block_array(0, BP1048B2_SECTOR_SIZE, bank->num_sectors);
	return bank->sectors ? ERROR_OK : ERROR_FAIL;
}

static int bp1048b2_auto_probe(struct flash_bank *bank)
{
	if (bank->sectors)
		return ERROR_OK;
	return bp1048b2_probe(bank);
}

static void bp1048b2_release(struct bp1048b2_algorithm *algorithm)
{
	struct target *target = algorithm->bank->target;

	if (algorithm->buffer)
		target_free_working_area(target, algorithm->buffer);
	if (algorithm->code)
		target_free_working_area(target, algorithm->code);
	algorithm->buffer = NULL;
	algorithm->code = NULL;
}

static int bp1048b2_prepare(struct flash_bank *bank, struct bp1048b2_algorithm *algorithm)
{
	struct target *target = bank->target;
	const uint32_t code_size = ALIGN_UP(sizeof(bp1048b2_flash_code), 8);
	const uint32_t params_size = BP1048B2_PARAM_COUNT * 4;
	int retval;

	memset(algorithm, 0, sizeof(*algorithm));
	algorithm->bank = bank;

	if (target->state != TARGET_HALTED) {
		LOG_ERROR("Target not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	retval = target_alloc_working_area(target, code_size + params_size + BP1048B2_STACK_SIZE,
			&algorithm->code);
	if (retval != ERROR_OK) {
		LOG_ERROR("bp1048b2: no working area for the flash algorithm");
		return retval;
	}
	algorithm->params = algorithm->code->address + code_size;

	for (uint32_t size = BP1048B2_MAX_BUFFER; size >= BP1048B2_SECTOR_SIZE; size /= 2) {
		if (target_alloc_working_area_try(target, size, &algorithm->buffer) == ERROR_OK)
			break;
	}
	if (!algorithm->buffer) {
		LOG_ERROR("bp1048b2: no working area for the flash buffer");
		bp1048b2_release(algorithm);
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	/* the watchdog keeps running while the core is halted */
	retval = target_write_u32(target, BP1048B2_WDT_DISABLE0, 1);
	if (retval == ERROR_OK)
		retval = target_write_u32(target, BP1048B2_WDT_DISABLE1, 1);
	if (retval == ERROR_OK)
		retval = target_write_buffer(target, algorithm->code->address,
				sizeof(bp1048b2_flash_code), bp1048b2_flash_code);
	if (retval != ERROR_OK)
		bp1048b2_release(algorithm);
	return retval;
}

static int bp1048b2_run(struct bp1048b2_algorithm *algorithm, enum bp1048b2_operation operation,
		uint32_t offset, uint32_t length, uint32_t *out0, uint32_t *out1)
{
	struct target *target = algorithm->bank->target;
	uint32_t params[BP1048B2_PARAM_COUNT] = {
		[BP1048B2_PARAM_OPERATION] = operation,
		[BP1048B2_PARAM_OFFSET] = offset,
		[BP1048B2_PARAM_LENGTH] = length,
		[BP1048B2_PARAM_BUFFER] = algorithm->buffer->address,
	};
	struct mem_param mem_param;
	struct reg_param reg_params[2];
	unsigned int sectors = DIV_ROUND_UP(length, BP1048B2_SECTOR_SIZE);
	unsigned int timeout = 2000;
	int retval;

	switch (operation) {
	case BP1048B2_OP_ERASE:
	case BP1048B2_OP_PROGRAM:
		timeout += sectors * 1000;
		break;
	case BP1048B2_OP_READ:
	case BP1048B2_OP_HASH:
	case BP1048B2_OP_SECTOR_HASH:
		/* about 20 ms per sector */
		timeout += sectors * 50;
		break;
	default:
		break;
	}

	init_mem_param(&mem_param, algorithm->params, sizeof(params), PARAM_IN_OUT);
	target_buffer_set_u32_array(target, mem_param.value, BP1048B2_PARAM_COUNT, params);
	init_reg_param(&reg_params[0], "r0", 32, PARAM_OUT);
	init_reg_param(&reg_params[1], "sp", 32, PARAM_OUT);
	buf_set_u32(reg_params[0].value, 0, 32, algorithm->params);
	buf_set_u32(reg_params[1].value, 0, 32,
			(algorithm->code->address + algorithm->code->size) & ~7u);

	retval = target_run_algorithm(target, 1, &mem_param, 2, reg_params,
			algorithm->code->address, 0, timeout, NULL);
	if (retval == ERROR_OK) {
		target_buffer_get_u32_array(target, mem_param.value, BP1048B2_PARAM_COUNT, params);
		int32_t result = params[BP1048B2_PARAM_RESULT];
		if (result < 0) {
			LOG_ERROR("bp1048b2: operation %d at 0x%08" PRIx32 " failed: %s (%" PRId32 ")",
					operation, offset, bp1048b2_error(result), result);
			if (result == -5)
				LOG_ERROR("bp1048b2: first mismatch at 0x%08" PRIx32,
						params[BP1048B2_PARAM_OUT0]);
			retval = ERROR_FLASH_OPERATION_FAILED;
		}
		if (out0)
			*out0 = params[BP1048B2_PARAM_OUT0];
		if (out1)
			*out1 = params[BP1048B2_PARAM_OUT1];
	}

	destroy_mem_param(&mem_param);
	destroy_reg_param(&reg_params[0]);
	destroy_reg_param(&reg_params[1]);
	return retval;
}

/* Hashes of the sectors in [offset, offset + count * sector size) */
static int bp1048b2_sector_hashes(struct bp1048b2_algorithm *algorithm,
		uint32_t offset, unsigned int count, uint32_t *hashes)
{
	struct target *target = algorithm->bank->target;
	const unsigned int max = algorithm->buffer->size / 4;

	for (unsigned int done = 0; done < count; ) {
		unsigned int n = MIN(count - done, max);
		uint8_t raw[4 * n];
		int retval = bp1048b2_run(algorithm, BP1048B2_OP_SECTOR_HASH,
				offset + done * BP1048B2_SECTOR_SIZE, n * BP1048B2_SECTOR_SIZE, NULL, NULL);
		if (retval == ERROR_OK)
			retval = target_read_buffer(target, algorithm->buffer->address, sizeof(raw), raw);
		if (retval != ERROR_OK)
			return retval;
		target_buffer_get_u32_array(target, raw, n, hashes + done);
		done += n;
	}
	return ERROR_OK;
}

static int bp1048b2_read_with(struct bp1048b2_algorithm *algorithm,
		uint8_t *buffer, uint32_t offset, uint32_t count)
{
	struct target *target = algorithm->bank->target;

	while (count) {
		/* the algorithm reads whole words */
		uint32_t start = offset & ~3u;
		uint32_t length = MIN(ALIGN_UP(offset + count, 4) - start, algorithm->buffer->size);
		uint32_t skip = offset - start;
		uint32_t n = MIN(length - skip, count);
		uint8_t data[length];

		int retval = bp1048b2_run(algorithm, BP1048B2_OP_READ, start, length, NULL, NULL);
		if (retval == ERROR_OK)
			retval = target_read_buffer(target, algorithm->buffer->address, length, data);
		if (retval != ERROR_OK)
			return retval;
		memcpy(buffer, data + skip, n);
		buffer += n;
		offset += n;
		count -= n;
	}
	return ERROR_OK;
}

static int bp1048b2_read(struct flash_bank *bank, uint8_t *buffer, uint32_t offset, uint32_t count)
{
	struct bp1048b2_algorithm algorithm;
	int retval = bp1048b2_prepare(bank, &algorithm);
	if (retval != ERROR_OK)
		return retval;
	retval = bp1048b2_read_with(&algorithm, buffer, offset, count);
	bp1048b2_release(&algorithm);
	return retval;
}

static int bp1048b2_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct bp1048b2_algorithm algorithm;
	int retval = bp1048b2_prepare(bank, &algorithm);
	if (retval != ERROR_OK)
		return retval;

	/* bounded steps keep algorithm timeouts reasonable */
	for (unsigned int sector = first; retval == ERROR_OK && sector <= last; sector += 64) {
		unsigned int n = MIN(last + 1 - sector, 64u);
		retval = bp1048b2_run(&algorithm, BP1048B2_OP_ERASE,
				bank->sectors[sector].offset, n * BP1048B2_SECTOR_SIZE, NULL, NULL);
		for (unsigned int i = 0; retval == ERROR_OK && i < n; i++)
			bank->sectors[sector + i].is_erased = 1;
	}

	bp1048b2_release(&algorithm);
	return retval;
}

static int bp1048b2_write(struct flash_bank *bank, const uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	struct target *target = bank->target;
	struct bp1048b2_algorithm algorithm;
	const uint32_t start = ALIGN_DOWN(offset, BP1048B2_SECTOR_SIZE);
	const uint32_t end = ALIGN_UP(offset + count, BP1048B2_SECTOR_SIZE);
	const unsigned int sectors = (end - start) / BP1048B2_SECTOR_SIZE;
	unsigned int changed = 0;
	uint8_t *data = NULL;
	uint32_t *differs = NULL;
	int retval;

	if (!count)
		return ERROR_OK;
	if (offset + count > bank->size)
		return ERROR_FLASH_DST_OUT_OF_BANK;

	retval = bp1048b2_prepare(bank, &algorithm);
	if (retval != ERROR_OK)
		return retval;

	data = malloc(end - start);
	differs = calloc(sectors, sizeof(*differs));
	if (!data || !differs) {
		retval = ERROR_FAIL;
		goto done;
	}

	/* keep existing data around partial head and tail sectors */
	if (offset != start)
		retval = bp1048b2_read_with(&algorithm, data, start, BP1048B2_SECTOR_SIZE);
	if (retval == ERROR_OK && offset + count != end &&
			(sectors > 1 || offset == start))
		retval = bp1048b2_read_with(&algorithm, data + end - start - BP1048B2_SECTOR_SIZE,
				end - BP1048B2_SECTOR_SIZE, BP1048B2_SECTOR_SIZE);
	if (retval != ERROR_OK)
		goto done;
	memcpy(data + offset - start, buffer, count);

	retval = bp1048b2_sector_hashes(&algorithm, start, sectors, differs);
	if (retval != ERROR_OK)
		goto done;

	for (unsigned int i = 0; i < sectors; i++) {
		differs[i] = differs[i] !=
			bp1048b2_hash(data + i * BP1048B2_SECTOR_SIZE, BP1048B2_SECTOR_SIZE);
		changed += differs[i];
	}

	for (unsigned int i = 0; i < sectors; ) {
		if (!differs[i]) {
			i++;
			continue;
		}

		/* runs of changed sectors that fit into the buffer */
		unsigned int n = 1;
		while (i + n < sectors && differs[i + n] &&
				(n + 1) * BP1048B2_SECTOR_SIZE <= algorithm.buffer->size)
			n++;

		uint32_t length = n * BP1048B2_SECTOR_SIZE;
		retval = target_write_buffer(target, algorithm.buffer->address, length,
				data + i * BP1048B2_SECTOR_SIZE);
		if (retval == ERROR_OK)
			retval = bp1048b2_run(&algorithm, BP1048B2_OP_PROGRAM,
					start + i * BP1048B2_SECTOR_SIZE, length, NULL, NULL);
		if (retval != ERROR_OK)
			goto done;
		i += n;
	}

	LOG_INFO("bp1048b2: programmed %u of %u sectors, %u already up to date",
			changed, sectors, sectors - changed);

done:
	free(differs);
	free(data);
	bp1048b2_release(&algorithm);
	return retval;
}

static int bp1048b2_verify(struct flash_bank *bank, const uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	struct bp1048b2_algorithm algorithm;
	uint32_t flash_hash;

	if ((offset | count) & 3)
		return default_flash_verify(bank, buffer, offset, count);

	int retval = bp1048b2_prepare(bank, &algorithm);
	if (retval != ERROR_OK)
		return retval;
	retval = bp1048b2_run(&algorithm, BP1048B2_OP_HASH, offset, count, &flash_hash, NULL);
	bp1048b2_release(&algorithm);
	if (retval != ERROR_OK)
		return retval;

	uint32_t image_hash = bp1048b2_hash(buffer, count);
	LOG_DEBUG("bp1048b2: hash 0x%08" PRIx32 " (flash) 0x%08" PRIx32 " (image)",
			flash_hash, image_hash);
	if (flash_hash != image_hash) {
		LOG_ERROR("bp1048b2: verify failed in [0x%08" PRIx32 ", 0x%08" PRIx32 ")",
				offset, offset + count);
		return ERROR_FAIL;
	}
	return ERROR_OK;
}

static int bp1048b2_erase_check(struct flash_bank *bank)
{
	struct bp1048b2_algorithm algorithm;
	uint8_t blank[BP1048B2_SECTOR_SIZE];
	uint32_t *hashes = calloc(bank->num_sectors, sizeof(*hashes));

	if (!hashes)
		return ERROR_FAIL;

	memset(blank, 0xff, sizeof(blank));
	const uint32_t blank_hash = bp1048b2_hash(blank, sizeof(blank));
	int retval = bp1048b2_prepare(bank, &algorithm);
	if (retval == ERROR_OK) {
		retval = bp1048b2_sector_hashes(&algorithm, 0, bank->num_sectors, hashes);
		bp1048b2_release(&algorithm);
	}
	for (unsigned int i = 0; retval == ERROR_OK && i < bank->num_sectors; i++)
		bank->sectors[i].is_erased = hashes[i] == blank_hash;

	free(hashes);
	return retval;
}

static int bp1048b2_info(struct flash_bank *bank, struct command_invocation *cmd)
{
	struct bp1048b2_algorithm algorithm;
	uint32_t jedec_id, status;

	command_print_sameline(cmd, "BP1048B2 internal SPI flash, %" PRIu32 " KiB",
			bank->size / 1024);

	if (bp1048b2_prepare(bank, &algorithm) != ERROR_OK)
		return ERROR_OK;
	int retval = bp1048b2_run(&algorithm, BP1048B2_OP_INFO, 0, 0, &jedec_id, &status);
	bp1048b2_release(&algorithm);
	if (retval == ERROR_OK)
		command_print_sameline(cmd, ", JEDEC ID 0x%06" PRIx32 ", status 0x%02" PRIx32,
				jedec_id, status);
	return ERROR_OK;
}

const struct flash_driver bp1048b2_flash = {
	.name = "bp1048b2",
	.usage = "flash bank <name> bp1048b2 <base> <size> 0 0 <target>",
	.flash_bank_command = bp1048b2_flash_bank_command,
	.erase = bp1048b2_erase,
	.write = bp1048b2_write,
	.read = bp1048b2_read,
	.verify = bp1048b2_verify,
	.probe = bp1048b2_probe,
	.auto_probe = bp1048b2_auto_probe,
	.erase_check = bp1048b2_erase_check,
	.info = bp1048b2_info,
	.free_driver_priv = default_flash_free_driver_priv,
};
