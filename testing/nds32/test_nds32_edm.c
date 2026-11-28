/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "config.h"
#include <assert.h>
#include "target/nds32_edm.c"

int debug_level = LOG_LVL_SILENT;
static unsigned int io_count, interrupts, pending_clears;
static bool fail_read;
static uint32_t dim[4], last_write;
static unsigned int bulk_calls;
static int bulk_result = ERROR_NOT_IMPLEMENTED;
static unsigned int bulk_write_calls;
static int bulk_write_result = ERROR_NOT_IMPLEMENTED;

int nds32_jtag_read_memory(uint32_t coreid, uint32_t address,
		uint32_t count, uint8_t *buffer, enum aice_target_endian endian)
{
	bulk_calls++;
	assert(count == 3 && address == 0xf0000000);
	if (bulk_result != ERROR_NOT_IMPLEMENTED)
		memcpy(buffer, "\x78\x56\x34\x12", 4);
	return bulk_result;
}

int nds32_jtag_write_memory(uint32_t coreid, uint32_t address,
		uint32_t count, const uint8_t *buffer, enum aice_target_endian endian)
{
	bulk_write_calls++;
	assert(count == 3 && address == 0x20001000);
	assert(!memcmp(buffer, "\x78\x56\x34\x12", 4));
	assert(endian == AICE_BIG_ENDIAN);
	return bulk_write_result;
}

void log_printf_lf(enum log_levels level, const char *file, unsigned int line,
		const char *function, const char *format, ...)
{
}

void keep_alive(void)
{
}

int64_t timeval_ms(void)
{
	static int64_t now;
	return ++now;
}

int aice_read_misc(uint32_t coreid, uint32_t address, uint32_t *value)
{
	io_count++;
	*value = NDS_DBGER_DEX | NDS_DBGER_DPED;
	return ERROR_OK;
}

int aice_write_misc(uint32_t coreid, uint32_t address, uint32_t value)
{
	io_count++;
	if (address == NDS_EDM_MISC_EDM_CMDR) {
		if (value == 0)
			interrupts++;
		else if (value == 3)
			pending_clears++;
	}
	return ERROR_OK;
}

int aice_read_edmsr(uint32_t coreid, uint32_t address, uint32_t *value)
{
	io_count++;
	*value = address == NDS_EDM_SR_EDMSW ? NDS_EDMSW_WDV | NDS_EDMSW_RDV : 0;
	return ERROR_OK;
}

int aice_write_edmsr(uint32_t coreid, uint32_t address, uint32_t value)
{
	io_count++;
	return ERROR_OK;
}

int aice_read_dtr(uint32_t coreid, uint32_t *value)
{
	io_count++;
	if (fail_read)
		return ERROR_FAIL;
	*value = dim[0] == MTSR_DTR(R0) ? 0x12345678 : 0x87654321;
	return ERROR_OK;
}

int aice_write_dtr(uint32_t coreid, uint32_t value)
{
	io_count++;
	return ERROR_OK;
}

int aice_write_dim(uint32_t coreid, uint32_t *words, uint8_t count)
{
	assert(count == 4);
	memcpy(dim, words, sizeof(dim));
	io_count++;
	return ERROR_OK;
}

int aice_do_execute(uint32_t coreid)
{
	io_count++;
	return ERROR_OK;
}

int aice_read_mem(uint32_t coreid, uint32_t address, uint32_t *value)
{
	io_count++;
	if (fail_read)
		return ERROR_FAIL;
	*value = 0x11223344;
	return ERROR_OK;
}

int aice_read_mem_h(uint32_t coreid, uint32_t address, uint32_t *value)
{
	return aice_read_mem(coreid, address, value);
}

int aice_read_mem_b(uint32_t coreid, uint32_t address, uint32_t *value)
{
	return aice_read_mem(coreid, address, value);
}

int aice_write_mem(uint32_t coreid, uint32_t address, uint32_t value)
{
	io_count++;
	last_write = value;
	return ERROR_OK;
}

int aice_write_mem_h(uint32_t coreid, uint32_t address, uint32_t value)
{
	return aice_write_mem(coreid, address, value);
}

int aice_write_mem_b(uint32_t coreid, uint32_t address, uint32_t value)
{
	return aice_write_mem(coreid, address, value);
}

static void check_attach(void)
{
	core_info[0].core_state = AICE_TARGET_UNKNOWN;
	assert(nds32_edm_halt(0) == ERROR_OK);
	assert(interrupts == 0);
	assert(core_info[0].r0_backup == 0x12345678);
	assert(core_info[0].r1_backup == 0x87654321);
	unsigned int previous_io = io_count;
	assert(nds32_edm_halt(0) == ERROR_OK);
	assert(io_count == previous_io);
}

static void check_memory(void)
{
	uint8_t buffer[4];
	core_info[0].access_channel = NDS_MEMORY_ACC_BUS;
	core_info[1].access_channel = NDS_MEMORY_ACC_BUS;
	assert(nds32_edm_set_data_endian(0, AICE_LITTLE_ENDIAN) == ERROR_OK);
	assert(nds32_edm_set_data_endian(1, AICE_BIG_ENDIAN) == ERROR_OK);
	assert(nds32_edm_read_memory_unit(0, 0x20000000, 4, 1, buffer) == ERROR_OK);
	assert(memcmp(buffer, "\x44\x33\x22\x11", 4) == 0);
	assert(nds32_edm_read_memory_unit(1, 0x20000000, 4, 1, buffer) == ERROR_OK);
	assert(memcmp(buffer, "\x11\x22\x33\x44", 4) == 0);
	assert(nds32_edm_write_memory_unit(0, 0x20000000, 4, 1, buffer) == ERROR_OK);
	assert(last_write == 0x44332211);
	assert(nds32_edm_write_memory_unit(1, 0x20000000, 4, 1, buffer) == ERROR_OK);
	assert(last_write == 0x11223344);
	unsigned int previous_io = io_count;
	assert(nds32_edm_read_memory_unit(0, 0, 8, 1, buffer) != ERROR_OK);
	assert(nds32_edm_write_memory_unit(0, 0xfffffffc, 4, 2, buffer) != ERROR_OK);
	assert(nds32_edm_read_memory_unit(0, 1, 2, 1, buffer) != ERROR_OK);
	assert(nds32_edm_read_bulk(0, 0, 5, buffer) != ERROR_OK);
	assert(nds32_edm_write_bulk(0, 0, 5, buffer) != ERROR_OK);
	assert(io_count == previous_io);
}

static void check_resume(void)
{
	check_attach();
	core_info[0].edm_version = 0x1012;
	assert(nds32_edm_run(0) == ERROR_OK);
	assert(pending_clears == 1);
	core_info[0].edm_version = 0x1010;
	assert(nds32_edm_run(0) == ERROR_OK);
	assert(pending_clears == 1);
}

static void check_bulk(void)
{
	uint8_t buffer[12] = {0};
	core_info[0].access_channel = NDS_MEMORY_ACC_BUS;
	assert(nds32_edm_read_bulk(0, 0xf0000000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_calls == 1 && io_count == 3);
	unsigned int previous_io = io_count;
	bulk_result = ERROR_TARGET_TIMEOUT;
	memset(buffer, 0, sizeof(buffer));
	assert(nds32_edm_read_bulk(0, 0xf0000000, sizeof(buffer), buffer) == ERROR_TARGET_TIMEOUT);
	assert(bulk_calls == 2 && io_count == previous_io);
	assert(!memcmp(buffer, "\x78\x56\x34\x12\x00\x00\x00\x00", 8));
	bulk_result = ERROR_OK;
	assert(nds32_edm_read_bulk(0, 0xf0000000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_calls == 3 && io_count == previous_io);
	core_info[0].access_channel = NDS_MEMORY_ACC_CPU;
	assert(nds32_edm_read_bulk(0, 0xf0000000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_calls == 3 && io_count > previous_io);
}

static void check_failures(void)
{
	fail_read = true;
	core_info[0].access_channel = NDS_MEMORY_ACC_BUS;
	uint8_t buffer[4] = {0xaa, 0xaa, 0xaa, 0xaa};
	assert(nds32_edm_read_memory_unit(0, 0, 4, 1, buffer) != ERROR_OK);
	assert(memcmp(buffer, "\xaa\xaa\xaa\xaa", 4) == 0);
	assert(check_suppressed_exception(0, NDS_DBGER_ALL_SUPRS_EX) != ERROR_OK);
	assert(!core_info[0].handling_suppressed_exception);
	fail_read = false;
	assert(check_suppressed_exception(0, NDS_DBGER_ALL_SUPRS_EX) != ERROR_OK);
	assert(!core_info[0].handling_suppressed_exception);
	assert(check_privilege(0, NDS_DBGER_ILL_SEC_ACC) != ERROR_OK);
}

static void check_bulk_writes(void)
{
	const uint8_t buffer[12] = {0x78, 0x56, 0x34, 0x12};
	core_info[0].access_channel = NDS_MEMORY_ACC_BUS;
	core_info[0].data_endian = AICE_BIG_ENDIAN;
	assert(nds32_edm_write_bulk(0, 0x20001000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_write_calls == 1 && io_count == 3 && last_write == 0);
	unsigned int previous_io = io_count;
	bulk_write_result = ERROR_TARGET_TIMEOUT;
	assert(nds32_edm_write_bulk(0, 0x20001000, sizeof(buffer), buffer) == ERROR_TARGET_TIMEOUT);
	assert(bulk_write_calls == 2 && io_count == previous_io);
	bulk_write_result = ERROR_OK;
	assert(nds32_edm_write_bulk(0, 0x20001000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_write_calls == 3 && io_count == previous_io);
	core_info[0].access_channel = NDS_MEMORY_ACC_CPU;
	assert(nds32_edm_write_bulk(0, 0x20001000, sizeof(buffer), buffer) == ERROR_OK);
	assert(bulk_write_calls == 3 && io_count > previous_io);
	previous_io = io_count;
	assert(nds32_edm_write_bulk(0, 0x20001001, sizeof(buffer), buffer) != ERROR_OK);
	assert(nds32_edm_write_bulk(0, 0x20001000, 5, buffer) != ERROR_OK);
	assert(io_count == previous_io && bulk_write_calls == 3);
}

int main(int argc, char **argv)
{
	assert(argc == 2);
	nds32_reg_init();
	if (!strcmp(argv[1], "attach"))
		check_attach();
	else if (!strcmp(argv[1], "memory"))
		check_memory();
	else if (!strcmp(argv[1], "bulk"))
		check_bulk();
	else if (!strcmp(argv[1], "bulk-writes"))
		check_bulk_writes();
	else if (!strcmp(argv[1], "failures"))
		check_failures();
	else if (!strcmp(argv[1], "resume"))
		check_resume();
	else
		return 1;
	return 0;
}
