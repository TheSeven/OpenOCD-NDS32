// SPDX-License-Identifier: GPL-2.0-or-later

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif
#include <helper/time_support.h>
#include <transport/transport.h>
#include <jtag/adapter.h>
#include <jtag/interface.h>
#include "nds32.h"
#include "nds32_jtag.h"

static struct target *cores[AICE_MAX_NUM_CORE];
static struct aice_port_s ports[AICE_MAX_NUM_CORE];
static unsigned int core_count;

static int nds32_jtag_transfer_memory(uint32_t coreid, uint32_t address,
		uint32_t count, uint8_t *read_buffer, const uint8_t *write_buffer,
		enum aice_target_endian endian)
{
	bool write = write_buffer != NULL;
	struct jtag_interface *jtag = adapter_driver ? adapter_driver->jtag_ops : NULL;
	if (!jtag || (write ? !jtag->nds32_write_memory : !jtag->nds32_read_memory))
		return ERROR_NOT_IMPLEMENTED;
	if (coreid >= core_count || !cores[coreid]) {
		LOG_ERROR("Invalid NDS32 core index %u", coreid);
		return ERROR_FAIL;
	}
	uint32_t *words = calloc(count, sizeof(*words));
	if (!words) {
		LOG_ERROR("Unable to allocate NDS32 bulk transfer buffer");
		return ERROR_FAIL;
	}
	if (write) {
		for (uint32_t i = 0; i < count; i++) {
			words[i] = endian == AICE_BIG_ENDIAN ?
				be_to_h_u32(write_buffer + 4 * i) : le_to_h_u32(write_buffer + 4 * i);
		}
	}
	uint32_t completed = 0;
	int retval = write ?
		jtag->nds32_write_memory(cores[coreid]->tap, address, count, words, &completed) :
		jtag->nds32_read_memory(cores[coreid]->tap, address, count, words, &completed);
	if (completed > count || (retval == ERROR_OK && completed != count) ||
			(retval == ERROR_NOT_IMPLEMENTED && completed)) {
		LOG_ERROR("Invalid completed count from NDS32 adapter memory transfer");
		free(words);
		return ERROR_FAIL;
	}
	if (!write) {
		for (uint32_t i = 0; i < completed; i++) {
			if (endian == AICE_BIG_ENDIAN)
				h_u32_to_be(read_buffer + 4 * i, words[i]);
			else
				h_u32_to_le(read_buffer + 4 * i, words[i]);
		}
	}
	free(words);
	return retval;
}

int nds32_jtag_read_memory(uint32_t coreid, uint32_t address,
		uint32_t count, uint8_t *buffer, enum aice_target_endian endian)
{
	return nds32_jtag_transfer_memory(coreid, address, count, buffer, NULL, endian);
}

int nds32_jtag_write_memory(uint32_t coreid, uint32_t address,
		uint32_t count, const uint8_t *buffer, enum aice_target_endian endian)
{
	return nds32_jtag_transfer_memory(coreid, address, count, NULL, buffer, endian);
}

int nds32_jtag_edmx_execute(uint32_t coreid,
		const uint8_t *operations, uint8_t operations_size, uint8_t operation_count,
		uint32_t stop_mask, uint8_t *output, uint8_t output_capacity,
		uint8_t *output_size, uint8_t *completed_operations,
		uint8_t *completed_iterations, uint8_t *failed_phase,
		uint8_t *final_ir, uint32_t *condition)
{
	if (coreid >= core_count || !cores[coreid]) {
		LOG_ERROR("Invalid NDS32 core index %u", coreid);
		return ERROR_FAIL;
	}
	struct jtag_interface *jtag = adapter_driver ? adapter_driver->jtag_ops : NULL;
	if (!jtag || !jtag->nds32_edm_execute)
		return ERROR_NOT_IMPLEMENTED;
	return jtag->nds32_edm_execute(cores[coreid]->tap, operations,
		operations_size, operation_count, stop_mask, output, output_capacity,
		output_size, completed_operations, completed_iterations, failed_phase,
		final_ir, condition);
}

int nds32_jtag_edmx_execute_batch(uint32_t coreid,
		struct nds32_edm_request *requests, unsigned int request_count)
{
	if (coreid >= core_count || !cores[coreid]) {
		LOG_ERROR("Invalid NDS32 core index %u", coreid);
		return ERROR_FAIL;
	}
	struct jtag_interface *jtag = adapter_driver ? adapter_driver->jtag_ops : NULL;
	if (!jtag || !jtag->nds32_edm_execute_batch)
		return ERROR_NOT_IMPLEMENTED;
	return jtag->nds32_edm_execute_batch(cores[coreid]->tap,
		requests, request_count);
}

enum nds32_jtag_instruction {
	NDS_JTAG_DIM = 1,
	NDS_JTAG_SR = 2,
	NDS_JTAG_DTR = 3,
	NDS_JTAG_MEM_W = 4,
	NDS_JTAG_MISC = 5,
	NDS_JTAG_EXECUTE = 8,
	NDS_JTAG_MEM_H = 10,
	NDS_JTAG_MEM_B = 11,
};

int nds32_jtag_attach(struct target *target)
{
	if (!transport_is_jtag() || !target->tap || target->tap->priv ||
			core_count == AICE_MAX_NUM_CORE) {
		LOG_ERROR("NDS32 requires an unclaimed JTAG TAP (maximum %u cores)", AICE_MAX_NUM_CORE);
		return ERROR_FAIL;
	}
	unsigned int id = core_count++;
	cores[id] = target;
	ports[id].coreid = id;
	ports[id].port = &nds32_jtag_port;
	target->tap->priv = &ports[id];
	target_to_nds32(target)->syscall_break.unique_id += id;
	return ERROR_OK;
}

void nds32_jtag_detach(struct target *target)
{
	for (unsigned int i = 0; i < core_count; i++) {
		if (cores[i] != target)
			continue;
		if (target_was_examined(target) && nds32_jtag_edm_quit(i) != ERROR_OK)
			LOG_ERROR("Failed to restore NDS32 scratch registers before disconnect");
		target->tap->priv = NULL;
		cores[i] = NULL;
		return;
	}
}

static int select_instruction(uint32_t coreid, uint8_t instruction)
{
	if (coreid >= core_count || !cores[coreid]) {
		LOG_ERROR("Invalid NDS32 core index %u", coreid);
		return ERROR_FAIL;
	}
	struct jtag_tap *tap = cores[coreid]->tap;
	uint8_t value[4] = {0};
	if (tap->ir_length > 32) {
		LOG_ERROR("NDS32 instruction registers wider than 32 bits are unsupported");
		return ERROR_FAIL;
	}
	buf_set_u32(value, 0, tap->ir_length, instruction);
	struct scan_field field = {.num_bits = tap->ir_length, .out_value = value};
	jtag_add_ir_scan(tap, &field, TAP_IDLE);
	return ERROR_OK;
}

static int edm_transfer(uint32_t coreid, uint8_t instruction, unsigned int header_bits,
		uint32_t header, uint32_t *value)
{
	CHECK_RETVAL(select_instruction(coreid, instruction));
	uint8_t out[4], in[4] = {0}, command[4], status[4] = {0};
	h_u32_to_le(out, *value);
	h_u32_to_le(command, header | BIT(header_bits - 1));
	struct scan_field fields[] = {
		{.num_bits = 32, .out_value = out, .in_value = in},
		{.num_bits = header_bits, .out_value = command, .in_value = status},
	};
	int64_t start = timeval_ms();
	for (unsigned int phase = 0; phase < 2; phase++) {
		do {
			jtag_add_dr_scan(cores[coreid]->tap, 2, fields, TAP_IDLE);
			jtag_add_runtest(20, TAP_IDLE);
			CHECK_RETVAL(jtag_execute_queue());
			if (timeval_ms() - start > 5000) {
				LOG_ERROR("NDS32 EDM request timed out (IR %u, header 0x%" PRIx32 ")",
					instruction, header);
				return ERROR_TARGET_TIMEOUT;
			}
			keep_alive();
		} while (!(buf_get_u32(status, 0, header_bits) & BIT(header_bits - 1)));
		h_u32_to_le(command, header);
	}
	*value = le_to_h_u32(in);
	return ERROR_OK;
}

/* One EDMX operation costs one adapter round trip instead of one per scan
 * phase. Returns ERROR_NOT_IMPLEMENTED without side effects if EDMX is
 * unavailable. */
static int edmx_single(uint32_t coreid, uint8_t opcode, uint8_t reg,
		bool has_reg, const uint32_t *write_value, uint32_t *read_value)
{
	uint8_t operation[6], output[4];
	unsigned int size = 0;
	operation[size++] = opcode;
	if (has_reg)
		operation[size++] = reg;
	if (write_value) {
		h_u32_to_le(operation + size, *write_value);
		size += 4;
	}
	uint8_t output_size, completed, iterations, phase, ir;
	uint32_t condition;
	int retval = nds32_jtag_edmx_execute(coreid, operation, size, 1, 0,
		read_value ? output : NULL, read_value ? sizeof(output) : 0,
		&output_size, &completed, &iterations, &phase, &ir, &condition);
	if (retval != ERROR_OK)
		return retval;
	if (completed != 1 || output_size != (read_value ? 4 : 0)) {
		LOG_ERROR("Invalid EDMX register access result");
		return ERROR_FAIL;
	}
	if (read_value)
		*read_value = le_to_h_u32(output);
	return ERROR_OK;
}

int aice_read_misc(uint32_t coreid, uint32_t address, uint32_t *value)
{
	*value = 0;
	int retval = edmx_single(coreid, 0x01, address & 15, true, NULL, value);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_MISC, 6, address & 15, value);
}

int aice_write_misc(uint32_t coreid, uint32_t address, uint32_t value)
{
	int retval = edmx_single(coreid, 0x02, address & 15, true, &value, NULL);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_MISC, 6, (address & 15) | BIT(4), &value);
}

int aice_read_edmsr(uint32_t coreid, uint32_t address, uint32_t *value)
{
	*value = 0;
	int retval = edmx_single(coreid, 0x03, address & 127, true, NULL, value);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_SR, 9, address & 127, value);
}

int aice_write_edmsr(uint32_t coreid, uint32_t address, uint32_t value)
{
	int retval = edmx_single(coreid, 0x04, address & 127, true, &value, NULL);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_SR, 9, (address & 127) | BIT(7), &value);
}

int aice_read_dtr(uint32_t coreid, uint32_t *value)
{
	*value = 0;
	int retval = edmx_single(coreid, 0x05, 0, false, NULL, value);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_DTR, 2, 0, value);
}

int aice_write_dtr(uint32_t coreid, uint32_t value)
{
	int retval = edmx_single(coreid, 0x06, 0, false, &value, NULL);
	if (retval != ERROR_NOT_IMPLEMENTED)
		return retval;
	return edm_transfer(coreid, NDS_JTAG_DTR, 2, 1, &value);
}

int aice_write_dim(uint32_t coreid, uint32_t *words, uint8_t count)
{
	if (count != 4) {
		LOG_ERROR("NDS32 DIM transfers require four instructions");
		return ERROR_FAIL;
	}
	CHECK_RETVAL(select_instruction(coreid, NDS_JTAG_DIM));
	int64_t start = timeval_ms();
	for (unsigned int i = 0; i <= count; i++) {
		uint8_t bytes[4];
		h_u32_to_be(bytes, words[MIN(i, count - 1)]);
		uint8_t command = i < count ? 3 : 1, status = 0;
		struct scan_field fields[] = {
			{.num_bits = 32, .out_value = bytes},
			{.num_bits = 2, .out_value = &command, .in_value = &status},
		};
		do {
			jtag_add_dr_scan(cores[coreid]->tap, 2, fields, TAP_IDLE);
			jtag_add_runtest(20, TAP_IDLE);
			CHECK_RETVAL(jtag_execute_queue());
			if (timeval_ms() - start > 5000) {
				LOG_ERROR("NDS32 DIM write timed out");
				return ERROR_TARGET_TIMEOUT;
			}
			keep_alive();
		} while (i && !(status & 2));
	}
	return ERROR_OK;
}

int aice_do_execute(uint32_t coreid)
{
	CHECK_RETVAL(select_instruction(coreid, NDS_JTAG_EXECUTE));
	uint8_t value = 0;
	struct scan_field field = {.num_bits = 1, .out_value = &value};
	jtag_add_dr_scan(cores[coreid]->tap, 1, &field, TAP_IDLE);
	jtag_add_runtest(20, TAP_IDLE);
	return jtag_execute_queue();
}

static int memory_transfer(uint32_t coreid, uint32_t address, unsigned int size,
		bool write, uint32_t *value)
{
	unsigned int bits = size == 4 ? 32 : size == 2 ? 17 : 10;
	uint32_t header;
	uint32_t data = *value;
	if (size == 4) {
		header = address >> 2;
	} else if (size == 2) {
		header = address >> 17;
		data = ((address >> 1) << 16) | (data & 0xffff);
	} else {
		header = address >> 24;
		data = (address << 8) | (data & 0xff);
	}
	if (write)
		header |= BIT(bits - 2);
	CHECK_RETVAL(edm_transfer(coreid, size == 4 ? NDS_JTAG_MEM_W :
			size == 2 ? NDS_JTAG_MEM_H : NDS_JTAG_MEM_B,
			bits, header, &data));
	if (!write)
		*value = size == 4 ? data : data & (size == 2 ? 0xffff : 0xff);
	return ERROR_OK;
}

int aice_read_mem_b(uint32_t coreid, uint32_t address, uint32_t *value)
{
	*value = 0;
	return memory_transfer(coreid, address, 1, false, value);
}

int aice_read_mem_h(uint32_t coreid, uint32_t address, uint32_t *value)
{
	*value = 0;
	return memory_transfer(coreid, address, 2, false, value);
}

int aice_read_mem(uint32_t coreid, uint32_t address, uint32_t *value)
{
	*value = 0;
	return memory_transfer(coreid, address, 4, false, value);
}

int aice_write_mem_b(uint32_t coreid, uint32_t address, uint32_t value)
{
	return memory_transfer(coreid, address, 1, true, &value);
}

int aice_write_mem_h(uint32_t coreid, uint32_t address, uint32_t value)
{
	return memory_transfer(coreid, address, 2, true, &value);
}

int aice_write_mem(uint32_t coreid, uint32_t address, uint32_t value)
{
	return memory_transfer(coreid, address, 4, true, &value);
}

int nds32_jtag_identify(uint32_t coreid)
{
	CHECK_RETVAL(select_instruction(coreid, 9));
	uint8_t value[4] = {0};
	struct scan_field field = {.num_bits = 32, .in_value = value};
	struct jtag_tap *tap = cores[coreid]->tap;
	jtag_add_dr_scan(tap, 1, &field, TAP_IDLE);
	CHECK_RETVAL(jtag_execute_queue());
	uint32_t id = le_to_h_u32(value);
	bool match = tap->expected_ids_cnt == 0;
	for (unsigned int i = 0; i < tap->expected_ids_cnt; i++)
		match |= !tap->expected_ids[i] || tap->expected_ids[i] == id;
	if (!match || !(id & 1) || id == UINT32_MAX) {
		LOG_ERROR("Unexpected NDS32 IDCODE 0x%08" PRIx32, id);
		return ERROR_FAIL;
	}
	tap->idcode = id;
	tap->has_idcode = true;
	LOG_INFO("%s: explicit NDS32 IDCODE 0x%08" PRIx32, target_name(cores[coreid]), id);
	return ERROR_OK;
}
