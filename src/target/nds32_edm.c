// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2013 by Andes Technology                                *
 *   Hsiangkai Wang <hkwang@andestech.com>                                 *
 ***************************************************************************/


#ifdef HAVE_CONFIG_H
#include "config.h"
#endif
#include <helper/time_support.h>
#include "nds32.h"
#include "nds32_aice.h"
#include "nds32_insn.h"
#include "nds32_jtag.h"


struct cache_info {
	uint32_t set;
	uint32_t way;
	uint32_t line_size;

	uint32_t log2_set;
	uint32_t log2_line_size;
};

struct aice_nds32_info {
	uint32_t edm_version;
	uint32_t r0_backup;
	uint32_t r1_backup;
	uint32_t host_dtr_backup;
	uint32_t target_dtr_backup;
	uint32_t edmsw_backup;
	uint32_t edm_ctl_backup;
	bool host_dtr_valid;
	bool target_dtr_valid;
	bool step_pending;
	bool handling_suppressed_exception;
	enum aice_target_endian data_endian;
	enum nds_memory_access access_channel;
	enum nds_memory_select memory_select;
	enum aice_target_state_s core_state;
	bool cache_init;
	struct cache_info icache;
	struct cache_info dcache;
};

static struct aice_nds32_info core_info[AICE_MAX_NUM_CORE];
static int aice_read_reg(uint32_t coreid, uint32_t num, uint32_t *val);
static int aice_write_reg(uint32_t coreid, uint32_t num, uint32_t val);
static int aice_check_dbger(uint32_t coreid, uint32_t expect_status);
static int nds32_edm_state(uint32_t coreid, enum aice_target_state_s *state);
static int nds32_edm_set_single_step(uint32_t coreid, bool enable);
typedef int (*read_mem_func_t)(uint32_t, uint32_t, uint32_t *);
typedef int (*write_mem_func_t)(uint32_t, uint32_t, uint32_t);


static int check_suppressed_exception(uint32_t coreid, uint32_t dbger_value)
{
	uint32_t ir4_value = 0;
	uint32_t ir6_value = 0;
	bool *handling_suppressed_exception = &core_info[coreid].handling_suppressed_exception;
	int result = ERROR_OK;

	if (*handling_suppressed_exception)
		return ERROR_OK;

	if ((dbger_value & NDS_DBGER_ALL_SUPRS_EX) == NDS_DBGER_ALL_SUPRS_EX) {
		LOG_ERROR("<-- TARGET WARNING! Exception is detected and suppressed. -->");
		*handling_suppressed_exception = true;

		result = aice_read_reg(coreid, IR4, &ir4_value);
		if (result != ERROR_OK)
			goto done;
		/* Clear IR6.SUPRS_EXC, IR6.IMP_EXC */
		result = aice_read_reg(coreid, IR6, &ir6_value);
		if (result != ERROR_OK)
			goto done;
		/*
		 * For MCU version(MSC_CFG.MCU == 1) like V3m
		 *  | SWID[30:16] | Reserved[15:10] | SUPRS_EXC[9]  | IMP_EXC[8]
		 *  |VECTOR[7:5] | INST[4] | Exc Type[3:0] |
		 *
		 * For non-MCU version(MSC_CFG.MCU == 0) like V3
		 *  | SWID[30:16] | Reserved[15:14] | SUPRS_EXC[13] | IMP_EXC[12]
		 *  | VECTOR[11:5] | INST[4] | Exc Type[3:0] |
		 */
		LOG_INFO("EVA: 0x%08" PRIx32, ir4_value);
		LOG_INFO("ITYPE: 0x%08" PRIx32, ir6_value);

		ir6_value = ir6_value & (~0x300); /* for MCU */
		ir6_value = ir6_value & (~0x3000); /* for non-MCU */
		result = aice_write_reg(coreid, IR6, ir6_value);
		if (result == ERROR_OK)
			result = ERROR_TARGET_FAILURE;
	}

done:
	*handling_suppressed_exception = false;
	return result;
}

static int check_privilege(uint32_t coreid, uint32_t dbger_value)
{
	if ((dbger_value & NDS_DBGER_ILL_SEC_ACC) == NDS_DBGER_ILL_SEC_ACC) {
		LOG_ERROR("<-- TARGET ERROR! Insufficient security privilege "
				"to execute the debug operations. -->");

		/* Clear DBGER.ILL_SEC_ACC */
		if (aice_write_misc(coreid, NDS_EDM_MISC_DBGER,
					NDS_DBGER_ILL_SEC_ACC) != ERROR_OK)
			return ERROR_FAIL;
		return ERROR_TARGET_FAILURE;
	}

	return ERROR_OK;
}

static void nds32_edm_edmx_append_exec(uint8_t *operations, unsigned int *offset,
		uint8_t flags, uint8_t repeat, const uint32_t *instructions,
		const uint32_t *dtr_values)
{
	operations[(*offset)++] = 0x10;
	operations[(*offset)++] = flags;
	operations[(*offset)++] = repeat;
	for (unsigned int i = 0; i < 4; i++) {
		h_u32_to_le(operations + *offset, instructions[i]);
		*offset += 4;
	}
	if (flags & 1) {
		for (unsigned int i = 0; i < repeat; i++) {
			h_u32_to_le(operations + *offset, dtr_values[i]);
			*offset += 4;
		}
	}
}

/* While a suppressed exception is being handled, its DBGER bit stays set. */
static uint32_t nds32_edm_stop_mask(uint32_t coreid)
{
	if (core_info[coreid].handling_suppressed_exception)
		return NDS_DBGER_ILL_SEC_ACC;
	return NDS_DBGER_ALL_SUPRS_EX | NDS_DBGER_ILL_SEC_ACC;
}

static int nds32_edm_edmx_execute(uint32_t coreid, const uint8_t *operations,
		uint8_t operations_size, uint8_t operation_count, uint8_t *output,
		uint8_t output_capacity, uint8_t *output_size, uint8_t *completed_operations,
		uint8_t *completed_iterations, uint8_t *failed_phase, uint8_t *final_ir,
		uint32_t *condition)
{
	return nds32_jtag_edmx_execute(coreid, operations, operations_size,
		operation_count, nds32_edm_stop_mask(coreid),
		output, output_capacity, output_size, completed_operations,
		completed_iterations, failed_phase, final_ir, condition);
}

static int nds32_edm_handle_edmx_stop(uint32_t coreid, uint32_t dbger_value)
{
	CHECK_RETVAL(check_suppressed_exception(coreid, dbger_value));
	CHECK_RETVAL(check_privilege(coreid, dbger_value));
	return ERROR_TARGET_FAILURE;
}

static void nds32_edm_read_reg_instructions(uint32_t num, uint32_t instructions[4])
{
	if (nds32_reg_type(num) == NDS32_REG_TYPE_GPR) {
		instructions[0] = MTSR_DTR(num);
		instructions[1] = DSB;
		instructions[2] = NOP;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_SPR) {
		instructions[0] = MFUSR_G0(0, nds32_reg_sr_index(num));
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_AUMR) {
		if ((num >= CB_CTL) && (num <= CBE3))
			instructions[0] = AMFAR2(0, nds32_reg_sr_index(num));
		else
			instructions[0] = AMFAR(0, nds32_reg_sr_index(num));
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_FPU) {
		if (num == FPCSR) {
			instructions[0] = FMFCSR;
		} else if (num == FPCFG) {
			instructions[0] = FMFCFG;
		} else if (num >= FS0 && num <= FS31) {
			instructions[0] = FMFSR(0, nds32_reg_sr_index(num));
		} else if (num >= FD0 && num <= FD31) {
			instructions[0] = FMFDR(0, nds32_reg_sr_index(num));
		}
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	} else {
		instructions[0] = MFSR(0, nds32_reg_sr_index(num));
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	}
}

static int aice_execute_dim(uint32_t coreid, uint32_t *insts, uint8_t n_inst)
{
	if (n_inst == 4) {
		uint8_t operations[19];
		unsigned int offset = 0;
		nds32_edm_edmx_append_exec(operations, &offset, 0, 1, insts, NULL);
		uint8_t output_size, completed_operations, completed_iterations;
		uint8_t failed_phase, final_ir;
		uint32_t condition;
		int result = nds32_edm_edmx_execute(coreid, operations, offset, 1,
			NULL, 0, &output_size, &completed_operations, &completed_iterations,
			&failed_phase, &final_ir, &condition);
		if (result != ERROR_NOT_IMPLEMENTED) {
			if (result == ERROR_TARGET_FAILURE)
				return nds32_edm_handle_edmx_stop(coreid, condition);
			if (result != ERROR_OK)
				LOG_ERROR("<-- TARGET ERROR! EDMX DIM execution failed at phase %u. -->",
					failed_phase);
			return result;
		}
	}

	/** fill DIM */
	if (aice_write_dim(coreid, insts, n_inst) != ERROR_OK)
		return ERROR_FAIL;

	/** clear DBGER.DPED */
	if (aice_write_misc(coreid, NDS_EDM_MISC_DBGER, NDS_DBGER_DPED) != ERROR_OK)
		return ERROR_FAIL;

	/** execute DIM */
	if (aice_do_execute(coreid) != ERROR_OK)
		return ERROR_FAIL;

	/** read DBGER.DPED */
	if (aice_check_dbger(coreid, NDS_DBGER_DPED) != ERROR_OK) {
		LOG_ERROR("<-- TARGET ERROR! Debug operations do not finish properly: "
				"0x%08" PRIx32 "0x%08" PRIx32 "0x%08" PRIx32 "0x%08" PRIx32 ". -->",
				insts[0],
				insts[1],
				insts[2],
				insts[3]);
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

#define NDS32_EDMX_PAYLOAD 52 /* 64-byte packet minus the 12-byte header */
#define NDS32_EDMX_MAX_OPERATIONS 16
#define NDS32_EDMX_MAX_REQUESTS 16

/* Operations packed greedily into consecutive requests of one EDMX batch.
 * The probe's stop latch rejects every request after a failed one. */
struct nds32_edm_seq {
	struct nds32_edm_request requests[NDS32_EDMX_MAX_REQUESTS];
	uint8_t operations[NDS32_EDMX_MAX_REQUESTS][NDS32_EDMX_PAYLOAD];
	uint8_t outputs[NDS32_EDMX_MAX_REQUESTS][NDS32_EDMX_PAYLOAD];
	unsigned int count;
	uint32_t stop_mask;
};

struct nds32_edm_seq_ref {
	unsigned int request;
	unsigned int output;
};

static void nds32_edm_seq_init(uint32_t coreid, struct nds32_edm_seq *seq)
{
	seq->count = 0;
	seq->stop_mask = nds32_edm_stop_mask(coreid);
}

static uint8_t *nds32_edm_seq_op(struct nds32_edm_seq *seq, unsigned int size,
		unsigned int output_size, struct nds32_edm_seq_ref *ref)
{
	struct nds32_edm_request *request = seq->count ?
		&seq->requests[seq->count - 1] : NULL;
	if (!request || request->operations_size + size > NDS32_EDMX_PAYLOAD ||
			request->output_capacity + output_size > NDS32_EDMX_PAYLOAD ||
			request->operation_count == NDS32_EDMX_MAX_OPERATIONS) {
		assert(seq->count < NDS32_EDMX_MAX_REQUESTS);
		request = &seq->requests[seq->count];
		memset(request, 0, sizeof(*request));
		request->operations = seq->operations[seq->count];
		request->output = seq->outputs[seq->count];
		request->stop_mask = seq->stop_mask;
		seq->count++;
	}
	uint8_t *operation = seq->operations[seq->count - 1] + request->operations_size;
	if (ref) {
		ref->request = seq->count - 1;
		ref->output = request->output_capacity;
	}
	request->operations_size += size;
	request->output_capacity += output_size;
	request->operation_count++;
	return operation;
}

static void nds32_edm_seq_exec(struct nds32_edm_seq *seq, uint8_t flags,
		const uint32_t instructions[4], uint32_t dtr_value,
		struct nds32_edm_seq_ref *ref)
{
	uint8_t *operation = nds32_edm_seq_op(seq, (flags & 1) ? 23 : 19,
		(flags & 2) ? 4 : 0, ref);
	unsigned int offset = 0;
	nds32_edm_edmx_append_exec(operation, &offset, flags, 1, instructions,
		&dtr_value);
}

/* One EXEC iterated once per DTR value; up to 8 values fit one request */
static void nds32_edm_seq_exec_each(struct nds32_edm_seq *seq,
		const uint32_t instructions[4], const uint32_t *dtr_values, uint8_t repeat)
{
	assert(repeat >= 1 && repeat <= 8);
	uint8_t *operation = nds32_edm_seq_op(seq, 19 + 4 * repeat, 0, NULL);
	unsigned int offset = 0;
	nds32_edm_edmx_append_exec(operation, &offset, 1, repeat, instructions,
		dtr_values);
}

static void nds32_edm_seq_write(struct nds32_edm_seq *seq, uint8_t opcode,
		uint8_t reg, uint32_t value)
{
	uint8_t *operation = nds32_edm_seq_op(seq, 6, 0, NULL);
	operation[0] = opcode;
	operation[1] = reg;
	h_u32_to_le(operation + 2, value);
}

static void nds32_edm_seq_read(struct nds32_edm_seq *seq, uint8_t opcode,
		uint8_t reg, struct nds32_edm_seq_ref *ref)
{
	uint8_t *operation = nds32_edm_seq_op(seq, 2, 4, ref);
	operation[0] = opcode;
	operation[1] = reg;
}

static void nds32_edm_seq_check_misc(struct nds32_edm_seq *seq, uint8_t reg,
		uint32_t mask, uint32_t expected)
{
	uint8_t *operation = nds32_edm_seq_op(seq, 11, 0, NULL);
	operation[0] = 0x07;
	operation[1] = 0; /* MISC read, no polling. */
	operation[2] = reg;
	h_u32_to_le(operation + 3, mask);
	h_u32_to_le(operation + 7, expected);
}

static uint32_t nds32_edm_seq_value(const struct nds32_edm_seq *seq,
		const struct nds32_edm_seq_ref *ref)
{
	return le_to_h_u32(seq->outputs[ref->request] + ref->output);
}

/* Returns ERROR_NOT_IMPLEMENTED only before any wire activity. On failure,
 * *failed is the first failed request; later requests did not execute. */
static int nds32_edm_seq_execute(uint32_t coreid, struct nds32_edm_seq *seq,
		unsigned int *failed)
{
	*failed = 0;
	if (!seq->count)
		return ERROR_OK;
	int result = nds32_jtag_edmx_execute_batch(coreid, seq->requests, seq->count);
	if (result != ERROR_OK)
		return result;
	for (unsigned int i = 0; i < seq->count; i++) {
		struct nds32_edm_request *request = &seq->requests[i];
		*failed = i;
		if (request->result != ERROR_OK)
			return request->result;
		if (request->completed_operations != request->operation_count ||
				request->output_size != request->output_capacity) {
			LOG_ERROR("Invalid EDMX result");
			return ERROR_FAIL;
		}
	}
	return ERROR_OK;
}

static bool nds32_edm_write_reg_instructions(uint32_t num, uint32_t instructions[4])
{
	instructions[0] = MFSR_DTR(0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;
	switch (nds32_reg_type(num)) {
	case NDS32_REG_TYPE_GPR:
		instructions[0] = MFSR_DTR(num);
		instructions[1] = DSB;
		instructions[2] = NOP;
		return true;
	case NDS32_REG_TYPE_SPR:
		instructions[1] = MTUSR_G0(0, nds32_reg_sr_index(num));
		return true;
	case NDS32_REG_TYPE_AUMR:
		if ((num >= CB_CTL) && (num <= CBE3))
			instructions[1] = AMTAR2(0, nds32_reg_sr_index(num));
		else
			instructions[1] = AMTAR(0, nds32_reg_sr_index(num));
		return true;
	case NDS32_REG_TYPE_FPU:
		if (num == FPCSR)
			instructions[1] = FMTCSR;
		else if (num >= FS0 && num <= FS31)
			instructions[1] = FMTSR(0, nds32_reg_sr_index(num));
		else if (num >= FD0 && num <= FD31)
			instructions[1] = FMTDR(0, nds32_reg_sr_index(num));
		else
			return false; /* FPCFG is read-only. */
		return true;
	default:
		instructions[1] = MTSR(0, nds32_reg_sr_index(num));
		return true;
	}
}

/* Each register is one EXEC moving the value through DTR, so a 64-byte
 * request carries two registers. Non-GPR accesses clobber the real R0,
 * which is restored from r0_backup before the core runs. */
static int nds32_edm_access_regs_edmx(uint32_t coreid, const uint32_t *nums,
		uint32_t *values, unsigned int count, bool write)
{
	struct nds32_edm_seq seq;
	struct nds32_edm_seq_ref refs[2 * NDS32_EDMX_MAX_REQUESTS];
	unsigned int done = 0;
	while (done < count) {
		unsigned int n = MIN(count - done, ARRAY_SIZE(refs));
		nds32_edm_seq_init(coreid, &seq);
		for (unsigned int i = 0; i < n; i++) {
			uint32_t num = nums[done + i];
			uint32_t instructions[4];
			if (write) {
				if (!nds32_edm_write_reg_instructions(num, instructions)) {
					instructions[0] = instructions[1] = NOP;
					instructions[2] = DSB;
					instructions[3] = BEQ_MINUS_12;
				}
				nds32_edm_seq_exec(&seq, 1, instructions, values[done + i], NULL);
			} else {
				nds32_edm_read_reg_instructions(num, instructions);
				nds32_edm_seq_exec(&seq, 2, instructions, 0, &refs[i]);
			}
		}
		unsigned int failed;
		int result = nds32_edm_seq_execute(coreid, &seq, &failed);
		if (result == ERROR_TARGET_FAILURE)
			return nds32_edm_handle_edmx_stop(coreid, seq.requests[failed].condition);
		if (result != ERROR_OK)
			return result;
		if (!write) {
			for (unsigned int i = 0; i < n; i++)
				values[done + i] = nds32_edm_seq_value(&seq, &refs[i]);
		}
		done += n;
	}
	return ERROR_OK;
}

static int aice_read_reg(uint32_t coreid, uint32_t num, uint32_t *val)
{
	LOG_DEBUG("aice_read_reg, reg_no: 0x%08" PRIx32, num);

	int edmx_result = nds32_edm_access_regs_edmx(coreid, &num, val, 1, false);
	if (edmx_result != ERROR_NOT_IMPLEMENTED)
		return edmx_result;

	uint32_t instructions[4]; /** execute instructions in DIM */
	nds32_edm_read_reg_instructions(num, instructions);
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	uint32_t value_edmsw = 0;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDMSW, &value_edmsw));
	if (value_edmsw & NDS_EDMSW_WDV)
		CHECK_RETVAL(aice_read_dtr(coreid, val));
	else {
		LOG_ERROR("<-- TARGET ERROR! The debug target failed to update "
				"the DTR register. -->");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

static int aice_write_reg(uint32_t coreid, uint32_t num, uint32_t val)
{
	LOG_DEBUG("aice_write_reg, reg_no: 0x%08" PRIx32 ", value: 0x%08" PRIx32, num, val);

	uint32_t instructions[4]; /** execute instructions in DIM */
	if (!nds32_edm_write_reg_instructions(num, instructions))
		return ERROR_OK;

	int edmx_result = nds32_edm_access_regs_edmx(coreid, &num, &val, 1, true);
	if (edmx_result != ERROR_NOT_IMPLEMENTED)
		return edmx_result;

	CHECK_RETVAL(aice_write_dtr(coreid, val));
	uint32_t value_edmsw = 0;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDMSW, &value_edmsw));
	if (0 == (value_edmsw & NDS_EDMSW_RDV)) {
		LOG_ERROR("<-- TARGET ERROR! AICE failed to write to the DTR register. -->");
		return ERROR_FAIL;
	}
	return aice_execute_dim(coreid, instructions, 4);
}

/* While halted, R0/R1 and DR41-DR43 live in host-side backups. */
static uint32_t *nds32_edm_backup_reg(uint32_t coreid, uint32_t num, bool write)
{
	struct aice_nds32_info *info = &core_info[coreid];
	if (num == R0)
		return &info->r0_backup;
	if (num == R1)
		return &info->r1_backup;
	if (num == DR41 && !write)
		return &info->edmsw_backup;
	if (num == DR42)
		return &info->edm_ctl_backup;
	if (num == DR43 && info->target_dtr_valid)
		return &info->target_dtr_backup;
	return NULL;
}

static int nds32_edm_access_regs(uint32_t coreid, const uint32_t *nums,
		uint32_t *values, unsigned int count, bool write)
{
	if (!nums || !values || !count)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	uint32_t *target_nums = malloc(count * sizeof(*target_nums));
	uint32_t *target_values = malloc(count * sizeof(*target_values));
	unsigned int *indices = malloc(count * sizeof(*indices));
	if (!target_nums || !target_values || !indices) {
		free(target_nums);
		free(target_values);
		free(indices);
		LOG_ERROR("Unable to allocate NDS32 register batch");
		return ERROR_FAIL;
	}

	unsigned int target_count = 0;
	for (unsigned int i = 0; i < count; i++) {
		uint32_t *backup = nds32_edm_backup_reg(coreid, nums[i], write);
		if (backup) {
			if (write)
				*backup = values[i];
			else
				values[i] = *backup;
			continue;
		}
		if (write && !nds32_edm_write_reg_instructions(nums[i], (uint32_t[4]){0}))
			continue;
		target_nums[target_count] = nums[i];
		target_values[target_count] = write ? values[i] : 0;
		indices[target_count++] = i;
	}

	int result = ERROR_OK;
	if (target_count)
		result = nds32_edm_access_regs_edmx(coreid, target_nums, target_values,
			target_count, write);
	if (result == ERROR_OK && !write) {
		for (unsigned int i = 0; i < target_count; i++)
			values[indices[i]] = target_values[i];
	}
	free(target_nums);
	free(target_values);
	free(indices);
	return result;
}

static int nds32_edm_read_regs(uint32_t coreid, const uint32_t *nums,
		uint32_t *values, unsigned int count)
{
	return nds32_edm_access_regs(coreid, nums, values, count, false);
}

static int nds32_edm_write_regs(uint32_t coreid, const uint32_t *nums,
		const uint32_t *values, unsigned int count)
{
	return nds32_edm_access_regs(coreid, nums, (uint32_t *)values, count, true);
}

static int nds32_edm_read_reg(uint32_t coreid, uint32_t num, uint32_t *val)
{
	LOG_DEBUG("nds32_edm_read_reg");

	uint32_t *backup = nds32_edm_backup_reg(coreid, num, false);
	if (backup) {
		*val = *backup;
		return ERROR_OK;
	}
	return aice_read_reg(coreid, num, val);
}

static int nds32_edm_write_reg(uint32_t coreid, uint32_t num, uint32_t val)
{
	LOG_DEBUG("nds32_edm_write_reg");

	uint32_t *backup = nds32_edm_backup_reg(coreid, num, true);
	if (backup) {
		*backup = val;
		return ERROR_OK;
	}
	return aice_write_reg(coreid, num, val);
}

static int nds32_edm_read_reg_64(uint32_t coreid, uint32_t num, uint64_t *val)
{
	LOG_DEBUG("nds32_edm_read_reg_64, %s", nds32_reg_simple_name(num));

	uint32_t value;
	uint32_t high_value;

	CHECK_RETVAL(aice_read_reg(coreid, num, &value));

	CHECK_RETVAL(aice_read_reg(coreid, R1, &high_value));

	LOG_DEBUG("low: 0x%08" PRIx32 ", high: 0x%08" PRIx32 "\n", value, high_value);

	if (core_info[coreid].data_endian == AICE_BIG_ENDIAN)
		*val = (((uint64_t)high_value) << 32) | value;
	else
		*val = (((uint64_t)value) << 32) | high_value;

	return ERROR_OK;
}

static int nds32_edm_write_reg_64(uint32_t coreid, uint32_t num, uint64_t val)
{
	uint32_t value;
	uint32_t high_value;

	if (core_info[coreid].data_endian == AICE_BIG_ENDIAN) {
		value = val & 0xFFFFFFFF;
		high_value = (val >> 32) & 0xFFFFFFFF;
	} else {
		high_value = val & 0xFFFFFFFF;
		value = (val >> 32) & 0xFFFFFFFF;
	}

	LOG_DEBUG("nds32_edm_write_reg_64, %s, low: 0x%08" PRIx32 ", high: 0x%08" PRIx32 "\n",
			nds32_reg_simple_name(num), value, high_value);

	CHECK_RETVAL(aice_write_reg(coreid, R1, high_value));
	return aice_write_reg(coreid, num, value);
}

static int aice_edm_init(uint32_t coreid)
{
	CHECK_RETVAL(aice_write_edmsr(coreid, NDS_EDM_SR_DIMBR, 0xFFFF0000));
	CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_DIMIR, 0));

	/* unconditionally try to turn on V3_EDM_MODE */
	uint32_t edm_ctl_value;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDM_CTL, &edm_ctl_value));
	CHECK_RETVAL(aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, edm_ctl_value | 0x00000040));

	/* clear DBGER */
	CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_DBGER,
			NDS_DBGER_DPED | NDS_DBGER_CRST | NDS_DBGER_AT_MAX));

	/* get EDM version */
	uint32_t value_edmcfg;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDM_CFG, &value_edmcfg));
	core_info[coreid].edm_version = (value_edmcfg >> 16) & 0xFFFF;

	return ERROR_OK;
}

static bool is_v2_edm(uint32_t coreid)
{
	if ((core_info[coreid].edm_version & 0x1000) == 0)
		return true;
	else
		return false;
}

static uint32_t nds32_edm_host_edm_ctl(uint32_t edm_ctl_backup,
		bool clear_dex_use_psw)
{
	/* enable DEH_SEL & MAX_STOP & V3_EDM_MODE & DBGI_MASK */
	uint32_t host_edm_ctl = edm_ctl_backup | 0xA000004F;
	if (clear_dex_use_psw)
		/* After entering debug mode, OpenOCD may set
		 * DEX_USE_PSW accidentally through backup value
		 * of target EDM_CTL.
		 * So, clear DEX_USE_PSW by force. */
		host_edm_ctl &= ~(0x40000000);
	return host_edm_ctl;
}

static int aice_init_edm_registers(uint32_t coreid, bool clear_dex_use_psw)
{
	uint32_t host_edm_ctl = nds32_edm_host_edm_ctl(
		core_info[coreid].edm_ctl_backup, clear_dex_use_psw);

	LOG_DEBUG("aice_init_edm_registers - EDM_CTL: 0x%08" PRIx32, host_edm_ctl);

	return aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, host_edm_ctl);
}

static int aice_backup_edm_registers(uint32_t coreid)
{
	int result = aice_read_edmsr(coreid, NDS_EDM_SR_EDM_CTL,
			&core_info[coreid].edm_ctl_backup);

	return result;
}

static int aice_restore_edm_registers(uint32_t coreid)
{
	LOG_DEBUG("aice_restore_edm_registers -");

	/* set DEH_SEL, because target still under EDM control */
	int result = aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL,
			core_info[coreid].edm_ctl_backup | 0x80000000);

	return result;
}

static int aice_backup_tmp_registers(uint32_t coreid)
{
	LOG_DEBUG("backup_tmp_registers -");

	/* backup target DTR first(if the target DTR is valid) */
	uint32_t value_edmsw = 0;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDMSW, &value_edmsw));
	core_info[coreid].edmsw_backup = value_edmsw;
	if (value_edmsw & 0x1) { /* EDMSW.WDV == 1 */
		CHECK_RETVAL(aice_read_dtr(coreid, &core_info[coreid].target_dtr_backup));
		core_info[coreid].target_dtr_valid = true;

		LOG_DEBUG("Backup target DTR: 0x%08" PRIx32, core_info[coreid].target_dtr_backup);
	} else {
		core_info[coreid].target_dtr_valid = false;
	}

	/* Target DTR has been backup, then backup $R0 and $R1 */
	CHECK_RETVAL(aice_read_reg(coreid, R0, &core_info[coreid].r0_backup));
	CHECK_RETVAL(aice_read_reg(coreid, R1, &core_info[coreid].r1_backup));

	/* backup host DTR(if the host DTR is valid) */
	if (value_edmsw & 0x2) { /* EDMSW.RDV == 1*/
		/* read out host DTR and write into target DTR, then use aice_read_edmsr to
		 * read out */
		uint32_t instructions[4] = {
			MFSR_DTR(R0), /* R0 has already been backup */
			DSB,
			MTSR_DTR(R0),
			BEQ_MINUS_12
		};
		CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

		CHECK_RETVAL(aice_read_dtr(coreid, &core_info[coreid].host_dtr_backup));
		core_info[coreid].host_dtr_valid = true;

		LOG_DEBUG("Backup host DTR: 0x%08" PRIx32, core_info[coreid].host_dtr_backup);
	} else {
		core_info[coreid].host_dtr_valid = false;
	}

	LOG_DEBUG("r0: 0x%08" PRIx32 ", r1: 0x%08" PRIx32,
			core_info[coreid].r0_backup, core_info[coreid].r1_backup);

	return ERROR_OK;
}

static int aice_restore_tmp_registers(uint32_t coreid)
{
	LOG_DEBUG("restore_tmp_registers - r0: 0x%08" PRIx32 ", r1: 0x%08" PRIx32,
			core_info[coreid].r0_backup, core_info[coreid].r1_backup);

	if (core_info[coreid].target_dtr_valid) {
		uint32_t instructions[4] = {
			SETHI(R0, core_info[coreid].target_dtr_backup >> 12),
			ORI(R0, R0, core_info[coreid].target_dtr_backup & 0x00000FFF),
			NOP,
			BEQ_MINUS_12
		};
		CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

		instructions[0] = MTSR_DTR(R0);
		instructions[1] = DSB;
		instructions[2] = NOP;
		instructions[3] = BEQ_MINUS_12;
		CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

		LOG_DEBUG("Restore target DTR: 0x%08" PRIx32, core_info[coreid].target_dtr_backup);
	}

	CHECK_RETVAL(aice_write_reg(coreid, R0, core_info[coreid].r0_backup));
	CHECK_RETVAL(aice_write_reg(coreid, R1, core_info[coreid].r1_backup));

	if (core_info[coreid].host_dtr_valid) {
		CHECK_RETVAL(aice_write_dtr(coreid, core_info[coreid].host_dtr_backup));

		LOG_DEBUG("Restore host DTR: 0x%08" PRIx32, core_info[coreid].host_dtr_backup);
	}

	return ERROR_OK;
}

static int nds32_edm_halt(uint32_t coreid)
{
	if (core_info[coreid].core_state == AICE_TARGET_HALTED) {
		LOG_DEBUG("nds32_edm_halt check halted");
		return ERROR_OK;
	}

	LOG_DEBUG("nds32_edm_halt");

	uint32_t dbger;
	CHECK_RETVAL(aice_read_misc(coreid, NDS_EDM_MISC_DBGER, &dbger));
	CHECK_RETVAL(aice_backup_edm_registers(coreid));
	CHECK_RETVAL(aice_init_edm_registers(coreid, dbger & NDS_DBGER_DEX));

	if (!(dbger & NDS_DBGER_DEX)) {
		uint32_t edm_ctl_value;
		CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDM_CTL, &edm_ctl_value));
		CHECK_RETVAL(aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, edm_ctl_value & ~0x3));
		CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_EDM_CMDR, 0));
		if (dbger & NDS_DBGER_AT_MAX)
			CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_DBGER, NDS_DBGER_AT_MAX));
		CHECK_RETVAL(aice_check_dbger(coreid, NDS_DBGER_DEX));
		CHECK_RETVAL(aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, edm_ctl_value));
	}

	/* backup r0 & r1 */
	CHECK_RETVAL(aice_backup_tmp_registers(coreid));
	if (core_info[coreid].step_pending) {
		CHECK_RETVAL(nds32_edm_set_single_step(coreid, false));
		core_info[coreid].step_pending = false;
	}
	core_info[coreid].core_state = AICE_TARGET_HALTED;

	return ERROR_OK;
}

static uint32_t nds32_edm_step_reg(uint32_t coreid)
{
	return is_v2_edm(coreid) ? IR1 : IR0;
}

/* Sets (or clears) PSW.HSS on the target without a host round trip;
 * clobbers R0, which must be restored by a later DIM. */
static void nds32_edm_seq_single_step(uint32_t coreid, struct nds32_edm_seq *seq,
		bool enable)
{
	uint32_t sr = nds32_reg_sr_index(nds32_edm_step_reg(coreid));
	if (enable) {
		/* The DSB of the following R0 restore DIM serializes the MTSR. */
		const uint32_t set[4] = {
			MFSR(R0, sr), ORI(R0, R0, BIT(11)), MTSR(R0, sr), BEQ_MINUS_12
		};
		nds32_edm_seq_exec(seq, 0, set, 0, NULL);
		return;
	}
	const uint32_t modify[4] = {
		MFSR(R0, sr), ORI(R0, R0, BIT(11)), XORI(R0, R0, BIT(11)), BEQ_MINUS_12
	};
	const uint32_t store[4] = {MTSR(R0, sr), DSB, NOP, BEQ_MINUS_12};
	nds32_edm_seq_exec(seq, 0, modify, 0, NULL);
	nds32_edm_seq_exec(seq, 0, store, 0, NULL);
}

static int nds32_edm_set_single_step(uint32_t coreid, bool enable)
{
	uint32_t reg = nds32_edm_step_reg(coreid);
	uint32_t psw;
	CHECK_RETVAL(aice_read_reg(coreid, reg, &psw));
	return aice_write_reg(coreid, reg, enable ? psw | BIT(11) : psw & ~BIT(11));
}

/* The whole resume sequence as one EDMX batch, in the legacy order. */
static int nds32_edm_run_edmx(uint32_t coreid, bool step)
{
	struct aice_nds32_info *info = &core_info[coreid];
	if (info->target_dtr_valid || info->host_dtr_valid)
		return ERROR_NOT_IMPLEMENTED;

	struct nds32_edm_seq seq;
	nds32_edm_seq_init(coreid, &seq);
	nds32_edm_seq_check_misc(&seq, NDS_EDM_MISC_DBGER, NDS_DBGER_DEX, NDS_DBGER_DEX);
	/* EDM 3.11+ can retain a pending DBGI after a host-requested halt. */
	if (info->edm_version >= 0x1011)
		nds32_edm_seq_write(&seq, 0x02, NDS_EDM_MISC_EDM_CMDR, 3);
	if (step)
		nds32_edm_seq_single_step(coreid, &seq, true);
	uint32_t instructions[4];
	nds32_edm_write_reg_instructions(R0, instructions);
	nds32_edm_seq_exec(&seq, 1, instructions, info->r0_backup, NULL);
	nds32_edm_write_reg_instructions(R1, instructions);
	nds32_edm_seq_exec(&seq, 1, instructions, info->r1_backup, NULL);
	/* DEX must stay set until no further DIMs are issued. */
	nds32_edm_seq_write(&seq, 0x02, NDS_EDM_MISC_DBGER, NDS_DBGER_CLEAR_ALL);
	/* Restore EDM_CTL (keeping DEH_SEL) before leaving debug state. */
	nds32_edm_seq_write(&seq, 0x04, NDS_EDM_SR_EDM_CTL,
		info->edm_ctl_backup | 0x80000000);
	const uint32_t iret[4] = {NOP, NOP, NOP, IRET};
	nds32_edm_seq_exec(&seq, 0, iret, 0, NULL);

	LOG_DEBUG("nds32_edm_run: EDMX%s", step ? " step" : "");
	unsigned int failed;
	int result = nds32_edm_seq_execute(coreid, &seq, &failed);
	if (result == ERROR_NOT_IMPLEMENTED)
		return result;
	if (result == ERROR_OK) {
		info->core_state = AICE_TARGET_RUNNING;
		return ERROR_OK;
	}

	const struct nds32_edm_request *request = &seq.requests[failed];
	bool at_iret = failed == seq.count - 1 &&
		request->completed_operations == request->operation_count - 1;
	info->core_state = at_iret ? AICE_TARGET_UNKNOWN : AICE_TARGET_HALTED;
	if (result != ERROR_TARGET_FAILURE)
		return result;
	if (!failed && !request->completed_operations &&
			!(request->condition & NDS_DBGER_DEX)) {
		LOG_WARNING("<-- TARGET WARNING! The debug target exited "
				"the debug mode unexpectedly. -->");
		return ERROR_FAIL;
	}
	return nds32_edm_handle_edmx_stop(coreid, request->condition);
}

static int nds32_edm_resume(uint32_t coreid, bool step)
{
	int edmx_result = nds32_edm_run_edmx(coreid, step);
	if (edmx_result != ERROR_NOT_IMPLEMENTED) {
		core_info[coreid].step_pending = step && edmx_result == ERROR_OK;
		return edmx_result;
	}

	LOG_DEBUG("nds32_edm_run");

	uint32_t dbger_value;
	if (aice_read_misc(coreid,
				NDS_EDM_MISC_DBGER, &dbger_value) != ERROR_OK)
		return ERROR_FAIL;

	if ((dbger_value & NDS_DBGER_DEX) != NDS_DBGER_DEX) {
		LOG_WARNING("<-- TARGET WARNING! The debug target exited "
				"the debug mode unexpectedly. -->");
		return ERROR_FAIL;
	}

	if (step)
		CHECK_RETVAL(nds32_edm_set_single_step(coreid, true));

	/* EDM 3.11+ can retain a pending DBGI after a host-requested halt. */
	if (core_info[coreid].edm_version >= 0x1011)
		CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_EDM_CMDR, 3));

	/* restore r0 & r1 before free run */
	CHECK_RETVAL(aice_restore_tmp_registers(coreid));

	/* clear DBGER */
	CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_DBGER,
			NDS_DBGER_CLEAR_ALL));

	/** restore EDM registers */
	/** OpenOCD should restore EDM_CTL **before** to exit debug state.
	 *  Otherwise, following instruction will read wrong EDM_CTL value.
	 *
	 *  pc -> mfsr $p0, EDM_CTL (single step)
	 *        slli $p0, $p0, 1
	 *        slri $p0, $p0, 31
	 */
	CHECK_RETVAL(aice_restore_edm_registers(coreid));

	/** execute instructions in DIM */
	uint32_t instructions[4] = {
		NOP,
		NOP,
		NOP,
		IRET
	};
	core_info[coreid].core_state = AICE_TARGET_UNKNOWN;
	int result = aice_execute_dim(coreid, instructions, 4);
	if (result == ERROR_OK)
		core_info[coreid].core_state = AICE_TARGET_RUNNING;
	core_info[coreid].step_pending = step && result == ERROR_OK;

	return result;
}

static int nds32_edm_run(uint32_t coreid)
{
	return nds32_edm_resume(coreid, false);
}

static int nds32_edm_read_mem_b_bus(uint32_t coreid, uint32_t address, uint32_t *data)
{
	return aice_read_mem_b(coreid, address, data);
}

static int nds32_edm_read_mem_h_bus(uint32_t coreid, uint32_t address, uint32_t *data)
{
	return aice_read_mem_h(coreid, address, data);
}

static int nds32_edm_read_mem_w_bus(uint32_t coreid, uint32_t address, uint32_t *data)
{
	return aice_read_mem(coreid, address, data);
}

static int nds32_edm_read_mem_b_dim(uint32_t coreid, uint32_t address, uint32_t *data)
{
	uint32_t value;
	uint32_t instructions[4] = {
		LBI_BI(R1, R0),
		MTSR_DTR(R1),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	CHECK_RETVAL(aice_read_dtr(coreid, &value));
	*data = value & 0xFF;

	return ERROR_OK;
}

static int nds32_edm_read_mem_h_dim(uint32_t coreid, uint32_t address, uint32_t *data)
{
	uint32_t value;
	uint32_t instructions[4] = {
		LHI_BI(R1, R0),
		MTSR_DTR(R1),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	CHECK_RETVAL(aice_read_dtr(coreid, &value));
	*data = value & 0xFFFF;

	return ERROR_OK;
}

static int nds32_edm_read_mem_w_dim(uint32_t coreid, uint32_t address, uint32_t *data)
{
	uint32_t instructions[4] = {
		LWI_BI(R1, R0),
		MTSR_DTR(R1),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	CHECK_RETVAL(aice_read_dtr(coreid, data));

	return ERROR_OK;
}

static int nds32_edm_set_address_dim(uint32_t coreid, uint32_t address)
{
	uint32_t instructions[4] = {
		SETHI(R0, address >> 12),
		ORI(R0, R0, address & 0x00000FFF),
		NOP,
		BEQ_MINUS_12
	};

	return aice_execute_dim(coreid, instructions, 4);
}

static uint32_t nds32_edm_get_unit(uint32_t coreid, const uint8_t *buffer,
		uint32_t size)
{
	bool big = core_info[coreid].data_endian == AICE_BIG_ENDIAN;
	switch (size) {
		case 1:
			return *buffer;
		case 2:
			return big ? be_to_h_u16(buffer) : le_to_h_u16(buffer);
		default:
			return big ? be_to_h_u32(buffer) : le_to_h_u32(buffer);
	}
}

static void nds32_edm_set_unit(uint32_t coreid, uint8_t *buffer, uint32_t size,
		uint32_t value)
{
	bool big = core_info[coreid].data_endian == AICE_BIG_ENDIAN;
	switch (size) {
		case 1:
			*buffer = value;
			break;
		case 2:
			if (big)
				h_u16_to_be(buffer, value);
			else
				h_u16_to_le(buffer, value);
			break;
		default:
			if (big)
				h_u32_to_be(buffer, value);
			else
				h_u32_to_le(buffer, value);
			break;
	}
}

/* CPU-mode transfer of aligned 1-, 2- or 4-byte units; each unit keeps its
 * access width on the target bus. */
static int nds32_edm_cpu_units_edmx(uint32_t coreid, uint32_t address,
		uint32_t size, uint32_t count, uint8_t *read_buffer,
		const uint8_t *write_buffer)
{
	bool write = write_buffer != NULL;
	uint32_t completed = 0;
	bool set_address = true;
	while (completed < count) {
		uint32_t remaining = count - completed;
		uint8_t repeat = MIN(remaining, write ? (set_address ? 3 : 8) : 13);
		uint8_t operations[63], output[52];
		unsigned int offset = 0;
		uint8_t operation_count = 0;
		if (set_address) {
			uint32_t address_instructions[4] = {
				SETHI(R0, address >> 12),
				ORI(R0, R0, address & 0x00000FFF),
				NOP,
				BEQ_MINUS_12
			};
			nds32_edm_edmx_append_exec(operations, &offset, 0, 1,
				address_instructions, NULL);
			operation_count++;
		}

		uint32_t load = size == 1 ? LBI_BI(R1, R0) :
			size == 2 ? LHI_BI(R1, R0) : LWI_BI(R1, R0);
		uint32_t store = size == 1 ? SBI_BI(R1, R0) :
			size == 2 ? SHI_BI(R1, R0) : SWI_BI(R1, R0);
		uint32_t access_instructions[4] = {
			write ? MFSR_DTR(R1) : load,
			write ? store : MTSR_DTR(R1),
			DSB,
			BEQ_MINUS_12
		};
		uint32_t write_words[13];
		if (write) {
			for (uint8_t i = 0; i < repeat; i++)
				write_words[i] = nds32_edm_get_unit(coreid,
					write_buffer + size * (completed + i), size);
		}
		nds32_edm_edmx_append_exec(operations, &offset, write ? 1 : 2,
			repeat, access_instructions, write ? write_words : NULL);
		operation_count++;

		uint8_t output_size, completed_operations, completed_iterations;
		uint8_t failed_phase, final_ir;
		uint32_t condition;
		int result = nds32_edm_edmx_execute(coreid, operations, offset,
			operation_count, write ? NULL : output,
			write ? 0 : 4 * repeat, &output_size, &completed_operations,
			&completed_iterations, &failed_phase, &final_ir, &condition);
		if (result == ERROR_NOT_IMPLEMENTED)
			return completed ? ERROR_JTAG_DEVICE_ERROR : ERROR_NOT_IMPLEMENTED;

		uint32_t transferred;
		if (write) {
			if (completed_operations >= operation_count)
				transferred = repeat;
			else
				transferred = completed_iterations;
		} else {
			if ((output_size & 3) || output_size > 4 * repeat) {
				LOG_ERROR("Invalid EDMX CPU-memory read prefix");
				return ERROR_FAIL;
			}
			transferred = output_size / 4;
			for (uint32_t i = 0; i < transferred; i++)
				nds32_edm_set_unit(coreid, read_buffer + size * (completed + i),
					size, le_to_h_u32(output + 4 * i));
		}
		if (transferred > repeat) {
			LOG_ERROR("Invalid EDMX CPU-memory transfer prefix");
			return ERROR_FAIL;
		}
		completed += transferred;
		if (result != ERROR_OK)
			return result;
		if (transferred != repeat) {
			LOG_ERROR("EDMX completed fewer CPU-memory units than requested");
			return ERROR_JTAG_DEVICE_ERROR;
		}
		set_address = false;
	}
	return ERROR_OK;
}

static int validate_memory_access(uint32_t addr, uint32_t size, uint32_t count)
{
	if ((size != 1 && size != 2 && size != 4) || !count ||
			(uint64_t)addr + (uint64_t)size * count > (UINT64_C(1) << 32)) {
		LOG_ERROR("Invalid NDS32 memory access: address 0x%08" PRIx32
			", size %" PRIu32 ", count %" PRIu32, addr, size, count);
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	if (addr & (size - 1)) {
		LOG_ERROR("Unaligned NDS32 memory access at 0x%08" PRIx32, addr);
		return ERROR_TARGET_UNALIGNED_ACCESS;
	}
	return ERROR_OK;
}

static int nds32_edm_read_memory_unit(uint32_t coreid, uint32_t addr, uint32_t size,
		uint32_t count, uint8_t *buffer)
{
	LOG_DEBUG("nds32_edm_read_memory_unit, addr: 0x%08" PRIx32
			", size: %" PRIu32 ", count: %" PRIu32 "",
			addr, size, count);

	CHECK_RETVAL(validate_memory_access(addr, size, count));
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_CPU) {
		int retval = nds32_edm_cpu_units_edmx(coreid, addr, size, count, buffer, NULL);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
	}
	if (size == 4 && core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS) {
		int retval = nds32_jtag_read_memory(coreid, addr, count, buffer,
			core_info[coreid].data_endian);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
	}
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_CPU)
		CHECK_RETVAL(nds32_edm_set_address_dim(coreid, addr));

	uint32_t value;
	size_t i;
	read_mem_func_t read_mem_func;

	switch (size) {
		case 1:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				read_mem_func = nds32_edm_read_mem_b_bus;
			else
				read_mem_func = nds32_edm_read_mem_b_dim;

			for (i = 0; i < count; i++) {
				CHECK_RETVAL(read_mem_func(coreid, addr, &value));
				*buffer++ = (uint8_t)value;
				addr++;
			}
			break;
		case 2:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				read_mem_func = nds32_edm_read_mem_h_bus;
			else
				read_mem_func = nds32_edm_read_mem_h_dim;

			for (i = 0; i < count; i++) {
				CHECK_RETVAL(read_mem_func(coreid, addr, &value));
				if (core_info[coreid].data_endian == AICE_BIG_ENDIAN)
					h_u16_to_be(buffer, value);
				else
					h_u16_to_le(buffer, value);
				buffer += 2;
				addr += 2;
			}
			break;
		case 4:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				read_mem_func = nds32_edm_read_mem_w_bus;
			else
				read_mem_func = nds32_edm_read_mem_w_dim;

			for (i = 0; i < count; i++) {
				CHECK_RETVAL(read_mem_func(coreid, addr, &value));
				if (core_info[coreid].data_endian == AICE_BIG_ENDIAN)
					h_u32_to_be(buffer, value);
				else
					h_u32_to_le(buffer, value);
				buffer += 4;
				addr += 4;
			}
			break;
	}

	return ERROR_OK;
}

static int nds32_edm_write_mem_b_bus(uint32_t coreid, uint32_t address, uint32_t data)
{
	return aice_write_mem_b(coreid, address, data);
}

static int nds32_edm_write_mem_h_bus(uint32_t coreid, uint32_t address, uint32_t data)
{
	return aice_write_mem_h(coreid, address, data);
}

static int nds32_edm_write_mem_w_bus(uint32_t coreid, uint32_t address, uint32_t data)
{
	return aice_write_mem(coreid, address, data);
}

static int nds32_edm_write_mem_b_dim(uint32_t coreid, uint32_t address, uint32_t data)
{
	uint32_t instructions[4] = {
		MFSR_DTR(R1),
		SBI_BI(R1, R0),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_write_dtr(coreid, data & 0xFF));
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	return ERROR_OK;
}

static int nds32_edm_write_mem_h_dim(uint32_t coreid, uint32_t address, uint32_t data)
{
	uint32_t instructions[4] = {
		MFSR_DTR(R1),
		SHI_BI(R1, R0),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_write_dtr(coreid, data & 0xFFFF));
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	return ERROR_OK;
}

static int nds32_edm_write_mem_w_dim(uint32_t coreid, uint32_t address, uint32_t data)
{
	uint32_t instructions[4] = {
		MFSR_DTR(R1),
		SWI_BI(R1, R0),
		DSB,
		BEQ_MINUS_12
	};

	CHECK_RETVAL(aice_write_dtr(coreid, data));
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	return ERROR_OK;
}

static int nds32_edm_write_memory_unit(uint32_t coreid, uint32_t addr, uint32_t size,
		uint32_t count, const uint8_t *buffer)
{
	LOG_DEBUG("nds32_edm_write_memory_unit, addr: 0x%08" PRIx32
			", size: %" PRIu32 ", count: %" PRIu32 "",
			addr, size, count);

	CHECK_RETVAL(validate_memory_access(addr, size, count));
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_CPU) {
		int retval = nds32_edm_cpu_units_edmx(coreid, addr, size, count, NULL, buffer);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
	}
	if (size == 4 && core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS) {
		int retval = nds32_jtag_write_memory(coreid, addr, count, buffer,
			core_info[coreid].data_endian);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
	}
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_CPU)
		CHECK_RETVAL(nds32_edm_set_address_dim(coreid, addr));

	size_t i;
	write_mem_func_t write_mem_func;

	switch (size) {
		case 1:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				write_mem_func = nds32_edm_write_mem_b_bus;
			else
				write_mem_func = nds32_edm_write_mem_b_dim;

			for (i = 0; i < count; i++) {
				CHECK_RETVAL(write_mem_func(coreid, addr, *buffer));
				buffer++;
				addr++;
			}
			break;
		case 2:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				write_mem_func = nds32_edm_write_mem_h_bus;
			else
				write_mem_func = nds32_edm_write_mem_h_dim;

			for (i = 0; i < count; i++) {
				uint16_t value = core_info[coreid].data_endian == AICE_BIG_ENDIAN ?
					be_to_h_u16(buffer) : le_to_h_u16(buffer);

				CHECK_RETVAL(write_mem_func(coreid, addr, value));
				buffer += 2;
				addr += 2;
			}
			break;
		case 4:
			if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS)
				write_mem_func = nds32_edm_write_mem_w_bus;
			else
				write_mem_func = nds32_edm_write_mem_w_dim;

			for (i = 0; i < count; i++) {
				uint32_t value = core_info[coreid].data_endian == AICE_BIG_ENDIAN ?
					be_to_h_u32(buffer) : le_to_h_u32(buffer);

				CHECK_RETVAL(write_mem_func(coreid, addr, value));
				buffer += 4;
				addr += 4;
			}
			break;
	}

	return ERROR_OK;
}

static int nds32_edm_read_tlb(uint32_t coreid, target_addr_t virtual_address,
		target_addr_t *physical_address)
{
	LOG_DEBUG("nds32_edm_read_tlb, virtual address: 0x%08" TARGET_PRIxADDR, virtual_address);

	uint32_t instructions[4];
	uint32_t probe_result;
	uint32_t value_mr3;
	uint32_t value_mr4;
	uint32_t access_page_size;
	uint32_t virtual_offset;
	uint32_t physical_page_number;

	CHECK_RETVAL(aice_write_dtr(coreid, virtual_address));

	/* probe TLB first */
	instructions[0] = MFSR_DTR(R0);
	instructions[1] = TLBOP_TARGET_PROBE(R1, R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	CHECK_RETVAL(aice_read_reg(coreid, R1, &probe_result));

	if (probe_result & 0x80000000)
		return ERROR_FAIL;

	/* read TLB entry */
	CHECK_RETVAL(aice_write_dtr(coreid, probe_result & 0x7FF));

	/* probe TLB first */
	instructions[0] = MFSR_DTR(R0);
	instructions[1] = TLBOP_TARGET_READ(R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;
	CHECK_RETVAL(aice_execute_dim(coreid, instructions, 4));

	/* TODO: it should backup mr3, mr4 */
	CHECK_RETVAL(aice_read_reg(coreid, MR3, &value_mr3));
	CHECK_RETVAL(aice_read_reg(coreid, MR4, &value_mr4));

	access_page_size = value_mr4 & 0xF;
	if (access_page_size == 0) { /* 4K page */
		virtual_offset = virtual_address & 0x00000FFF;
		physical_page_number = value_mr3 & 0xFFFFF000;
	} else if (access_page_size == 1) { /* 8K page */
		virtual_offset = virtual_address & 0x00001FFF;
		physical_page_number = value_mr3 & 0xFFFFE000;
	} else if (access_page_size == 5) { /* 1M page */
		virtual_offset = virtual_address & 0x000FFFFF;
		physical_page_number = value_mr3 & 0xFFF00000;
	} else {
		return ERROR_FAIL;
	}

	*physical_address = physical_page_number | virtual_offset;

	return ERROR_OK;
}

static int nds32_edm_memory_access(uint32_t coreid, enum nds_memory_access channel)
{
	LOG_DEBUG("nds32_edm_memory_access, access channel: %u", channel);

	core_info[coreid].access_channel = channel;

	return ERROR_OK;
}

static int nds32_edm_memory_mode(uint32_t coreid, enum nds_memory_select mem_select)
{
	if (core_info[coreid].memory_select == mem_select)
		return ERROR_OK;

	LOG_DEBUG("nds32_edm_memory_mode, memory select: %u", mem_select);

	core_info[coreid].memory_select = mem_select;

	if (core_info[coreid].memory_select != NDS_MEMORY_SELECT_AUTO)
		CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_ACC_CTL,
				core_info[coreid].memory_select - 1));
	else
		CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_ACC_CTL,
				NDS_MEMORY_SELECT_MEM - 1));

	return ERROR_OK;
}

static int nds32_edm_init_cache(uint32_t coreid)
{
	LOG_DEBUG("nds32_edm_init_cache");

	uint32_t value_cr1;
	uint32_t value_cr2;

	CHECK_RETVAL(aice_read_reg(coreid, CR1, &value_cr1));
	CHECK_RETVAL(aice_read_reg(coreid, CR2, &value_cr2));

	struct cache_info *icache = &core_info[coreid].icache;

	icache->set = value_cr1 & 0x7;
	icache->log2_set = icache->set + 6;
	icache->set = 64 << icache->set;
	icache->way = ((value_cr1 >> 3) & 0x7) + 1;
	icache->line_size = (value_cr1 >> 6) & 0x7;
	if (icache->line_size != 0) {
		icache->log2_line_size = icache->line_size + 2;
		icache->line_size = 8 << (icache->line_size - 1);
	} else {
		icache->log2_line_size = 0;
	}

	LOG_DEBUG("\ticache set: %" PRIu32 ", way: %" PRIu32 ", line size: %" PRIu32 ", "
			"log2(set): %" PRIu32 ", log2(line_size): %" PRIu32 "",
			icache->set, icache->way, icache->line_size,
			icache->log2_set, icache->log2_line_size);

	struct cache_info *dcache = &core_info[coreid].dcache;

	dcache->set = value_cr2 & 0x7;
	dcache->log2_set = dcache->set + 6;
	dcache->set = 64 << dcache->set;
	dcache->way = ((value_cr2 >> 3) & 0x7) + 1;
	dcache->line_size = (value_cr2 >> 6) & 0x7;
	if (dcache->line_size != 0) {
		dcache->log2_line_size = dcache->line_size + 2;
		dcache->line_size = 8 << (dcache->line_size - 1);
	} else {
		dcache->log2_line_size = 0;
	}

	LOG_DEBUG("\tdcache set: %" PRIu32 ", way: %" PRIu32 ", line size: %" PRIu32 ", "
			"log2(set): %" PRIu32 ", log2(line_size): %" PRIu32 "",
			dcache->set, dcache->way, dcache->line_size,
			dcache->log2_set, dcache->log2_line_size);

	core_info[coreid].cache_init = true;

	return ERROR_OK;
}

static int nds32_edm_dcache_inval_all(uint32_t coreid)
{
	LOG_DEBUG("nds32_edm_dcache_inval_all");

	uint32_t set_index;
	uint32_t way_index;
	uint32_t cache_index;
	uint32_t instructions[4];

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1D_IX_INVAL(R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;

	struct cache_info *dcache = &core_info[coreid].dcache;

	for (set_index = 0; set_index < dcache->set; set_index++) {
		for (way_index = 0; way_index < dcache->way; way_index++) {
			cache_index = (way_index << (dcache->log2_set + dcache->log2_line_size)) |
				(set_index << dcache->log2_line_size);

			if (aice_write_dtr(coreid, cache_index) != ERROR_OK)
				return ERROR_FAIL;

			if (aice_execute_dim(coreid, instructions, 4) != ERROR_OK)
				return ERROR_FAIL;
		}
	}

	return ERROR_OK;
}

static int nds32_edm_dcache_va_inval(uint32_t coreid, uint32_t address)
{
	LOG_DEBUG("nds32_edm_dcache_va_inval");

	uint32_t instructions[4];

	CHECK_RETVAL(aice_write_dtr(coreid, address));

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1D_VA_INVAL(R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;

	return aice_execute_dim(coreid, instructions, 4);
}

static int nds32_edm_dcache_wb_all(uint32_t coreid)
{
	LOG_DEBUG("nds32_edm_dcache_wb_all");

	uint32_t set_index;
	uint32_t way_index;
	uint32_t cache_index;
	uint32_t instructions[4];

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1D_IX_WB(R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;

	struct cache_info *dcache = &core_info[coreid].dcache;

	for (set_index = 0; set_index < dcache->set; set_index++) {
		for (way_index = 0; way_index < dcache->way; way_index++) {
			cache_index = (way_index << (dcache->log2_set + dcache->log2_line_size)) |
				(set_index << dcache->log2_line_size);

			if (aice_write_dtr(coreid, cache_index) != ERROR_OK)
				return ERROR_FAIL;

			if (aice_execute_dim(coreid, instructions, 4) != ERROR_OK)
				return ERROR_FAIL;
		}
	}

	return ERROR_OK;
}

static int nds32_edm_dcache_va_wb(uint32_t coreid, uint32_t address)
{
	LOG_DEBUG("nds32_edm_dcache_va_wb");

	uint32_t instructions[4];

	CHECK_RETVAL(aice_write_dtr(coreid, address));

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1D_VA_WB(R0);
	instructions[2] = DSB;
	instructions[3] = BEQ_MINUS_12;

	return aice_execute_dim(coreid, instructions, 4);
}

static int nds32_edm_icache_inval_all(uint32_t coreid)
{
	LOG_DEBUG("nds32_edm_icache_inval_all");

	uint32_t set_index;
	uint32_t way_index;
	uint32_t cache_index;
	uint32_t instructions[4];

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1I_IX_INVAL(R0);
	instructions[2] = ISB;
	instructions[3] = BEQ_MINUS_12;

	struct cache_info *icache = &core_info[coreid].icache;

	for (set_index = 0; set_index < icache->set; set_index++) {
		for (way_index = 0; way_index < icache->way; way_index++) {
			cache_index = (way_index << (icache->log2_set + icache->log2_line_size)) |
				(set_index << icache->log2_line_size);

			if (aice_write_dtr(coreid, cache_index) != ERROR_OK)
				return ERROR_FAIL;

			if (aice_execute_dim(coreid, instructions, 4) != ERROR_OK)
				return ERROR_FAIL;
		}
	}

	return ERROR_OK;
}

static int nds32_edm_icache_va_inval(uint32_t coreid, uint32_t address)
{
	LOG_DEBUG("nds32_edm_icache_va_inval");

	uint32_t instructions[4];

	CHECK_RETVAL(aice_write_dtr(coreid, address));

	instructions[0] = MFSR_DTR(R0);
	instructions[1] = L1I_VA_INVAL(R0);
	instructions[2] = ISB;
	instructions[3] = BEQ_MINUS_12;

	return aice_execute_dim(coreid, instructions, 4);
}

static int nds32_edm_cache_ctl(uint32_t coreid, uint32_t subtype, uint32_t address)
{
	LOG_DEBUG("nds32_edm_cache_ctl");

	int result;

	if (core_info[coreid].cache_init == false)
		CHECK_RETVAL(nds32_edm_init_cache(coreid));

	switch (subtype) {
		case AICE_CACHE_CTL_L1D_INVALALL:
			result = nds32_edm_dcache_inval_all(coreid);
			break;
		case AICE_CACHE_CTL_L1D_VA_INVAL:
			result = nds32_edm_dcache_va_inval(coreid, address);
			break;
		case AICE_CACHE_CTL_L1D_WBALL:
			result = nds32_edm_dcache_wb_all(coreid);
			break;
		case AICE_CACHE_CTL_L1D_VA_WB:
			result = nds32_edm_dcache_va_wb(coreid, address);
			break;
		case AICE_CACHE_CTL_L1I_INVALALL:
			result = nds32_edm_icache_inval_all(coreid);
			break;
		case AICE_CACHE_CTL_L1I_VA_INVAL:
			result = nds32_edm_icache_va_inval(coreid, address);
			break;
		default:
			result = ERROR_FAIL;
			break;
	}

	return result;
}

static int nds32_edm_cache_ctl_lines(uint32_t coreid, uint32_t subtype,
		const uint32_t *addresses, unsigned int count)
{
	uint32_t instructions[4] = { MFSR_DTR(R0), 0, DSB, BEQ_MINUS_12 };
	switch (subtype) {
	case AICE_CACHE_CTL_L1D_VA_INVAL:
		instructions[1] = L1D_VA_INVAL(R0);
		break;
	case AICE_CACHE_CTL_L1D_VA_WB:
		instructions[1] = L1D_VA_WB(R0);
		break;
	case AICE_CACHE_CTL_L1D_VA_WBINVAL:
		instructions[1] = L1D_VA_WBINVAL(R0);
		break;
	case AICE_CACHE_CTL_L1D_IX_WBINVAL:
		instructions[1] = L1D_IX_WBINVAL(R0);
		break;
	case AICE_CACHE_CTL_L1I_VA_INVAL:
		instructions[1] = L1I_VA_INVAL(R0);
		instructions[2] = ISB;
		break;
	case AICE_CACHE_CTL_L1I_IX_INVAL:
		instructions[1] = L1I_IX_INVAL(R0);
		instructions[2] = ISB;
		break;
	default:
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}

	if (!core_info[coreid].cache_init)
		CHECK_RETVAL(nds32_edm_init_cache(coreid));

	struct nds32_edm_seq seq;
	unsigned int done = 0;
	while (done < count) {
		nds32_edm_seq_init(coreid, &seq);
		unsigned int n = 0;
		while (done + n < count && seq.count < NDS32_EDMX_MAX_REQUESTS) {
			uint8_t repeat = MIN(count - done - n, 8);
			nds32_edm_seq_exec_each(&seq, instructions, addresses + done + n, repeat);
			n += repeat;
		}
		unsigned int failed;
		int result = nds32_edm_seq_execute(coreid, &seq, &failed);
		if (result == ERROR_TARGET_FAILURE)
			return nds32_edm_handle_edmx_stop(coreid, seq.requests[failed].condition);
		if (result != ERROR_OK)
			return result;
		done += n;
	}
	return ERROR_OK;
}

static int nds32_edm_program_edm(uint32_t coreid, char *command_sequence)
{
	char *command_str;
	char *reg_name_0;
	char *reg_name_1;
	uint32_t data_value;
	int i;

	/* init strtok() */
	command_str = strtok(command_sequence, ";");
	if (!command_str)
		return ERROR_OK;

	do {
		i = 0;
		/* process one command */
		while (command_str[i] == ' ' ||
				command_str[i] == '\n' ||
				command_str[i] == '\r' ||
				command_str[i] == '\t')
			i++;

		/* skip ' ', '\r', '\n', '\t' */
		command_str = command_str + i;

		if (strncmp(command_str, "write_misc", 10) == 0) {
			reg_name_0 = strstr(command_str, "gen_port0");
			reg_name_1 = strstr(command_str, "gen_port1");

			if (reg_name_0) {
				data_value = strtoul(reg_name_0 + 9, NULL, 0);

				if (aice_write_misc(coreid,
							NDS_EDM_MISC_GEN_PORT0, data_value) != ERROR_OK)
					return ERROR_FAIL;

			} else if (reg_name_1) {
				data_value = strtoul(reg_name_1 + 9, NULL, 0);

				if (aice_write_misc(coreid,
							NDS_EDM_MISC_GEN_PORT1, data_value) != ERROR_OK)
					return ERROR_FAIL;
			} else {
				LOG_ERROR("program EDM, unsupported misc register: %s", command_str);
				return ERROR_COMMAND_ARGUMENT_INVALID;
			}
		} else {
			LOG_ERROR("program EDM, unsupported command: %s", command_str);
			return ERROR_COMMAND_ARGUMENT_INVALID;
		}

		/* update command_str */
		command_str = strtok(NULL, ";");

	} while (command_str);

	return ERROR_OK;
}

static int nds32_edm_execute(uint32_t coreid, uint32_t *instructions,
		uint32_t instruction_num)
{
	uint32_t i, j;
	uint8_t current_instruction_num;
	uint32_t dim_instructions[4] = {NOP, NOP, NOP, BEQ_MINUS_12};

	/* To execute 4 instructions as a special case */
	if (instruction_num == 4)
		return aice_execute_dim(coreid, instructions, 4);

	for (i = 0 ; i < instruction_num ; i += 3) {
		if (instruction_num - i < 3) {
			current_instruction_num = instruction_num - i;
			for (j = current_instruction_num ; j < 3 ; j++)
				dim_instructions[j] = NOP;
		} else {
			current_instruction_num = 3;
		}

		memcpy(dim_instructions, instructions + i,
				current_instruction_num * sizeof(uint32_t));

		/** fill DIM */
		if (aice_write_dim(coreid,
					dim_instructions,
					4) != ERROR_OK)
			return ERROR_FAIL;

		/** clear DBGER.DPED */
		if (aice_write_misc(coreid,
					NDS_EDM_MISC_DBGER, NDS_DBGER_DPED) != ERROR_OK)
			return ERROR_FAIL;

		/** execute DIM */
		if (aice_do_execute(coreid) != ERROR_OK)
			return ERROR_FAIL;

		/** check DBGER.DPED */
		if (aice_check_dbger(coreid, NDS_DBGER_DPED) != ERROR_OK) {

			LOG_ERROR("<-- TARGET ERROR! Debug operations do not finish properly:"
					"0x%08" PRIx32 " 0x%08" PRIx32 " 0x%08" PRIx32 " 0x%08" PRIx32 ". -->",
					dim_instructions[0],
					dim_instructions[1],
					dim_instructions[2],
					dim_instructions[3]);
			return ERROR_FAIL;
		}
	}

	return ERROR_OK;
}

static int nds32_edm_set_data_endian(uint32_t coreid,
		enum aice_target_endian target_data_endian)
{
	core_info[coreid].data_endian = target_data_endian;

	return ERROR_OK;
}

static int aice_check_dbger(uint32_t coreid, uint32_t expect_status)
{
	int64_t start = timeval_ms();
	do {
		uint32_t status;
		CHECK_RETVAL(aice_read_misc(coreid, NDS_EDM_MISC_DBGER, &status));
		CHECK_RETVAL(check_suppressed_exception(coreid, status));
		CHECK_RETVAL(check_privilege(coreid, status));
		if ((status & expect_status) == expect_status)
			return ERROR_OK;
		keep_alive();
	} while (timeval_ms() - start < 5000);
	LOG_ERROR("Timed out waiting for NDS32 DBGER 0x%" PRIx32, expect_status);
	return ERROR_TARGET_TIMEOUT;
}

/* Debug-entry bookkeeping from already-read EDM_CTL and EDMSW values, in one
 * EDMX batch: program EDM_CTL, back up the target DTR, R0 and R1, and clear
 * a pending single step. A valid host DTR uses the generic path. */
static int nds32_edm_enter_halted_edmx(uint32_t coreid, uint32_t edm_ctl,
		uint32_t edmsw)
{
	struct aice_nds32_info *info = &core_info[coreid];
	if (edmsw & NDS_EDMSW_RDV)
		return ERROR_NOT_IMPLEMENTED;

	struct nds32_edm_seq seq;
	struct nds32_edm_seq_ref dtr_ref, r0_ref, r1_ref;
	nds32_edm_seq_init(coreid, &seq);
	nds32_edm_seq_write(&seq, 0x04, NDS_EDM_SR_EDM_CTL,
		nds32_edm_host_edm_ctl(edm_ctl, true));
	bool target_dtr_valid = edmsw & NDS_EDMSW_WDV;
	if (target_dtr_valid) {
		uint8_t *operation = nds32_edm_seq_op(&seq, 1, 4, &dtr_ref);
		operation[0] = 0x05;
	}
	uint32_t instructions[4];
	nds32_edm_read_reg_instructions(R0, instructions);
	nds32_edm_seq_exec(&seq, 2, instructions, 0, &r0_ref);
	nds32_edm_read_reg_instructions(R1, instructions);
	nds32_edm_seq_exec(&seq, 2, instructions, 0, &r1_ref);
	if (info->step_pending)
		nds32_edm_seq_single_step(coreid, &seq, false);

	LOG_DEBUG("debug entry: EDMX, EDM_CTL 0x%08" PRIx32 ", EDMSW 0x%08" PRIx32,
		edm_ctl, edmsw);
	unsigned int failed;
	int result = nds32_edm_seq_execute(coreid, &seq, &failed);
	if (result == ERROR_NOT_IMPLEMENTED)
		return result;
	info->edm_ctl_backup = edm_ctl;
	if (result == ERROR_TARGET_FAILURE)
		return nds32_edm_handle_edmx_stop(coreid, seq.requests[failed].condition);
	if (result != ERROR_OK)
		return result;
	info->edmsw_backup = edmsw;
	info->target_dtr_valid = target_dtr_valid;
	if (target_dtr_valid)
		info->target_dtr_backup = nds32_edm_seq_value(&seq, &dtr_ref);
	info->host_dtr_valid = false;
	info->r0_backup = nds32_edm_seq_value(&seq, &r0_ref);
	info->r1_backup = nds32_edm_seq_value(&seq, &r1_ref);
	info->step_pending = false;
	LOG_DEBUG("r0: 0x%08" PRIx32 ", r1: 0x%08" PRIx32, info->r0_backup,
		info->r1_backup);
	return ERROR_OK;
}

static int nds32_edm_state(uint32_t coreid, enum aice_target_state_s *state)
{
	uint32_t status, edm_ctl = 0, edmsw = 0;
	bool prefetched = false;
	if (core_info[coreid].core_state != AICE_TARGET_HALTED) {
		/* Read the debug-entry state along with DBGER; the values are only
		 * used if DBGER, read first, already shows the core halted. */
		struct nds32_edm_seq seq;
		struct nds32_edm_seq_ref refs[3];
		nds32_edm_seq_init(coreid, &seq);
		nds32_edm_seq_read(&seq, 0x01, NDS_EDM_MISC_DBGER, &refs[0]);
		nds32_edm_seq_read(&seq, 0x03, NDS_EDM_SR_EDM_CTL, &refs[1]);
		nds32_edm_seq_read(&seq, 0x03, NDS_EDM_SR_EDMSW, &refs[2]);
		unsigned int failed;
		int result = nds32_edm_seq_execute(coreid, &seq, &failed);
		if (result == ERROR_OK) {
			status = nds32_edm_seq_value(&seq, &refs[0]);
			edm_ctl = nds32_edm_seq_value(&seq, &refs[1]);
			edmsw = nds32_edm_seq_value(&seq, &refs[2]);
			prefetched = true;
		} else if (result != ERROR_NOT_IMPLEMENTED) {
			return result;
		}
	}
	if (!prefetched)
		CHECK_RETVAL(aice_read_misc(coreid, NDS_EDM_MISC_DBGER, &status));
	CHECK_RETVAL(check_privilege(coreid, status));
	if (status & NDS_DBGER_CRST) {
		CHECK_RETVAL(aice_write_misc(coreid, NDS_EDM_MISC_DBGER, NDS_DBGER_CRST));
		core_info[coreid].core_state = AICE_TARGET_RUNNING;
		*state = AICE_TARGET_RESET;
		return ERROR_OK;
	}
	if (status & NDS_DBGER_DEX) {
		if (core_info[coreid].core_state != AICE_TARGET_HALTED) {
			int result = prefetched ?
				nds32_edm_enter_halted_edmx(coreid, edm_ctl, edmsw) :
				ERROR_NOT_IMPLEMENTED;
			if (result == ERROR_NOT_IMPLEMENTED) {
				CHECK_RETVAL(aice_backup_edm_registers(coreid));
				CHECK_RETVAL(aice_init_edm_registers(coreid, true));
				CHECK_RETVAL(aice_backup_tmp_registers(coreid));
				if (core_info[coreid].step_pending) {
					CHECK_RETVAL(nds32_edm_set_single_step(coreid, false));
					core_info[coreid].step_pending = false;
				}
			} else if (result != ERROR_OK) {
				return result;
			}
		}
		core_info[coreid].core_state = AICE_TARGET_HALTED;
	} else {
		core_info[coreid].core_state = AICE_TARGET_RUNNING;
	}
	*state = core_info[coreid].core_state;
	return ERROR_OK;
}

static int nds32_edm_step(uint32_t coreid)
{
	CHECK_RETVAL(nds32_edm_resume(coreid, true));
	int64_t start = timeval_ms();
	enum aice_target_state_s state;
	do {
		CHECK_RETVAL(nds32_edm_state(coreid, &state));
		if (state == AICE_TARGET_HALTED)
			return ERROR_OK;
		keep_alive();
	} while (timeval_ms() - start < 5000);
	LOG_ERROR("NDS32 single-step timed out");
	return ERROR_TARGET_TIMEOUT;
}

static int nds32_edm_read_bulk(uint32_t coreid, uint32_t address,
		uint32_t length, uint8_t *buffer)
{
	if (length & 3) {
		LOG_ERROR("NDS32 bulk memory transfers require a multiple of four bytes");
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	return nds32_edm_read_memory_unit(coreid, address, 4, length / 4, buffer);
}

static int nds32_edm_write_bulk(uint32_t coreid, uint32_t address,
		uint32_t length, const uint8_t *buffer)
{
	if (length & 3) {
		LOG_ERROR("NDS32 bulk memory transfers require a multiple of four bytes");
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	return nds32_edm_write_memory_unit(coreid, address, 4, length / 4, buffer);
}

static int nds32_edm_reset(uint32_t coreid, enum aice_srst_type_s reset)
{
	LOG_ERROR("NDS32 JTAG reset is not implemented; power-cycle or use a board reset script");
	return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
}

/* A DBGI requested while the core is in debug mode stays pending (EDM 3.11+)
 * and, with DEH_SEL set, is taken at the reset vector after a system reset. */
static int nds32_edm_prepare_reset(uint32_t coreid, bool halt)
{
	if (core_info[coreid].edm_version < 0x1011)
		return ERROR_NOT_IMPLEMENTED;

	if (!halt)
		return aice_write_misc(coreid, NDS_EDM_MISC_EDM_CMDR, 3);

	if (core_info[coreid].core_state != AICE_TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	uint32_t edm_ctl;
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDM_CTL, &edm_ctl));
	CHECK_RETVAL(aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, edm_ctl | 0x80000000));
	return aice_write_misc(coreid, NDS_EDM_MISC_EDM_CMDR, 0);
}

static int nds32_edm_command_mode(enum aice_command_mode mode)
{
	if (mode == AICE_COMMAND_MODE_NORMAL || mode == AICE_COMMAND_MODE_PACK)
		return ERROR_OK; /* JTAG operations execute eagerly, including packed operations. */
	LOG_ERROR("Probe-side AICE batch execution is unavailable through generic JTAG");
	return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
}

int nds32_jtag_edm_init(uint32_t coreid)
{
	memset(&core_info[coreid], 0, sizeof(core_info[coreid]));
	core_info[coreid].access_channel = NDS_MEMORY_ACC_CPU;
	core_info[coreid].core_state = AICE_TARGET_UNKNOWN;
	return aice_edm_init(coreid);
}

int nds32_jtag_edm_quit(uint32_t coreid)
{
	if (core_info[coreid].core_state != AICE_TARGET_HALTED)
		return ERROR_OK;
	uint32_t status;
	CHECK_RETVAL(aice_read_misc(coreid, NDS_EDM_MISC_DBGER, &status));
	if (!(status & NDS_DBGER_DEX)) {
		LOG_ERROR("NDS32 left debug mode before scratch registers could be restored");
		return ERROR_TARGET_NOT_HALTED;
	}
	CHECK_RETVAL(aice_restore_tmp_registers(coreid));
	return aice_restore_edm_registers(coreid);
}

static struct aice_port_api_s nds32_edm_api = {
	.assert_srst = nds32_edm_reset,
	.prepare_reset = nds32_edm_prepare_reset,
	.run = nds32_edm_run,
	.halt = nds32_edm_halt,
	.step = nds32_edm_step,
	.read_reg = nds32_edm_read_reg,
	.read_regs = nds32_edm_read_regs,
	.write_regs = nds32_edm_write_regs,
	.write_reg = nds32_edm_write_reg,
	.read_reg_64 = nds32_edm_read_reg_64,
	.write_reg_64 = nds32_edm_write_reg_64,
	.read_mem_unit = nds32_edm_read_memory_unit,
	.write_mem_unit = nds32_edm_write_memory_unit,
	.read_mem_bulk = nds32_edm_read_bulk,
	.write_mem_bulk = nds32_edm_write_bulk,
	.read_debug_reg = aice_read_edmsr,
	.write_debug_reg = aice_write_edmsr,
	.state = nds32_edm_state,
	.memory_access = nds32_edm_memory_access,
	.memory_mode = nds32_edm_memory_mode,
	.read_tlb = nds32_edm_read_tlb,
	.cache_ctl = nds32_edm_cache_ctl,
	.cache_ctl_lines = nds32_edm_cache_ctl_lines,
	.program_edm = nds32_edm_program_edm,
	.set_command_mode = nds32_edm_command_mode,
	.execute = nds32_edm_execute,
	.set_data_endian = nds32_edm_set_data_endian,
};

const struct aice_port nds32_jtag_port = {
	.name = "jtag",
	.api = &nds32_edm_api,
};
