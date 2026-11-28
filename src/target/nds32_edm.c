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

static int aice_execute_dim(uint32_t coreid, uint32_t *insts, uint8_t n_inst)
{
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

static int aice_read_reg(uint32_t coreid, uint32_t num, uint32_t *val)
{
	LOG_DEBUG("aice_read_reg, reg_no: 0x%08" PRIx32, num);

	uint32_t instructions[4]; /** execute instructions in DIM */

	if (nds32_reg_type(num) == NDS32_REG_TYPE_GPR) { /* general registers */
		instructions[0] = MTSR_DTR(num);
		instructions[1] = DSB;
		instructions[2] = NOP;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_SPR) { /* user special registers */
		instructions[0] = MFUSR_G0(0, nds32_reg_sr_index(num));
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_AUMR) { /* audio registers */
		if ((num >= CB_CTL) && (num <= CBE3)) {
			instructions[0] = AMFAR2(0, nds32_reg_sr_index(num));
			instructions[1] = MTSR_DTR(0);
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		} else {
			instructions[0] = AMFAR(0, nds32_reg_sr_index(num));
			instructions[1] = MTSR_DTR(0);
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		}
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_FPU) { /* fpu registers */
		if (num == FPCSR) {
			instructions[0] = FMFCSR;
			instructions[1] = MTSR_DTR(0);
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		} else if (num == FPCFG) {
			instructions[0] = FMFCFG;
			instructions[1] = MTSR_DTR(0);
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		} else {
			if (num >= FS0 && num <= FS31) { /* single precision */
				instructions[0] = FMFSR(0, nds32_reg_sr_index(num));
				instructions[1] = MTSR_DTR(0);
				instructions[2] = DSB;
				instructions[3] = BEQ_MINUS_12;
			} else if (num >= FD0 && num <= FD31) { /* double precision */
				instructions[0] = FMFDR(0, nds32_reg_sr_index(num));
				instructions[1] = MTSR_DTR(0);
				instructions[2] = DSB;
				instructions[3] = BEQ_MINUS_12;
			}
		}
	} else { /* system registers */
		instructions[0] = MFSR(0, nds32_reg_sr_index(num));
		instructions[1] = MTSR_DTR(0);
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	}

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

static int nds32_edm_read_reg(uint32_t coreid, uint32_t num, uint32_t *val)
{
	LOG_DEBUG("nds32_edm_read_reg");

	if (num == R0) {
		*val = core_info[coreid].r0_backup;
	} else if (num == R1) {
		*val = core_info[coreid].r1_backup;
	} else if (num == DR41) {
		/* As target is halted, OpenOCD will backup DR41/DR42/DR43.
		 * As user wants to read these registers, OpenOCD should return
		 * the backup values, instead of reading the real values.
		 * As user wants to write these registers, OpenOCD should write
		 * to the backup values, instead of writing to real registers. */
		*val = core_info[coreid].edmsw_backup;
	} else if (num == DR42) {
		*val = core_info[coreid].edm_ctl_backup;
	} else if ((core_info[coreid].target_dtr_valid == true) && (num == DR43)) {
		*val = core_info[coreid].target_dtr_backup;
	} else {
		return aice_read_reg(coreid, num, val);
	}

	return ERROR_OK;
}

static int aice_write_reg(uint32_t coreid, uint32_t num, uint32_t val)
{
	LOG_DEBUG("aice_write_reg, reg_no: 0x%08" PRIx32 ", value: 0x%08" PRIx32, num, val);

	uint32_t instructions[4]; /** execute instructions in DIM */
	uint32_t value_edmsw = 0;

	CHECK_RETVAL(aice_write_dtr(coreid, val));
	CHECK_RETVAL(aice_read_edmsr(coreid, NDS_EDM_SR_EDMSW, &value_edmsw));
	if (0 == (value_edmsw & NDS_EDMSW_RDV)) {
		LOG_ERROR("<-- TARGET ERROR! AICE failed to write to the DTR register. -->");
		return ERROR_FAIL;
	}

	if (nds32_reg_type(num) == NDS32_REG_TYPE_GPR) { /* general registers */
		instructions[0] = MFSR_DTR(num);
		instructions[1] = DSB;
		instructions[2] = NOP;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_SPR) { /* user special registers */
		instructions[0] = MFSR_DTR(0);
		instructions[1] = MTUSR_G0(0, nds32_reg_sr_index(num));
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_AUMR) { /* audio registers */
		if ((num >= CB_CTL) && (num <= CBE3)) {
			instructions[0] = MFSR_DTR(0);
			instructions[1] = AMTAR2(0, nds32_reg_sr_index(num));
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		} else {
			instructions[0] = MFSR_DTR(0);
			instructions[1] = AMTAR(0, nds32_reg_sr_index(num));
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		}
	} else if (nds32_reg_type(num) == NDS32_REG_TYPE_FPU) { /* fpu registers */
		if (num == FPCSR) {
			instructions[0] = MFSR_DTR(0);
			instructions[1] = FMTCSR;
			instructions[2] = DSB;
			instructions[3] = BEQ_MINUS_12;
		} else if (num == FPCFG) {
			/* FPCFG is readonly */
		} else {
			if (num >= FS0 && num <= FS31) { /* single precision */
				instructions[0] = MFSR_DTR(0);
				instructions[1] = FMTSR(0, nds32_reg_sr_index(num));
				instructions[2] = DSB;
				instructions[3] = BEQ_MINUS_12;
			} else if (num >= FD0 && num <= FD31) { /* double precision */
				instructions[0] = MFSR_DTR(0);
				instructions[1] = FMTDR(0, nds32_reg_sr_index(num));
				instructions[2] = DSB;
				instructions[3] = BEQ_MINUS_12;
			}
		}
	} else {
		instructions[0] = MFSR_DTR(0);
		instructions[1] = MTSR(0, nds32_reg_sr_index(num));
		instructions[2] = DSB;
		instructions[3] = BEQ_MINUS_12;
	}

	return aice_execute_dim(coreid, instructions, 4);
}

static int nds32_edm_write_reg(uint32_t coreid, uint32_t num, uint32_t val)
{
	LOG_DEBUG("nds32_edm_write_reg");

	if (num == R0)
		core_info[coreid].r0_backup = val;
	else if (num == R1)
		core_info[coreid].r1_backup = val;
	else if (num == DR42)
		/* As target is halted, OpenOCD will backup DR41/DR42/DR43.
		 * As user wants to read these registers, OpenOCD should return
		 * the backup values, instead of reading the real values.
		 * As user wants to write these registers, OpenOCD should write
		 * to the backup values, instead of writing to real registers. */
		core_info[coreid].edm_ctl_backup = val;
	else if ((core_info[coreid].target_dtr_valid == true) && (num == DR43))
		core_info[coreid].target_dtr_backup = val;
	else
		return aice_write_reg(coreid, num, val);

	return ERROR_OK;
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

static int aice_init_edm_registers(uint32_t coreid, bool clear_dex_use_psw)
{
	/* enable DEH_SEL & MAX_STOP & V3_EDM_MODE & DBGI_MASK */
	uint32_t host_edm_ctl = core_info[coreid].edm_ctl_backup | 0xA000004F;
	if (clear_dex_use_psw)
		/* After entering debug mode, OpenOCD may set
		 * DEX_USE_PSW accidentally through backup value
		 * of target EDM_CTL.
		 * So, clear DEX_USE_PSW by force. */
		host_edm_ctl &= ~(0x40000000);

	LOG_DEBUG("aice_init_edm_registers - EDM_CTL: 0x%08" PRIx32, host_edm_ctl);

	int result = aice_write_edmsr(coreid, NDS_EDM_SR_EDM_CTL, host_edm_ctl);

	return result;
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
	core_info[coreid].core_state = AICE_TARGET_HALTED;

	return ERROR_OK;
}

static int nds32_edm_run(uint32_t coreid)
{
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

	return result;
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

static int nds32_edm_state(uint32_t coreid, enum aice_target_state_s *state)
{
	uint32_t status;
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
			CHECK_RETVAL(aice_backup_edm_registers(coreid));
			CHECK_RETVAL(aice_init_edm_registers(coreid, true));
			CHECK_RETVAL(aice_backup_tmp_registers(coreid));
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
	uint32_t reg = is_v2_edm(coreid) ? IR1 : IR0;
	uint32_t psw;
	CHECK_RETVAL(aice_read_reg(coreid, reg, &psw));
	CHECK_RETVAL(aice_write_reg(coreid, reg, psw | BIT(11)));
	CHECK_RETVAL(nds32_edm_run(coreid));
	int64_t start = timeval_ms();
	enum aice_target_state_s state;
	do {
		CHECK_RETVAL(nds32_edm_state(coreid, &state));
		if (state == AICE_TARGET_HALTED) {
			CHECK_RETVAL(aice_read_reg(coreid, reg, &psw));
			return aice_write_reg(coreid, reg, psw & ~BIT(11));
		}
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
	CHECK_RETVAL(validate_memory_access(address, 4, length / 4));
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS) {
		int retval = nds32_jtag_read_memory(coreid, address, length / 4,
			buffer, core_info[coreid].data_endian);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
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
	CHECK_RETVAL(validate_memory_access(address, 4, length / 4));
	if (core_info[coreid].access_channel == NDS_MEMORY_ACC_BUS) {
		int retval = nds32_jtag_write_memory(coreid, address, length / 4,
			buffer, core_info[coreid].data_endian);
		if (retval != ERROR_NOT_IMPLEMENTED)
			return retval;
	}
	return nds32_edm_write_memory_unit(coreid, address, 4, length / 4, buffer);
}

static int nds32_edm_reset(uint32_t coreid, enum aice_srst_type_s reset)
{
	LOG_ERROR("NDS32 JTAG reset is not implemented; power-cycle or use a board reset script");
	return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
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
	.run = nds32_edm_run,
	.halt = nds32_edm_halt,
	.step = nds32_edm_step,
	.read_reg = nds32_edm_read_reg,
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
	.program_edm = nds32_edm_program_edm,
	.set_command_mode = nds32_edm_command_mode,
	.execute = nds32_edm_execute,
	.set_data_endian = nds32_edm_set_data_endian,
};

const struct aice_port nds32_jtag_port = {
	.name = "jtag",
	.api = &nds32_edm_api,
};
