/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef OPENOCD_TARGET_NDS32_JTAG_H
#define OPENOCD_TARGET_NDS32_JTAG_H

#include "nds32_aice.h"

int nds32_jtag_read_memory(uint32_t coreid, uint32_t address,
		uint32_t count, uint8_t *buffer, enum aice_target_endian endian);
int nds32_jtag_write_memory(uint32_t coreid, uint32_t address,
		uint32_t count, const uint8_t *buffer, enum aice_target_endian endian);
int nds32_jtag_edmx_execute(uint32_t coreid,
		const uint8_t *operations, uint8_t operations_size, uint8_t operation_count,
		uint32_t stop_mask, uint8_t *output, uint8_t output_capacity,
		uint8_t *output_size, uint8_t *completed_operations,
		uint8_t *completed_iterations, uint8_t *failed_phase,
		uint8_t *final_ir, uint32_t *condition);
int nds32_jtag_edmx_execute_batch(uint32_t coreid,
		struct nds32_edm_request *requests, unsigned int request_count);
int nds32_jtag_attach(struct target *target);
void nds32_jtag_detach(struct target *target);
int nds32_jtag_identify(uint32_t coreid);
int nds32_jtag_edm_init(uint32_t coreid);
int nds32_jtag_edm_quit(uint32_t coreid);
extern const struct aice_port nds32_jtag_port;
int aice_read_misc(uint32_t coreid, uint32_t address, uint32_t *value);
int aice_write_misc(uint32_t coreid, uint32_t address, uint32_t value);
int aice_read_edmsr(uint32_t coreid, uint32_t address, uint32_t *value);
int aice_write_edmsr(uint32_t coreid, uint32_t address, uint32_t value);
int aice_read_dtr(uint32_t coreid, uint32_t *value);
int aice_write_dtr(uint32_t coreid, uint32_t value);
int aice_write_dim(uint32_t coreid, uint32_t *words, uint8_t count);
int aice_do_execute(uint32_t coreid);
int aice_read_mem_b(uint32_t coreid, uint32_t address, uint32_t *value);
int aice_read_mem_h(uint32_t coreid, uint32_t address, uint32_t *value);
int aice_read_mem(uint32_t coreid, uint32_t address, uint32_t *value);
int aice_write_mem_b(uint32_t coreid, uint32_t address, uint32_t value);
int aice_write_mem_h(uint32_t coreid, uint32_t address, uint32_t value);
int aice_write_mem(uint32_t coreid, uint32_t address, uint32_t value);
#endif
