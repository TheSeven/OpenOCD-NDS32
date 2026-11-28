/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "config.h"
#include <assert.h>
#include "target/nds32.c"

int debug_level = LOG_LVL_SILENT;
static unsigned int probes;

void log_printf_lf(enum log_levels level, const char *file, unsigned int line,
		const char *function, const char *format, ...)
{
}

int nds32_probe_tlb(struct nds32 *nds32, const target_addr_t address, target_addr_t *physical)
{
	probes++;
	*physical = 0x12345000;
	return ERROR_OK;
}

int nds32_walk_page_table(struct nds32 *nds32, const target_addr_t address,
		target_addr_t *physical)
{
	assert(false);
	return ERROR_FAIL;
}

int main(void)
{
	struct nds32 nds32 = {0};
	struct target target = {.arch_info = &nds32, .state = TARGET_HALTED};
	target_addr_t physical;
	bool enabled;
	nds32.memory.address_translation = true;
	for (unsigned int protection = 0; protection < 2; protection++) {
		nds32.mmu_config.memory_protection = protection;
		assert(nds32_mmu(&target, &enabled) == ERROR_OK && !enabled);
		assert(nds32_virtual_to_physical(&target, 0x20000000, &physical) == ERROR_OK);
		assert(physical == 0x20000000 && probes == 0);
	}
	nds32.mmu_config.memory_protection = 2;
	assert(nds32_mmu(&target, &enabled) == ERROR_OK && enabled);
	assert(nds32_virtual_to_physical(&target, 0x20000000, &physical) == ERROR_OK);
	assert(physical == 0x12345000 && probes == 1);
	nds32.memory.address_translation = false;
	assert(nds32_mmu(&target, &enabled) == ERROR_OK && !enabled);
	assert(nds32_virtual_to_physical(&target, 0x20000000, &physical) == ERROR_OK);
	assert(physical == 0x20000000 && probes == 1);
	return 0;
}
