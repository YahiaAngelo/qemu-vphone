/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef ACCEL_TCG_WARM_H
#define ACCEL_TCG_WARM_H

#include "exec/translation-block.h"
#include "accel/tcg/tb-cpu-state.h"

extern int warm_log_fd;
void warm_log(CPUState *cpu, TranslationBlock *tb, vaddr pc, const void *code);

/* Reads the settings; returns how many translating threads there will be besides the vCPUs. */
unsigned warm_init(void);

TranslationBlock *tb_gen_code_at(CPUState *cpu, TCGTBCPUState s, tb_page_addr_t phys_pc, void *host_pc);

#endif
