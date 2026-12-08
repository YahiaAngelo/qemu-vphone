/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Definition of TranslationBlock.
 *  Copyright (c) 2003 Fabrice Bellard
 */

#ifndef EXEC_TRANSLATION_BLOCK_H
#define EXEC_TRANSLATION_BLOCK_H

#include "qemu/atomic.h"
#include "qemu/thread.h"
#include "exec/cpu-common.h"
#include "exec/vaddr.h"

typedef ram_addr_t tb_page_addr_t;
#define TB_PAGE_ADDR_FMT RAM_ADDR_FMT

/*
 * Translation Cache-related fields of a TB.
 * This struct exists just for convenience; we keep track of TB's in a binary
 * search tree, and the only fields needed to compare TB's in the tree are
 * @ptr and @size.
 * Note: the address of search data can be obtained by adding @size to @ptr.
 */
struct tb_tc {
    const void *ptr;    /* pointer to the translated code */
    size_t size;
};

struct TranslationBlock {
    /*
     * Guest PC corresponding to this block.  This must be the true
     * virtual address.  Therefore e.g. x86 stores EIP + CS_BASE, and
     * targets like Arm, MIPS, HP-PA, which reuse low bits for ISA or
     * privilege, must store those bits elsewhere.
     *
     * If CF_PCREL, the opcodes for the TranslationBlock are written
     * such that the TB is associated only with the physical page and
     * may be run in any virtual address context.  In this case, PC
     * must always be taken from ENV in a target-specific manner.
     * Unwind information is taken as offsets from the page, to be
     * deposited into the "current" PC.
     */
    vaddr pc;

    /*
     * Target-specific data associated with the TranslationBlock, e.g.:
     * x86: the original user, the Code Segment virtual base,
     * arm: an extension of tb->flags,
     * s390x: instruction data for EXECUTE,
     * sparc: the next pc of the instruction queue (for delay slots).
     */
    uint64_t cs_base;

    uint32_t flags; /* flags defining in which context the code was generated */
    uint32_t cflags;    /* compile flags */

/* Note that TCG_MAX_INSNS is 512; we validate this match elsewhere. */
#define CF_COUNT_MASK    0x000001ff
#define CF_NO_GOTO_TB    0x00000200 /* Do not chain with goto_tb */
#define CF_NO_GOTO_PTR   0x00000400 /* Do not chain with goto_ptr */
#define CF_SINGLE_STEP   0x00000800 /* gdbstub single-step in effect */
#define CF_MEMI_ONLY     0x00001000 /* Only instrument memory ops */
#define CF_USE_ICOUNT    0x00002000
#define CF_INVALID       0x00004000 /* TB is stale. Set with @jmp_lock held */
#define CF_PARALLEL      0x00008000 /* Generate code for a parallel context */
#define CF_NOIRQ         0x00010000 /* Generate an uninterruptible TB */
#define CF_PCREL         0x00020000 /* Opcodes in TB are PC-relative */
#define CF_BP_PAGE       0x00040000 /* Breakpoint present in code page */
#define CF_CLUSTER_MASK  0xff000000 /* Top 8 bits are cluster ID */
#define CF_CLUSTER_SHIFT 24

    /*
     * Above fields used for comparing
     */

    /* size of target code for this block (1 <= size <= TARGET_PAGE_SIZE) */
    uint16_t size;
    uint16_t icount;

    struct tb_tc tc;

    /*
     * vphone-linux indirect-branch cache (VPHONE_IBC, translate-a64.c): the
     * host address of the guest code at the TB's first instruction, set when
     * the TB is made (0: none, or the TB spans two pages). A branch whose
     * target's code TLB entry translates to this address may enter the TB
     * (its keys aside). Kept on the line of the keys and tc.ptr.
     */
    uintptr_t vphone_host;

    /*
     * Track tb_page_addr_t intervals that intersect this TB.
     * We use a linked list headed in each PageDesc. Within the list, the lsb
     * of the previous pointer tells the index of page_next[], and the
     * list is protected by the PageDesc lock(s).
     */

    uintptr_t page_next[2];
    tb_page_addr_t page_addr[2];

    /* jmp_lock placed here to fill a 4-byte hole. Its documentation is below */
    QemuSpin jmp_lock;

    /* The following data are used to directly call another TB from
     * the code of this one. This can be done either by emitting direct or
     * indirect native jump instructions. These jumps are reset so that the TB
     * just continues its execution. The TB can be linked to another one by
     * setting one of the jump targets (or patching the jump instruction).
     * Slots 0 and 1 are the two exits at a TB's end; vphone-linux adds slots
     * for the side exits of a TB that goes on past conditional branches
     * (VPHONE_LONG_TB, target/arm/tcg/translate-a64.c).
     */
#define TB_JMP_SIDE_SLOTS 3
#define TB_JMP_SLOTS (2 + TB_JMP_SIDE_SLOTS)
#define TB_JMP_TAG_MASK 7
#define TB_JMP_OFFSET_INVALID 0xffff /* indicates no jump generated */
    uint16_t jmp_reset_offset[TB_JMP_SLOTS]; /* offset of original jump target */
    uint16_t jmp_insn_offset[TB_JMP_SLOTS];  /* offset of direct jump insn */
    uintptr_t jmp_target_addr[TB_JMP_SLOTS]; /* target address */

    /*
     * Each TB has a NULL-terminated list (jmp_list_head) of incoming jumps.
     * Each TB can have TB_JMP_SLOTS outgoing jumps, and therefore can be in
     * as many lists. The list entries are kept in jmp_list_next[]. The low
     * bits (TB_JMP_TAG_MASK) of the pointers in these lists encode
     * which of the list entries is to be used in the pointed TB.
     *
     * List traversals are protected by jmp_lock. The destination TB of each
     * outgoing jump is kept in jmp_dest[] so that the appropriate jmp_lock
     * can be acquired from any origin TB.
     *
     * jmp_dest[] are tagged pointers as well. The LSB is set when the TB is
     * being invalidated, so that no further outgoing jumps from it can be set.
     *
     * jmp_lock also protects the CF_INVALID cflag; a jump must not be chained
     * to a destination TB that has CF_INVALID set.
     */
    uintptr_t jmp_list_head;
    uintptr_t jmp_list_next[TB_JMP_SLOTS];
    uintptr_t jmp_dest[TB_JMP_SLOTS];
    /*
     * vphone-linux cross-page links: for a checked exit n, the host address
     * of the destination's code when the exit was linked (0: not linked).
     * The exit's code takes the link only while the destination still
     * translates to it (see gen_goto_tb_checked in translate-a64.c).
     */
    uintptr_t vphone_jmp_host[TB_JMP_SLOTS];
    /*
     * vphone-linux return-address stack (accel/tcg/tb-jmp-cache.h): for a TB
     * that ends in a call whose return address lies in the call's page, the
     * TB that return last went to (NULL: none yet). Written by any CPU's
     * helper_vphone_ras_miss; read by the call's code, which pushes it.
     */
    TranslationBlock *vphone_ret_tb;
    /*
     * vphone-linux indirect-branch cache (VPHONE_IBC): for a TB that ends in
     * BR/BLR/BRAA/BLRAA/..., the TB that branch last went to (NULL: none).
     * Written by any CPU's helper_vphone_ibc_miss; checked at each use.
     */
    TranslationBlock *vphone_ibr_tb;
};

/* The alignment given to TranslationBlock during allocation. */
#define CODE_GEN_ALIGN  16

/* Hide the qatomic_read to make code a little easier on the eyes */
static inline uint32_t tb_cflags(const TranslationBlock *tb)
{
    return qatomic_read(&tb->cflags);
}

bool tcg_cflags_has(CPUState *cpu, uint32_t flags);
void tcg_cflags_set(CPUState *cpu, uint32_t flags);

static inline tb_page_addr_t tb_page_addr0(const TranslationBlock *tb)
{
    return tb->page_addr[0];
}

static inline tb_page_addr_t tb_page_addr1(const TranslationBlock *tb)
{
    return tb->page_addr[1];
}

static inline void tb_set_page_addr0(TranslationBlock *tb,
                                     tb_page_addr_t addr)
{
    tb->page_addr[0] = addr;
}

static inline void tb_set_page_addr1(TranslationBlock *tb,
                                     tb_page_addr_t addr)
{
    tb->page_addr[1] = addr;
}

/* TranslationBlock invalidate API */
void tb_invalidate_phys_range(CPUState *cpu, tb_page_addr_t start,
                              tb_page_addr_t last);

#endif /* EXEC_TRANSLATION_BLOCK_H */
