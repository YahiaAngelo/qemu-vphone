/*
 * Translate a saved machine's code before it runs again.
 *
 * With VPHONE_TB_WARM=FILE, the blocks listed in FILE are translated by several threads when the machine first
 * starts, while its vCPUs still stand: nothing can write to the code meanwhile. A block whose code is not in
 * memory as it was when it was listed is left out, so an old list costs time, never correctness. Blocks the
 * machine translates later are noted in FILE.log, in the same format: append them to FILE for the next start.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/xxhash.h"
#include "qemu/error-report.h"
#include "qemu/rcu.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "exec/target_page.h"
#include "hw/core/cpu.h"
#include "system/ramblock.h"
#include "system/ram_addr.h"
#include "system/runstate.h"
#include "tcg/startup.h"
#include "tcg/tcg.h"
#include "warm.h"

typedef struct {
    uint64_t phys, pc, cs_base;
    uint32_t flags, cflags, hash;
    uint16_t cpu, size;
} WarmEntry;

enum { WARM_THREADS = 12, WARM_CHUNK = 256, LIST_LEN = 2200000 };

int warm_log_fd = -1;
static GMappedFile *list_file;
static const WarmEntry *list;
static size_t list_len, list_next, list_made, listed;

/* 0 for code that must not be translated ahead: GENTER and GEXIT depend on more than the block's flags. */
static uint32_t code_hash(const void *code, unsigned size)
{
    uint32_t h = 0;
    for (unsigned i = 0; i + 4 <= size; i += 4) {
        uint32_t insn = ldl_he_p(code + i);
        if ((insn & ~0x3f) == 0x00201400) {
            return 0;
        }
        h = qemu_xxhash2((uint64_t)h << 32 | insn);
    }
    return h;
}

void warm_log(CPUState *cpu, TranslationBlock *tb, vaddr pc, const void *code)
{
    static __thread WarmEntry buf[64];
    static __thread int n;
    uint32_t hash = code && !(tb->cflags & CF_COUNT_MASK) ? code_hash(code, tb->size) : 0;

    if (!hash) {
        return;
    }
    buf[n++] = (WarmEntry) {
        .phys = tb_page_addr0(tb), .pc = pc, .cs_base = tb->cs_base, .flags = tb->flags,
        .cflags = tb->cflags, .hash = hash, .cpu = cpu->cpu_index, .size = tb->size,
    };
    if (n == ARRAY_SIZE(buf)) {
        n = 0;
        if (qatomic_fetch_add(&listed, ARRAY_SIZE(buf)) > LIST_LEN ||
            write(warm_log_fd, buf, sizeof(buf)) != sizeof(buf)) {
            warm_log_fd = -1;       /* no more: enough, or the disk is full */
        }
    }
}

/* The host address of SIZE bytes of guest RAM at ADDR, or NULL if they are not all in one page of it. */
static void *guest_code(ram_addr_t addr, unsigned size)
{
    RAMBlock *b;

    if (!size || (addr & ~TARGET_PAGE_MASK) + size > TARGET_PAGE_SIZE) {
        return NULL;
    }
    RAMBLOCK_FOREACH(b) {
        if (addr >= b->offset && addr - b->offset + size <= b->used_length) {
            return b->host ? b->host + (addr - b->offset) : NULL;
        }
    }
    return NULL;
}

static void *warm_thread(void *arg)
{
    size_t i, made = 0;

    rcu_register_thread();
    tcg_register_thread();
    rcu_read_lock();
    /* A full code buffer is emptied by a vCPU, which this is not: stay well away from that. */
    while ((i = qatomic_fetch_add(&list_next, WARM_CHUNK)) < list_len &&
           tcg_code_size() < tcg_code_capacity() / 4 * 3) {
        for (size_t end = MIN(i + WARM_CHUNK, list_len); i < end; i++) {
            const WarmEntry *e = &list[i];
            void *code = guest_code(e->phys, e->size);
            CPUState *cpu = qemu_get_cpu(e->cpu);

            if (code && cpu && (e->cflags & CF_PCREL) && code_hash(code, e->size) == e->hash) {
                tb_gen_code_at(cpu, (TCGTBCPUState) {
                    .pc = e->pc, .cs_base = e->cs_base, .flags = e->flags, .cflags = e->cflags,
                }, e->phys, code);
                made++;
            }
        }
    }
    rcu_read_unlock();
    qatomic_add(&list_made, made);
    rcu_unregister_thread();
    return NULL;
}

static void warm_start(void *opaque, bool running, RunState state)
{
    QemuThread t[WARM_THREADS];
    int64_t start = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);

    if (!running || !list) {
        return;
    }
    for (int i = 0; i < WARM_THREADS; i++) {
        qemu_thread_create(&t[i], "tb-warm", warm_thread, NULL, QEMU_THREAD_JOINABLE);
    }
    for (int i = 0; i < WARM_THREADS; i++) {
        qemu_thread_join(&t[i]);
    }
    info_report("translated %zu of %zu listed blocks in %.1f s, %zu MB", list_made, list_len,
                (qemu_clock_get_ms(QEMU_CLOCK_REALTIME) - start) / 1e3, tcg_code_size() >> 20);
    list = NULL;
    g_mapped_file_unref(list_file);
}

unsigned warm_init(void)
{
    const char *path = getenv("VPHONE_TB_WARM");
    g_autofree char *log = NULL;

    if (!path || !*path) {
        return 0;
    }
    list_file = g_mapped_file_new(path, false, NULL);
    if (list_file) {
        list = (const WarmEntry *)g_mapped_file_get_contents(list_file);
        list_len = g_mapped_file_get_length(list_file) / sizeof(WarmEntry);
        listed = list_len;
        qemu_add_vm_change_state_handler(warm_start, NULL);
    }
    log = g_strconcat(path, ".log", NULL);
    warm_log_fd = open(log, O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
    if (warm_log_fd < 0) {
        warn_report("VPHONE_TB_WARM: %s: %s", log, strerror(errno));
    }
    return list ? WARM_THREADS : 0;
}
