/*
 * Generic intermediate code generation.
 *
 * Copyright (C) 2016-2017 Lluís Vilanova <vilanova@ac.upc.edu>
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "accel/tcg/cpu-ldst-common.h"
#include "accel/tcg/cpu-mmu-index.h"
#include "exec/target_page.h"
#include "exec/translator.h"
#include "exec/tcg-handoff-code.h"
#ifdef CONFIG_USER_ONLY
#include "gdbstub/user.h"
#endif
#include "exec/plugin-gen.h"
#include "tcg/tcg-op-common.h"
#include "internal-common.h"
#include "disas/disas.h"
#include "tb-internal.h"
#include "tb-hash.h"
#include "tb-jmp-cache.h"

static void handoff_record_code(DisasContextBase *db, vaddr pc,
                                const void *data, size_t length)
{
    if (unlikely(db->tb->cflags & CF_HANDOFF_GUARD)) {
        TcgHandoffCode *code = tcg_handoff_code(db->tb);
        const uint8_t *bytes = data;
        uint64_t offset = pc - db->pc_first;

        if (offset > TCG_HANDOFF_CODE_LIMIT ||
            length > TCG_HANDOFF_CODE_LIMIT - offset) {
            code->consistent = false;
            return;
        }
        for (size_t i = 0; i < length; i++) {
            size_t at = offset + i;
            uint8_t mask = 1u << (at & 7);
            if ((code->fetched[at / 8] & mask) &&
                code->bytes[at] != bytes[i]) {
                code->consistent = false;
            }
            code->bytes[at] = bytes[i];
            code->fetched[at / 8] |= mask;
        }
    }
}

static void handoff_finish_code(TranslationBlock *tb)
{
    if (unlikely(tb->cflags & CF_HANDOFF_GUARD)) {
        TcgHandoffCode *code = tcg_handoff_code(tb);
        if (tb->size > TCG_HANDOFF_CODE_LIMIT) {
            code->consistent = false;
            return;
        }
        for (size_t i = 0; i < tb->size; i++) {
            if (!(code->fetched[i / 8] & (1u << (i & 7)))) {
                code->consistent = false;
                break;
            }
        }
        code->length = tb->size;
    }
}

#ifndef CONFIG_USER_ONLY
static void set_can_do_io(DisasContextBase *db, bool val)
{
    QEMU_BUILD_BUG_ON(sizeof_field(CPUState, neg.can_do_io) != 1);
    tcg_gen_st8_i32(tcg_constant_i32(val), tcg_env,
                    offsetof(CPUState, neg.can_do_io) - sizeof(CPUState));
}
#endif

bool translator_io_start(DisasContextBase *db)
{
    /*
     * Ensure that this instruction will be the last in the TB.
     * The target may override this to something more forceful.
     */
    if (db->is_jmp == DISAS_NEXT) {
        db->is_jmp = DISAS_TOO_MANY;
    }
    return true;
}

static TCGOp *gen_tb_start(DisasContextBase *db, uint32_t cflags)
{
    TCGv_i32 count = NULL;
    TCGOp *icount_start_insn = NULL;

    if ((cflags & CF_USE_ICOUNT) || !(cflags & CF_NOIRQ)) {
        count = tcg_temp_new_i32();
        tcg_gen_ld_i32(count, tcg_env,
                       offsetof(CPUState, neg.icount_decr.u32) -
                       sizeof(CPUState));
    }

    if (cflags & CF_USE_ICOUNT) {
        /*
         * We emit a sub with a dummy immediate argument. Keep the insn index
         * of the sub so that we later (when we know the actual insn count)
         * can update the argument with the actual insn count.
         */
        tcg_gen_sub_i32(count, count, tcg_constant_i32(0));
        icount_start_insn = tcg_last_op();
    }

    /*
     * Emit the check against icount_decr.u32 to see if we should exit
     * unless we suppress the check with CF_NOIRQ. If we are using
     * icount and have suppressed interruption the higher level code
     * should have ensured we don't run more instructions than the
     * budget.
     */
    if (cflags & CF_NOIRQ) {
        tcg_ctx->exitreq_label = NULL;
    } else {
        tcg_ctx->exitreq_label = gen_new_label();
        tcg_gen_brcondi_i32(TCG_COND_LT, count, 0, tcg_ctx->exitreq_label);
    }

    if (cflags & CF_USE_ICOUNT) {
        tcg_gen_st16_i32(count, tcg_env,
                         offsetof(CPUState, neg.icount_decr.u16.low) -
                         sizeof(CPUState));
    }

    return icount_start_insn;
}

static void gen_tb_end(const TranslationBlock *tb, uint32_t cflags,
                       TCGOp *icount_start_insn, int num_insns)
{
    if (cflags & CF_USE_ICOUNT) {
        /*
         * Update the num_insn immediate parameter now that we know
         * the actual insn count.
         */
        tcg_set_insn_param(icount_start_insn, 2,
                           tcgv_i32_arg(tcg_constant_i32(num_insns)));
    }

    if (tcg_ctx->exitreq_label) {
        gen_set_label(tcg_ctx->exitreq_label);
        tcg_gen_exit_tb(tb, TB_EXIT_REQUESTED);
    }
}

bool translator_is_same_page(const DisasContextBase *db, vaddr addr)
{
    return ((addr ^ db->pc_first) & TARGET_PAGE_MASK) == 0;
}

/*
 * Whether a direct jump may be chained to a destination outside the page
 * the TB started in.
 *
 * In user-only mode there are no page tables.  Every mmap, mprotect and
 * munmap goes through page_set_flags(), which calls tb_invalidate_phys_range()
 * whenever a change in flags so warrants, and tb_phys_invalidate() unlinks
 * incoming jumps.  A cross-page link is therefore broken whenever the
 * destination page's permissions change.
 *
 * What the same-page rule also provides is that execution cannot enter a page
 * without a TB lookup, and so without check_for_breakpoints(), which is what
 * makes a breakpoint set after a block was translated take effect.  Nothing
 * invalidates on breakpoint insertion, so a link established beforehand would
 * jump straight over it.  In user-only mode breakpoints only ever come from
 * gdb -- BP_CPU is g_assert_not_reached() there and the guest has no way to
 * ask for one -- and gdb has to be requested with -g before the first block
 * is translated, so a run that has no gdbstub can never acquire a breakpoint.
 */
static bool use_cross_page_goto_tb(void)
{
#ifdef CONFIG_USER_ONLY
    return !gdb_may_set_breakpoints();
#else
    return false;
#endif
}

bool translator_use_goto_tb(DisasContextBase *db, vaddr dest)
{
    /* Suppress goto_tb if requested. */
    if (tb_cflags(db->tb) & CF_NO_GOTO_TB) {
        return false;
    }

    /* Check for the dest on the same page as the start of the TB.  */
    return use_cross_page_goto_tb() || translator_is_same_page(db, dest);
}

#ifdef CONFIG_USER_ONLY
void translator_lookup_and_goto_ptr(DisasContextBase *db, TCGv_i64 pc)
{
    tcg_gen_lookup_and_goto_ptr();
}
void translator_lookup_and_goto_ptr_flags(DisasContextBase *db, TCGv_i64 pc,
                                          uint64_t cs_base, TCGv_i32 flags)
{
    tcg_gen_lookup_and_goto_ptr();
}
#else
/*
 * helper_lookup_tb_ptr's jump cache probe, inline: hash @pc, and if the
 * entry holds a live TB for it with this TB's cs_base, flags and cflags,
 * jump straight to it; otherwise call the helper as before.  Returns and
 * other indirect branches take this path on every execution, and the
 * helper call costs far more than the probe.
 *
 * Only for exits where get_tb_cpu_state() still returns this TB's
 * cs_base and flags, and only for TBs with ordinary cflags, which is what
 * curr_cflags() returns while such TBs run: anything unusual (icount,
 * single-stepping, breakpoints on the page, plugins, exec logging) keeps
 * the helper, which handles it.
 */
/* QEMU_TB_INLINE=0 always calls helper_lookup_tb_ptr (for A/B tests). */
static bool tb_inline_lookup_on(void)
{
    static int on = -1;

    if (on < 0) {
        const char *e = getenv("QEMU_TB_INLINE");
        on = !(e && e[0] == '0');
    }
    return on;
}

void translator_lookup_and_goto_ptr(DisasContextBase *db, TCGv_i64 pc)
{
    TranslationBlock *tb = db->tb;
    uint32_t cf = tb_cflags(tb);
    const size_t esz = sizeof(((CPUJumpCache *)0)->array[0]);
    TCGLabel *miss;
    TCGv_i64 h, t;
    TCGv_ptr jc, e, next;
    TCGv_i32 a, b;

    if ((cf & (CF_COUNT_MASK | CF_NO_GOTO_TB | CF_NO_GOTO_PTR | CF_SINGLE_STEP |
               CF_MEMI_ONLY | CF_USE_ICOUNT | CF_NOIRQ | CF_PCREL |
               CF_BP_PAGE | CF_STEP_ATOMIC)) ||
        db->plugin_enabled || qemu_loglevel_mask(CPU_LOG_TB_CPU | CPU_LOG_EXEC) ||
        !tb_inline_lookup_on()) {
        tcg_gen_lookup_and_goto_ptr();
        return;
    }

    miss = gen_new_label();
    h = tcg_temp_new_i64();
    t = tcg_temp_new_i64();
    jc = tcg_temp_new_ptr();
    e = tcg_temp_new_ptr();
    next = tcg_temp_new_ptr();
    a = tcg_temp_new_i32();
    b = tcg_temp_new_i32();

    /* tb_jmp_cache_hash_func(pc) * esz */
    tcg_gen_shri_i64(t, pc, TARGET_PAGE_BITS - TB_JMP_PAGE_BITS);
    tcg_gen_xor_i64(t, t, pc);
    tcg_gen_shri_i64(h, t, TARGET_PAGE_BITS - TB_JMP_PAGE_BITS);
    tcg_gen_andi_i64(h, h, TB_JMP_PAGE_MASK);
    tcg_gen_andi_i64(t, t, TB_JMP_ADDR_MASK);
    tcg_gen_or_i64(h, h, t);
    tcg_gen_muli_i64(h, h, esz);

    tcg_gen_ld_ptr(jc, tcg_env, offsetof(CPUState, tb_jmp_cache) -
                                sizeof(CPUState));
    tcg_gen_trunc_i64_ptr(e, h);
    tcg_gen_add_ptr(e, e, jc);

    tcg_gen_ld_ptr(next, e, offsetof(CPUJumpCache, array[0].tb));
    tcg_gen_brcondi_ptr(TCG_COND_EQ, next, 0, miss);
    tcg_gen_ld_i64(t, e, offsetof(CPUJumpCache, array[0].pc));
    tcg_gen_brcond_i64(TCG_COND_NE, t, pc, miss);
    tcg_gen_ld_i32(a, e, offsetof(CPUJumpCache, array[0].gen));
    tcg_gen_ld_i32(b, jc, offsetof(CPUJumpCache, gen));
    tcg_gen_brcond_i32(TCG_COND_NE, a, b, miss);
    tcg_gen_ld_i32(a, e, offsetof(CPUJumpCache, array[0].ctx));
    tcg_gen_ld_i32(b, jc, offsetof(CPUJumpCache, ctx));
    tcg_gen_brcond_i32(TCG_COND_NE, a, b, miss);
    tcg_gen_ld_i64(t, next, offsetof(TranslationBlock, cs_base));
    tcg_gen_brcondi_i64(TCG_COND_NE, t, tb->cs_base, miss);
    tcg_gen_ld_i32(a, next, offsetof(TranslationBlock, flags));
    tcg_gen_brcondi_i32(TCG_COND_NE, a, tb->flags, miss);
    tcg_gen_ld_i32(a, next, offsetof(TranslationBlock, cflags));
    tcg_gen_brcondi_i32(TCG_COND_NE, a, cf, miss);
    tcg_gen_ld_ptr(next, next, offsetof(TranslationBlock, tc.ptr));
    tcg_gen_goto_ptr(next);

    gen_set_label(miss);
    tcg_gen_lookup_and_goto_ptr();
}
/*
 * Like translator_lookup_and_goto_ptr(), for targets whose TB flags change
 * inside a TB (x86): the caller computes the CPU's current @flags and
 * passes the constant @cs_base the CPU will have.  CF_PCREL is allowed, the
 * entry's pc is the full pc either way.  Additionally falls back to the
 * helper at run time while the vCPU has any breakpoint, which the helper
 * checks before it enters the target block.
 * (Derived from VirtualIntelMac's gen_cached_indirect_jump.)
 */
void translator_lookup_and_goto_ptr_flags(DisasContextBase *db, TCGv_i64 pc,
                                          uint64_t cs_base, TCGv_i32 flags)
{
    TranslationBlock *tb = db->tb;
    uint32_t cf = tb_cflags(tb);
    const size_t esz = sizeof(((CPUJumpCache *)0)->array[0]);
    /* CPUState comes right before env in every ArchCPU. */
    const ptrdiff_t cpu_off = -(ptrdiff_t)sizeof(CPUState);
    TCGLabel *miss;
    TCGv_i64 h, t;
    TCGv_ptr jc, e, next;
    TCGv_i32 a, b;

    if ((cf & (CF_COUNT_MASK | CF_NO_GOTO_TB | CF_NO_GOTO_PTR | CF_SINGLE_STEP |
               CF_MEMI_ONLY | CF_USE_ICOUNT | CF_NOIRQ | CF_BP_PAGE |
               CF_STEP_ATOMIC)) ||
        db->plugin_enabled || qemu_loglevel_mask(CPU_LOG_TB_CPU | CPU_LOG_EXEC)) {
        tcg_gen_lookup_and_goto_ptr();
        return;
    }

    miss = gen_new_label();
    h = tcg_temp_new_i64();
    t = tcg_temp_new_i64();
    jc = tcg_temp_new_ptr();
    e = tcg_temp_new_ptr();
    next = tcg_temp_new_ptr();
    a = tcg_temp_new_i32();
    b = tcg_temp_new_i32();

    tcg_gen_ld_ptr(next, tcg_env,
                   cpu_off + offsetof(CPUState, breakpoints.tqh_first));
    tcg_gen_brcondi_ptr(TCG_COND_NE, next, 0, miss);

    /* tb_jmp_cache_hash_func(pc) * esz */
    tcg_gen_shri_i64(t, pc, TARGET_PAGE_BITS - TB_JMP_PAGE_BITS);
    tcg_gen_xor_i64(t, t, pc);
    tcg_gen_shri_i64(h, t, TARGET_PAGE_BITS - TB_JMP_PAGE_BITS);
    tcg_gen_andi_i64(h, h, TB_JMP_PAGE_MASK);
    tcg_gen_andi_i64(t, t, TB_JMP_ADDR_MASK);
    tcg_gen_or_i64(h, h, t);
    tcg_gen_muli_i64(h, h, esz);

    tcg_gen_ld_ptr(jc, tcg_env,
                   cpu_off + offsetof(CPUState, tb_jmp_cache));
    tcg_gen_trunc_i64_ptr(e, h);
    tcg_gen_add_ptr(e, e, jc);

    tcg_gen_ld_ptr(next, e, offsetof(CPUJumpCache, array[0].tb));
    tcg_gen_brcondi_ptr(TCG_COND_EQ, next, 0, miss);
    tcg_gen_ld_i32(a, e, offsetof(CPUJumpCache, array[0].gen));
    tcg_gen_ld_i32(b, jc, offsetof(CPUJumpCache, gen));
    tcg_gen_brcond_i32(TCG_COND_NE, a, b, miss);
    tcg_gen_ld_i32(a, e, offsetof(CPUJumpCache, array[0].ctx));
    tcg_gen_ld_i32(b, jc, offsetof(CPUJumpCache, ctx));
    tcg_gen_brcond_i32(TCG_COND_NE, a, b, miss);
    tcg_gen_ld_i64(t, e, offsetof(CPUJumpCache, array[0].pc));
    tcg_gen_brcond_i64(TCG_COND_NE, t, pc, miss);
    tcg_gen_ld_i64(t, next, offsetof(TranslationBlock, cs_base));
    tcg_gen_brcondi_i64(TCG_COND_NE, t, cs_base, miss);
    tcg_gen_ld_i32(a, next, offsetof(TranslationBlock, flags));
    tcg_gen_brcond_i32(TCG_COND_NE, a, flags, miss);
    /* The cflags the helper would use: an ordinary vCPU's tcg_cflags. */
    tcg_gen_ld_i32(a, next, offsetof(TranslationBlock, cflags));
    tcg_gen_ld_i32(b, tcg_env, cpu_off + offsetof(CPUState, tcg_cflags));
    tcg_gen_brcond_i32(TCG_COND_NE, a, b, miss);
    tcg_gen_ld_ptr(next, next, offsetof(TranslationBlock, tc.ptr));
    tcg_gen_goto_ptr(next);

    gen_set_label(miss);
    tcg_gen_lookup_and_goto_ptr();
}
#endif /* CONFIG_USER_ONLY */

void translator_loop(CPUState *cpu, TranslationBlock *tb, int *max_insns,
                     vaddr pc, void *host_pc, const TranslatorOps *ops,
                     DisasContextBase *db, TCGType addr_type)
{
    uint32_t cflags = tb_cflags(tb);
    TCGOp *icount_start_insn;
    bool plugin_enabled;
#ifndef CONFIG_USER_ONLY
    TCGOp *first_insn_start = NULL;
#endif

    tcg_ctx->addr_type = addr_type;

    /* Initialize DisasContext */
    db->tb = tb;
    db->pc_first = pc;
    db->pc_next = pc;
    db->pc_second_page = -1;
    db->is_jmp = DISAS_NEXT;
    db->num_insns = 0;
    db->max_insns = *max_insns;
    db->insn_start = NULL;
    db->fake_insn = false;
    db->host_addr[0] = host_pc;
    db->host_addr[1] = NULL;
    db->record_start = 0;
    db->record_len = 0;
    db->code_mmuidx = cpu_mmu_index(cpu, true);

    ops->init_disas_context(db, cpu);
    tcg_debug_assert(db->is_jmp == DISAS_NEXT);  /* no early exit */

    /* Start translating.  */
    icount_start_insn = gen_tb_start(db, cflags);
    ops->tb_start(db, cpu);
    tcg_debug_assert(db->is_jmp == DISAS_NEXT);  /* no early exit */

    plugin_enabled = plugin_gen_tb_start(cpu, db);
    db->plugin_enabled = plugin_enabled;

    while (true) {
        *max_insns = ++db->num_insns;
        ops->insn_start(db, cpu);
        db->insn_start = tcg_last_op();
#ifndef CONFIG_USER_ONLY
        if (first_insn_start == NULL) {
            first_insn_start = db->insn_start;
        }
#endif
        tcg_debug_assert(db->is_jmp == DISAS_NEXT);  /* no early exit */

        if (plugin_enabled) {
            plugin_gen_insn_start(cpu, db);
        }

        /*
         * Disassemble one instruction.  The translate_insn hook should
         * update db->pc_next and db->is_jmp to indicate what should be
         * done next -- either exiting this loop or locate the start of
         * the next instruction.
         */
        ops->translate_insn(db, cpu);

        /*
         * We can't instrument after instructions that change control
         * flow although this only really affects post-load operations.
         *
         * Calling plugin_gen_insn_end() before we possibly stop translation
         * is important. Even if this ends up as dead code, plugin generation
         * needs to see a matching plugin_gen_insn_{start,end}() pair in order
         * to accurately track instrumented helpers that might access memory.
         */
        if (plugin_enabled) {
            plugin_gen_insn_end();
        }

        /* Stop translation if translate_insn so indicated.  */
        if (db->is_jmp != DISAS_NEXT) {
            break;
        }

        /* Stop translation if the output buffer is full,
           or we have executed all of the allowed instructions.  */
        if (tcg_op_buf_full() || db->num_insns >= db->max_insns) {
            db->is_jmp = DISAS_TOO_MANY;
            break;
        }
    }

    /* Emit code to exit the TB, as indicated by db->is_jmp.  */
    ops->tb_stop(db, cpu);
    gen_tb_end(tb, cflags, icount_start_insn, db->num_insns);

#ifndef CONFIG_USER_ONLY
    /*
     * Manage can_do_io for the translation block: set to false before
     * the first insn and set to true before the last insn.
     *
     * Nothing reads can_do_io in user-only builds.  There is no MMIO
     * there, and every reader (cputlb.c, watchpoint.c, icount) is in
     * system_ss, so skip the two stores per TB entirely.
     */
    if (db->num_insns == 1) {
        tcg_debug_assert(first_insn_start == db->insn_start);
    } else {
        tcg_debug_assert(first_insn_start != db->insn_start);
        tcg_ctx->emit_before_op = first_insn_start;
        set_can_do_io(db, false);
    }
    tcg_ctx->emit_before_op = db->insn_start;
    set_can_do_io(db, true);
    tcg_ctx->emit_before_op = NULL;
#endif

    /* May be used by disas_log or plugin callbacks. */
    tb->size = db->pc_next - db->pc_first;
    tb->icount = db->num_insns;
    handoff_finish_code(tb);

    if (plugin_enabled) {
        plugin_gen_tb_end(cpu, db->num_insns);
    }

    if (qemu_loglevel_mask(CPU_LOG_TB_IN_ASM)
        && qemu_log_in_addr_range(db->pc_first)) {
        FILE *logfile = qemu_log_trylock();
        if (logfile) {
            fprintf(logfile, "----------------\n");

            if (!ops->disas_log ||
                !ops->disas_log(db, cpu, logfile)) {
                fprintf(logfile, "IN: %s\n", lookup_symbol(db->pc_first));
                target_disas(logfile, cpu, db);
            }
            fprintf(logfile, "\n");
            qemu_log_unlock(logfile);
        }
    }
}

static bool translator_ld(CPUArchState *env, DisasContextBase *db,
                          void *dest, vaddr pc, size_t len)
{
    TranslationBlock *tb = db->tb;
    vaddr last = pc + len - 1;
    void *host;
    vaddr base;

    /* Use slow path if first page is MMIO. */
    if (unlikely(tb_page_addr0(tb) == -1)) {
        /* We capped translation with first page MMIO in tb_gen_code. */
        tcg_debug_assert(db->max_insns == 1);
        return false;
    }

    host = db->host_addr[0];
    base = db->pc_first;

    if (likely(((base ^ last) & TARGET_PAGE_MASK) == 0)) {
        /* Entire read is from the first page. */
        goto do_read;
    }

    if (unlikely(((base ^ pc) & TARGET_PAGE_MASK) == 0)) {
        /*
         * Read begins on the first page and extends to the second.
         * The unaligned read is never atomic.
         */
        size_t len0 = -(pc | TARGET_PAGE_MASK);
        memcpy(dest, host + (pc - base), len0);
        pc += len0;
        dest += len0;
        len -= len0;
    }

    /*
     * The read must conclude on the second page and not extend to a third.
     *
     * TODO: This doesn't handle address space wraparound properly for
     * multi-byte reads, as we don't know the size of the address space here.
     * But if the target translator wraps pc to 0 itself, and issues aligned
     * reads, then this can work.
     */
    if (db->pc_second_page == -1) {
        db->pc_second_page = pc & TARGET_PAGE_MASK;
    } else {
        assert((pc & TARGET_PAGE_MASK) == db->pc_second_page);
    }
    assert((last & TARGET_PAGE_MASK) == db->pc_second_page);
    base = db->pc_second_page;
    host = db->host_addr[1];

    if (host == NULL) {
        tb_page_addr_t page0, old_page1, new_page1;

        new_page1 = get_page_addr_code_hostp(env, base, &db->host_addr[1]);

        /*
         * If the second page is MMIO, treat as if the first page
         * was MMIO as well, so that we do not cache the TB.
         */
        if (unlikely(new_page1 == -1)) {
            tb_unlock_pages(tb);
            tb_set_page_addr0(tb, -1);
            /* Require that this be the final insn. */
            db->max_insns = db->num_insns;
            return false;
        }

        /*
         * If this is not the first time around, and page1 matches,
         * then we already have the page locked.  Alternately, we're
         * not doing anything to prevent the PTE from changing, so
         * we might wind up with a different page, requiring us to
         * re-do the locking.
         */
        old_page1 = tb_page_addr1(tb);
        if (likely(new_page1 != old_page1)) {
            page0 = tb_page_addr0(tb);
            if (unlikely(old_page1 != -1)) {
                tb_unlock_page1(page0, old_page1);
            }
            tb_set_page_addr1(tb, new_page1);
            tb_lock_page1(page0, new_page1);
        }
        host = db->host_addr[1];
    }

 do_read:
    /*
     * Assume aligned reads should be atomic, if possible.
     * We're not in a position to jump out with EXCP_ATOMIC.
     */
    host += pc - base;
    switch (len) {
    case 2:
        if (QEMU_IS_ALIGNED(pc, 2)) {
            uint16_t t = qatomic_read((uint16_t *)host);
            stw_he_p(dest, t);
            return true;
        }
        break;
    case 4:
        if (QEMU_IS_ALIGNED(pc, 4)) {
            uint32_t t = qatomic_read((uint32_t *)host);
            stl_he_p(dest, t);
            return true;
        }
        break;
    case 8:
        if (QEMU_IS_ALIGNED(pc, 8)) {
            uint64_t t = qatomic_read((uint64_t *)host);
            stq_he_p(dest, t);
            return true;
        }
        break;
    }
    /* Unaligned or partial read from the second page is not atomic. */
    memcpy(dest, host, len);
    return true;
}

static void record_save(DisasContextBase *db, vaddr pc,
                        const void *from, int size)
{
    int offset;

    /*
     * In translator_ld, we verified that we touched no more than 2 pages,
     * but we did not verify that they were virtually contiguous.
     * Here, reimagine the two pages as virtually contiguous.
     */
    if (likely(((db->pc_first ^ pc) & TARGET_PAGE_MASK) == 0)) {
        /* first page */
        /* Do not record probes before the start of TB. */
        if (pc < db->pc_first) {
            return;
        }
        offset = pc - db->pc_first;
    } else {
        int first_page_end_offset = -(db->pc_first | TARGET_PAGE_MASK);
        assert(db->pc_second_page != -1);
        assert((pc & TARGET_PAGE_MASK) == db->pc_second_page);
        offset = pc - db->pc_second_page + first_page_end_offset;
    }

    /*
     * Either the first or second page may be I/O.  If it is the second,
     * then the first byte we need to record will be at a non-zero offset.
     * In either case, we should not need to record but a single insn.
     *
     * A read may re-read bytes that are already recorded: a target may
     * fetch a whole aligned word to decode an insn (e.g. riscv Ziccif),
     * then probe the following insn, which lies within that same word.
     * Such a read extends the record only by the bytes past its end.
     */
    if (db->record_len == 0) {
        db->record_start = offset;
        db->record_len = size;
    } else {
        int end = offset - db->record_start + size;

        assert(offset >= db->record_start);
        assert(offset <= db->record_start + db->record_len);
        assert(end <= sizeof(db->record));
        db->record_len = MAX(db->record_len, end);
    }

    memcpy(db->record + (offset - db->record_start), from, size);
}

size_t translator_st_len(const DisasContextBase *db)
{
    return db->fake_insn ? db->record_len : db->tb->size;
}

bool translator_st(const DisasContextBase *db, void *dest,
                   vaddr addr, size_t len)
{
    size_t offset, offset_end;

    if (addr < db->pc_first) {
        return false;
    }
    offset = addr - db->pc_first;
    offset_end = offset + len;
    if (offset_end > translator_st_len(db)) {
        return false;
    }

    if (!db->fake_insn) {
        size_t offset_page1 = -(db->pc_first | TARGET_PAGE_MASK);

        /* Get all the bytes from the first page. */
        if (db->host_addr[0]) {
            if (offset_end <= offset_page1) {
                memcpy(dest, db->host_addr[0] + offset, len);
                return true;
            }
            if (offset < offset_page1) {
                size_t len0 = offset_page1 - offset;
                memcpy(dest, db->host_addr[0] + offset, len0);
                offset += len0;
                dest += len0;
            }
        }

        /* Get any bytes from the second page. */
        if (db->host_addr[1] && offset >= offset_page1) {
            memcpy(dest, db->host_addr[1] + (offset - offset_page1),
                   offset_end - offset);
            return true;
        }
    }

    /* Else get recorded bytes. */
    if (db->record_len != 0 &&
        offset >= db->record_start &&
        offset_end <= db->record_start + db->record_len) {
        memcpy(dest, db->record + (offset - db->record_start),
               offset_end - offset);
        return true;
    }
    return false;
}

uint8_t translator_ldub(CPUArchState *env, DisasContextBase *db, vaddr pc)
{
    uint8_t val;

    if (!translator_ld(env, db, &val, pc, sizeof(val))) {
        MemOpIdx oi = make_memop_idx(MO_UB, db->code_mmuidx);
        val = cpu_ldb_code_mmu(env, pc, oi, 0);
        record_save(db, pc, &val, sizeof(val));
    }
    handoff_record_code(db, pc, &val, sizeof(val));
    return val;
}

uint16_t translator_lduw_end(CPUArchState *env, DisasContextBase *db,
                             vaddr pc, MemOp endian)
{
    uint16_t val;

    if (!translator_ld(env, db, &val, pc, sizeof(val))) {
        MemOpIdx oi = make_memop_idx(MO_UW, db->code_mmuidx);
        val = cpu_ldw_code_mmu(env, pc, oi, 0);
        record_save(db, pc, &val, sizeof(val));
    }
    handoff_record_code(db, pc, &val, sizeof(val));
    if (endian & MO_BSWAP) {
        val = bswap16(val);
    }
    return val;
}

uint32_t translator_ldl_end(CPUArchState *env, DisasContextBase *db,
                            vaddr pc, MemOp endian)
{
    uint32_t val;

    if (!translator_ld(env, db, &val, pc, sizeof(val))) {
        MemOpIdx oi = make_memop_idx(MO_UL, db->code_mmuidx);
        val = cpu_ldl_code_mmu(env, pc, oi, 0);
        record_save(db, pc, &val, sizeof(val));
    }
    handoff_record_code(db, pc, &val, sizeof(val));
    if (endian & MO_BSWAP) {
        val = bswap32(val);
    }
    return val;
}

uint64_t translator_ldq_end(CPUArchState *env, DisasContextBase *db,
                            vaddr pc, MemOp endian)
{
    uint64_t val;

    if (!translator_ld(env, db, &val, pc, sizeof(val))) {
        MemOpIdx oi = make_memop_idx(MO_UQ, db->code_mmuidx);
        val = cpu_ldq_code_mmu(env, pc, oi, 0);
        record_save(db, pc, &val, sizeof(val));
    }
    handoff_record_code(db, pc, &val, sizeof(val));
    if (endian & MO_BSWAP) {
        val = bswap64(val);
    }
    return val;
}

void translator_fake_ld(DisasContextBase *db, const void *data, size_t len)
{
    db->fake_insn = true;
    record_save(db, db->pc_first, data, len);
}
