/*
 *  SH4 emulation
 *
 *  Copyright (c) 2005 Samuel Tardieu
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"

#include "cpu.h"
#include "exec/cputlb.h"
#include "exec/page-protection.h"
#include "exec/target_page.h"
#include "exec/log.h"
#include "accel/tcg/cpu-loop.h"
#include "qemu/plugin.h"

#if !defined(CONFIG_USER_ONLY)
#include "hw/sh4/sh_intc.h"
#include "system/runstate.h"
#endif

#define MMU_OK                   0
#define MMU_ITLB_MISS            (-1)
#define MMU_ITLB_MULTIPLE        (-2)
#define MMU_ITLB_VIOLATION       (-3)
#define MMU_DTLB_MISS_READ       (-4)
#define MMU_DTLB_MISS_WRITE      (-5)
#define MMU_DTLB_INITIAL_WRITE   (-6)
#define MMU_DTLB_VIOLATION_READ  (-7)
#define MMU_DTLB_VIOLATION_WRITE (-8)
#define MMU_DTLB_MULTIPLE        (-9)
#define MMU_DTLB_MISS            (-10)
#define MMU_IADDR_ERROR          (-11)
#define MMU_DADDR_ERROR_READ     (-12)
#define MMU_DADDR_ERROR_WRITE    (-13)
#define MMU_PMB_MISS             (-14)

#if defined(CONFIG_USER_ONLY)

int cpu_sh4_is_cached(CPUSH4State *env, uint32_t addr)
{
    /* For user mode, only U0 area is cacheable. */
    return !(addr & 0x80000000);
}

#else /* !CONFIG_USER_ONLY */

/* QNX kernel-call trace for user processes: CIC_KTRACE=<lowest asid> */
int cic_ktrace_min_asid(void)
{
    static int min = -2;
    if (min == -2) {
        const char *e = getenv("CIC_KTRACE");
        min = e ? atoi(e) : -1;
    }
    return min;
}

static void cic_ktrace_dump(CPUState *cs, uint32_t addr, uint32_t len)
{
    uint8_t b[288];
    char asc[sizeof(b) + 1];
    uint32_t i, n = MIN(len, sizeof(b));

    if (!n || cpu_memory_rw_debug(cs, addr, b, n, 0) != 0) {
        fprintf(stderr, "[KT]     @%08x len=%u (unreadable)\n", addr, len);
        return;
    }
    fprintf(stderr, "[KT]     @%08x len=%u:", addr, len);
    for (i = 0; i < n; i++) {
        fprintf(stderr, "%s%02x", (i & 3) ? "" : " ", b[i]);
        asc[i] = (b[i] >= 0x20 && b[i] < 0x7f) ? b[i] : '.';
    }
    asc[n] = 0;
    fprintf(stderr, " |%s|\n", asc);
}

int cic_kt_window;

static uint32_t cic_ktrace_iov(CPUState *cs, uint32_t ptr, int32_t parts)
{
    uint32_t total = 0;
    int i;

    if (parts < 0) {
        cic_ktrace_dump(cs, ptr, -parts);
        return -parts;
    }
    for (i = 0; i < parts && i < 4; i++) {
        uint32_t iov[2];
        if (cpu_memory_rw_debug(cs, ptr + 8 * i, iov, 8, 0) != 0) {
            break;
        }
        cic_ktrace_dump(cs, le32_to_cpu(iov[0]), le32_to_cpu(iov[1]));
        total += le32_to_cpu(iov[1]);
    }
    return total;
}

/* CIC_KTRACE_EXEC: 1 = kernel path of big replies, 2 = user path after PCI config read */
int cic_ktrace_exec_mode(void)
{
    static int mode = -1;
    if (mode < 0) {
        const char *e = getenv("CIC_KTRACE_EXEC");
        mode = e ? atoi(e) : 0;
    }
    return mode;
}

static void cic_ktrace_call(CPUState *cs, CPUSH4State *env)
{
    int num = env->tra >> 2;

    if (cic_ktrace_exec_mode() == 2) {
        if (num == 11 && (int32_t)env->gregs[6] > 0) {
            uint32_t iov[2] = { 0, 0 };
            uint8_t h[8] = { 0 };
            cpu_memory_rw_debug(cs, env->gregs[5], iov, 8, 0);
            cpu_memory_rw_debug(cs, le32_to_cpu(iov[0]), h, 8, 0);
            if (!memcmp(h, "\x13\x01\x1c\x01\x0d\x00\x06\x00", 8)) {
                qemu_loglevel |= CPU_LOG_EXEC;
            }
        } else if (num == 13 && (env->pteh & 0xff) == 5) {
            qemu_loglevel &= ~CPU_LOG_EXEC;
        }
    }

    fprintf(stderr, "[KT] a=%d call=%d pc=%08x r4=%08x r5=%08x r6=%08x "
            "r7=%08x r8=%08x\n", (int)(env->pteh & 0xff), num,
            (uint32_t)env->pc, (uint32_t)env->gregs[4],
            (uint32_t)env->gregs[5], (uint32_t)env->gregs[6],
            (uint32_t)env->gregs[7], (uint32_t)env->gregs[8]);
    if (num == 11 || num == 12) {           /* MsgSendv[nc]: coid, siov, sparts */
        cic_ktrace_iov(cs, env->gregs[5], (int32_t)env->gregs[6]);
        if ((int32_t)env->gregs[8] > 0) {   /* reply iov: addresses only */
            uint32_t iov[2] = { 0, 0 };
            cpu_memory_rw_debug(cs, env->gregs[7], iov, 8, 0);
            fprintf(stderr, "[KT]     riov[0] @%08x len=%u\n",
                    le32_to_cpu(iov[0]), le32_to_cpu(iov[1]));
        }
    } else if (num == 15) {                 /* MsgReplyv: rcvid, status, iov, parts */
        /* open a detail window (kernel exceptions, TLB loads) for big replies */
        if (cic_ktrace_iov(cs, env->gregs[6], (int32_t)env->gregs[7]) >= 200) {
            cic_kt_window = 400;
            if (cic_ktrace_exec_mode() == 1) {
                qemu_loglevel |= CPU_LOG_EXEC | CPU_LOG_TB_CPU;
            }
        }
    }
}

void superh_cpu_do_interrupt(CPUState *cs)
{
    CPUSH4State *env = cpu_env(cs);
    int do_irq = cpu_test_interrupt(cs, CPU_INTERRUPT_HARD);
    int do_exp, irq_vector = cs->exception_index;
    uint64_t last_pc = env->pc;

    /* prioritize exceptions over interrupts */

    do_exp = cs->exception_index != -1;
    do_irq = do_irq && (cs->exception_index == -1);

    if (cic_kt_window > 0) {
        cic_kt_window--;
        fprintf(stderr, "[KT-X] %s=0x%03x pc=%08x pr=%08x tea=%08x pteh=%08x "
                "sr=%08x r0=%08x r4=%08x r5=%08x r6=%08x\n",
                do_exp ? "exc" : "irq", irq_vector, (uint32_t)env->pc,
                (uint32_t)env->pr, (uint32_t)env->tea, (uint32_t)env->pteh,
                (uint32_t)cpu_read_sr(env),
                (uint32_t)env->gregs[(env->sr & (1u << SR_MD)) &&
                                     (env->sr & (1u << SR_RB)) ? 16 : 0],
                (uint32_t)env->gregs[4], (uint32_t)env->gregs[5],
                (uint32_t)env->gregs[6]);
    }

    if (do_exp && cs->exception_index == 0x160 &&
        !(env->sr & (1u << SR_MD)) && cic_ktrace_min_asid() >= 0 &&
        (int)(env->pteh & 0xff) >= cic_ktrace_min_asid()) {
        cic_ktrace_call(cs, env);
    }

    if (do_exp && !(env->sr & (1u << SR_MD))) {
        int ex = cs->exception_index;
        if (ex == 0x0a0 || ex == 0x0c0 || ex == 0x0e0 || ex == 0x100 ||
            ex == 0x120 || ex == 0x1a0 ||
            (ex == 0x180 && (env->pteh & 0xff) > 2)) {
            static int uexc_count;
            if (++uexc_count <= 200) {
                fprintf(stderr, "[SH4-UEXC] exc=0x%03x pc=0x%08x pr=0x%08x "
                        "tea=0x%08x asid=%d r15=0x%08x r0=0x%08x r1=0x%08x "
                        "(#%d)\n", ex, (uint32_t)env->pc,
                        (uint32_t)env->pr, (uint32_t)env->tea,
                        (int)(env->pteh & 0xff), (uint32_t)env->gregs[15],
                        (uint32_t)env->gregs[0], (uint32_t)env->gregs[1],
                        uexc_count);
            }
        }
    }

    /*
     * Diagnostic aid: the QNX kernel crash path calls kprintf() (which
     * saves FP varargs registers) with SR.MD=1, SR.RB=1 and SR.FD=1.
     * Enable the FPU there instead of faulting so the "Shutdown" dump
     * reaches the console.
     */
    if (do_exp && (cs->exception_index == 0x800 ||
                   cs->exception_index == 0x820) &&
        (env->sr & (1u << SR_MD)) && (env->sr & (1u << SR_RB)) &&
        !(env->sr & (1u << SR_BL))) {
        static int fd_fix;
        if (++fd_fix <= 5) {
            fprintf(stderr, "[SH4] FPU-disabled in kernel RB=1 context "
                    "pc=0x%08x pr=0x%08x r4=0x%08x r5=0x%08x: enabling "
                    "FPU (#%d)\n", (uint32_t)env->pc, (uint32_t)env->pr,
                    (uint32_t)env->gregs[20], (uint32_t)env->gregs[21],
                    fd_fix);
        }
        env->sr &= ~(1u << SR_FD);
        cs->exception_index = -1;
        return;
    }

    if (env->sr & (1u << SR_BL)) {
        if (do_exp && cs->exception_index != 0x1e0) {
            /*
             * Double fault: exception while SR.BL is set.
             * Real hardware resets the CPU.  We clear BL and re-deliver
             * so the nested exception handler (e.g. TLB miss) can run.
             * After handling, RTE returns to the faulting instruction
             * inside the original exception handler, which then proceeds.
             *
             * SPC/SSR get overwritten, but the original handler already
             * saved them to its stack, so this is safe.
             *
             * Track SPC to detect infinite loops (same instruction keeps
             * double-faulting after re-delivery).
             */
            {
                static int dflt_total;
                uint32_t tea = (uint32_t)env->tea;
                int exc = cs->exception_index;

                /*
                 * For DTLB miss double faults on UTLB-mapped addresses,
                 * try to resolve by looking up the SH4 UTLB directly and
                 * installing the entry in the softmmu TLB. This handles
                 * the common case where the softmmu TLB was flushed (e.g.
                 * by ASID change) but the SH4 UTLB still has the entry.
                 */
                if ((exc == 0x040 || exc == 0x060) && tea < 0x80000000) {
                    /*
                     * Near-NULL double faults: the kernel exception
                     * handler accesses the user's stack (via r15)
                     * before switching to the kernel stack.  If r15
                     * points near NULL, that access TLB-misses and
                     * causes an infinite double-fault loop.  Install
                     * a softmmu mapping for the NULL page immediately
                     * so the handler can proceed.  PA 0 has a small
                     * scratch RAM region (bmw-cic.null-page).
                     */
                    if (tea < 0x1000) {
                        int mmu_idx = (env->sr & (1u << SR_MD))
                                      ? 0 : 1;
                        tlb_set_page(cs, 0, 0,
                            PAGE_READ | PAGE_WRITE | PAGE_EXEC,
                            mmu_idx, TARGET_PAGE_SIZE);
                        if (++dflt_total <= 20) {
                            fprintf(stderr, "[SH4-DFLT] null-page map "
                                "tea=0x%08x r15=0x%08x spc=0x%08x "
                                "(#%d)\n", tea,
                                (uint32_t)env->gregs[15],
                                (uint32_t)env->spc, dflt_total);
                        }
                        cs->exception_index = -1;
                        return;
                    }
                    int use_asid = !(env->mmucr & MMUCR_SV) ||
                                   !(env->sr & (1u << SR_MD));
                    uint8_t asid = env->pteh & 0xff;
                    /*
                     * Check both live UTLB and shadow (pre-TI snapshot).
                     * After TI invalidation the live UTLB is empty but
                     * the shadow still has the old entries which are
                     * valid for the current context.
                     */
                    int pass;
                    for (pass = 0; pass < 2; pass++) {
                        tlb_t *tbl = (pass == 0) ? env->utlb
                                                 : env->utlb_shadow;
                        int tbl_valid = (pass == 0) ? 1
                                                    : env->utlb_shadow_valid;
                        if (!tbl_valid) continue;
                        for (int i = 0; i < UTLB_SIZE; i++) {
                            tlb_t *e = &tbl[i];
                            if (!e->v) continue;
                            uint32_t vpn_addr = (uint32_t)(e->vpn) << 10;
                            uint32_t sz = 1u << (10 + e->sz * 2);
                            if (e->sz == 3) sz = 1u << 20; /* 1MB */
                            uint32_t mask = sz - 1;
                            if ((tea & ~mask) != (vpn_addr & ~mask)) continue;
                            if (use_asid && e->asid != asid) continue;
                            {
                                hwaddr pa = ((hwaddr)(e->ppn) << 10)
                                            | (tea & mask);
                                int prot = PAGE_READ;
                                if (e->pr >= 1) prot |= PAGE_WRITE;
                                if (e->pr >= 2) prot |= PAGE_EXEC;
                                int mmu_idx = (env->sr & (1u << SR_MD))
                                              ? 0 : 1;
                                tlb_set_page(cs,
                                    tea & ~(TARGET_PAGE_SIZE - 1),
                                    pa & ~(TARGET_PAGE_SIZE - 1),
                                    prot, mmu_idx, TARGET_PAGE_SIZE);
                            }
                            if (++dflt_total <= 40) {
                                fprintf(stderr, "[SH4-DFLT] resolved "
                                    "exc 0x%03x tea=0x%08x via "
                                    "%s[%d] pc=0x%08x (#%d)\n",
                                    exc, tea,
                                    pass ? "shadow" : "utlb",
                                    i, (uint32_t)env->pc, dflt_total);
                            }
                            cs->exception_index = -1;
                            return;
                        }
                    }
                }

                /*
                 * Could not resolve via UTLB lookup.  Clear BL and fall
                 * through so the OS TLB miss handler can refill the entry.
                 * Track per-tea count to detect infinite re-delivery.
                 *
                 * Near-NULL double faults (tea < 0x1000) are a special
                 * case: the kernel exception handler accesses memory
                 * through the user's r15 (stack pointer) BEFORE
                 * switching to the kernel stack.  If the user process
                 * had a corrupted r15 (pointing near NULL), the kernel
                 * handler itself TLB-misses, creating an infinite
                 * double-fault loop.  Fix: install a temporary softmmu
                 * TLB entry mapping the NULL page to safe physical
                 * memory so the kernel handler can proceed and deliver
                 * SIGSEGV to the offending process.
                 */
                {
                    static uint32_t last_redeliver_tea;
                    static int redeliver_count;

                    int do_skip = 0;
                    if (tea == last_redeliver_tea) {
                        if (++redeliver_count > 8) {
                            do_skip = 1;
                        }
                    } else {
                        last_redeliver_tea = tea;
                        redeliver_count = 1;
                    }

                    if (do_skip) {
                        last_redeliver_tea = 0;
                        redeliver_count = 0;

                        if (tea < 0x1000) {
                            /*
                             * Near-NULL: install a temporary softmmu
                             * mapping for the NULL page → bottom of
                             * physical RAM.  The kernel handler can
                             * then access the user's "stack" and
                             * discover the original fault.  Use RW so
                             * the kernel can push to the user stack.
                             */
                            int mmu_idx = (env->sr & (1u << SR_MD))
                                          ? 0 : 1;
                            tlb_set_page(cs, 0, 0x08010000,
                                PAGE_READ | PAGE_WRITE | PAGE_EXEC,
                                mmu_idx, TARGET_PAGE_SIZE);
                            if (++dflt_total <= 80) {
                                fprintf(stderr, "[SH4-DFLT] null-page "
                                    "assist tea=0x%08x r15=0x%08x "
                                    "spc=0x%08x (#%d)\n",
                                    tea, (uint32_t)env->gregs[15],
                                    (uint32_t)env->spc, dflt_total);
                            }
                            env->sr &= ~(1u << SR_BL);
                            cs->exception_index = -1;
                            return;
                        }

                        if (++dflt_total <= 80) {
                            fprintf(stderr, "[SH4-DFLT] skip exc 0x%03x "
                                "pc=0x%08x tea=0x%08x spc=0x%08x (#%d)\n",
                                exc, (uint32_t)env->pc, tea,
                                (uint32_t)env->spc, dflt_total);
                        }
                        env->sr = env->ssr;
                        env->pc = env->spc + 2;
                        cs->exception_index = -1;
                        return;
                    }

                    if (++dflt_total <= 80) {
                        fprintf(stderr, "[SH4-DFLT] redeliver exc 0x%03x "
                                "tea=0x%08x spc=0x%08x try=%d (#%d)\n",
                                exc, tea, (uint32_t)env->spc,
                                redeliver_count, dflt_total);
                        if (dflt_total <= 3) {
                            fprintf(stderr, "[SH4-DFLT]   r0=%08x r1=%08x "
                                "r2=%08x r3=%08x\n",
                                (uint32_t)env->gregs[0],
                                (uint32_t)env->gregs[1],
                                (uint32_t)env->gregs[2],
                                (uint32_t)env->gregs[3]);
                            fprintf(stderr, "[SH4-DFLT]   r4=%08x r5=%08x "
                                "r6=%08x r7=%08x\n",
                                (uint32_t)env->gregs[4],
                                (uint32_t)env->gregs[5],
                                (uint32_t)env->gregs[6],
                                (uint32_t)env->gregs[7]);
                            fprintf(stderr, "[SH4-DFLT]   r8=%08x r15=%08x "
                                "pr=%08x pc=%08x\n",
                                (uint32_t)env->gregs[8],
                                (uint32_t)env->gregs[15],
                                (uint32_t)env->pr,
                                (uint32_t)env->pc);
                            fprintf(stderr, "[SH4-DFLT]   sr=%08x ssr=%08x "
                                "expevt=%03x intevt=%03x tra=%03x pteh=%08x\n",
                                (uint32_t)cpu_read_sr(env),
                                (uint32_t)env->ssr, (uint32_t)env->expevt,
                                (uint32_t)env->intevt, (uint32_t)env->tra,
                                (uint32_t)env->pteh);
                            for (int bi = 16; bi < 24; bi++) {
                                fprintf(stderr, " b%d=%08x", bi - 16,
                                        (uint32_t)env->gregs[bi]);
                            }
                            fprintf(stderr, "\n");
                        }
                    }
                    env->sr &= ~(1u << SR_BL);
                }
            }
            /* Fall through to normal exception delivery */
        }
        if (do_irq && !env->in_sleep) {
            return; /* masked */
        }
    }
    env->in_sleep = 0;

    if (do_irq) {
        irq_vector = env->intc_get_vector ?
            env->intc_get_vector(env->intc_handle, (env->sr >> 4) & 0xf) :
            sh_intc_get_pending_vector(env->intc_handle,
                                       (env->sr >> 4) & 0xf);
        if (irq_vector == -1) {
            return; /* masked */
        }
        if (irq_vector >= 0x700 && irq_vector <= 0x7e0) {
            static int scif_del;
            if (++scif_del <= 10)
                fprintf(stderr, "[SH4] delivering SCIF irq 0x%03x "
                        "pc=0x%08x sr=0x%08x (#%d)\n",
                        irq_vector, (uint32_t)env->pc,
                        (uint32_t)env->sr, scif_del);
        }
    }

    if (qemu_loglevel_mask(CPU_LOG_INT)) {
        const char *expname;
        switch (cs->exception_index) {
        case 0x0e0:
            expname = "addr_error";
            break;
        case 0x040:
            expname = "tlb_miss";
            break;
        case 0x0a0:
            expname = "tlb_violation";
            break;
        case 0x180:
            expname = "illegal_instruction";
            break;
        case 0x1a0:
            expname = "slot_illegal_instruction";
            break;
        case 0x800:
            expname = "fpu_disable";
            break;
        case 0x820:
            expname = "slot_fpu";
            break;
        case 0x100:
            expname = "data_write";
            break;
        case 0x060:
            expname = "dtlb_miss_write";
            break;
        case 0x0c0:
            expname = "dtlb_violation_write";
            break;
        case 0x120:
            expname = "fpu_exception";
            break;
        case 0x080:
            expname = "initial_page_write";
            break;
        case 0x160:
            expname = "trapa";
            break;
        default:
            expname = do_irq ? "interrupt" : "???";
            break;
        }
        qemu_log("exception 0x%03x [%s] raised\n",
                  irq_vector, expname);
        log_cpu_state(cs, 0);
    }

    env->ssr = cpu_read_sr(env);
    env->spc = env->pc;
    env->sgr = env->gregs[15];
    env->sr |= (1u << SR_BL) | (1u << SR_MD) | (1u << SR_RB);
    env->lock_addr = -1;

    if (env->flags & TB_FLAG_DELAY_SLOT_MASK) {
        /* Branch instruction should be executed again before delay slot. */
        env->spc -= 2;
        /* Clear flags for exception/interrupt routine. */
        env->flags &= ~TB_FLAG_DELAY_SLOT_MASK;
    }

    if (do_exp) {
        env->expevt = cs->exception_index;
        switch (cs->exception_index) {
        case 0x000:
        case 0x020:
        case 0x140:
            env->sr &= ~(1u << SR_FD);
            env->sr |= 0xf << 4; /* IMASK */
            env->pc = 0xa0000000;
            break;
        case 0x040:
        case 0x060:
            env->pc = env->vbr + 0x400;
            break;
        case 0x160:
            env->spc += 2; /* special case for TRAPA */
            /* fall through */
        default:
            env->pc = env->vbr + 0x100;
            break;
        }
        qemu_plugin_vcpu_exception_cb(cs, last_pc);
        return;
    }

    if (do_irq) {
        env->intevt = irq_vector;
        env->pc = env->vbr + 0x600;
        qemu_plugin_vcpu_interrupt_cb(cs, last_pc);
        return;
    }
}

static void update_itlb_use(CPUSH4State * env, int itlbnb)
{
    uint32_t or_mask = 0, and_mask = 0xff;

    switch (itlbnb) {
    case 0:
        and_mask = 0x1f;
        break;
    case 1:
        and_mask = 0xe7;
        or_mask = 0x80;
        break;
    case 2:
        and_mask = 0xfb;
        or_mask = 0x50;
        break;
    case 3:
        or_mask = 0x2c;
        break;
    }

    env->mmucr &= (and_mask << 24) | 0x00ffffff;
    env->mmucr |= (or_mask << 24);
}

static int itlb_replacement(CPUSH4State * env)
{
    if ((env->mmucr & 0xe0000000) == 0xe0000000) {
        return 0;
    }
    if ((env->mmucr & 0x98000000) == 0x18000000) {
        return 1;
    }
    if ((env->mmucr & 0x54000000) == 0x04000000) {
        return 2;
    }
    if ((env->mmucr & 0x2c000000) == 0x00000000) {
        return 3;
    }
    cpu_abort(env_cpu(env), "Unhandled itlb_replacement");
}

/* MMU indexes used by this target: 0 (privileged) and MMU_USER_IDX. */
#define SH4_MMUIDX_ALL ((1 << 0) | (1 << MMU_USER_IDX))

/*
 * First virtual address covered by a TLB entry; VPN bits below the page
 * size are ignored by the hardware compare.
 */
static vaddr tlb_entry_start(const tlb_t *entry)
{
    return (entry->vpn << 10) & ~(vaddr)(entry->size - 1);
}

/*
 * Drop every softmmu mapping that a (valid) SH TLB entry may have created.
 * Entries can be up to 1 MiB, so flushing only the first page would leave
 * stale translations for the rest of the entry.
 */
static void flush_tlb_entry(CPUSH4State *env, const tlb_t *entry)
{
    vaddr start = tlb_entry_start(entry) & TARGET_PAGE_MASK;
    vaddr len = MAX(entry->size, TARGET_PAGE_SIZE);

    tlb_flush_range_by_mmuidx(env_cpu(env), start, len, SH4_MMUIDX_ALL,
                              TARGET_LONG_BITS);
}

/* Does a valid entry cover the given virtual address (usual compare rules)? */
/* The ASID translations are tagged with: PTEAEX in 16-bit mode (A.2.3) */
static uint16_t cur_asid(CPUSH4State *env)
{
    if ((env->features & SH_FEATURE_PTEAEX) && (env->mmucr & MMUCR_AEX)) {
        return env->pteaex & 0xffff;
    }
    return env->pteh & 0xff;
}

static bool aex_mode(CPUSH4State *env)
{
    return (env->features & SH_FEATURE_PTEAEX) && (env->mmucr & MMUCR_AEX);
}

static bool tlb_entry_covers(const tlb_t *entry, vaddr address, int use_asid,
                             uint16_t asid)
{
    vaddr start;

    if (!entry->v) {
        return false;
    }
    if (!entry->sh && use_asid && entry->asid != asid) {
        return false;
    }
    start = tlb_entry_start(entry);
    return address >= start && address <= start + entry->size - 1;
}

/*
 * SH-4A TLB extended mode (MMUCR.ME = 1): page size from ESZ[3:0] and
 * access rights from EPR[5:0] (SH-4A Extended Functions Software Manual
 * R01US0060EJ0200, 7.4). SH-4 has no ME bit.
 */
static bool tlb_extended_mode(CPUSH4State *env)
{
    return (env->features & SH_FEATURE_SH4A) && (env->mmucr & MMUCR_ME);
}

/* SH-4A 32-bit address extended mode (PASCR.SE, software manual 7.8) */
static bool addr32_mode(CPUSH4State *env)
{
    return (env->features & SH_FEATURE_SH4A) && (env->pascr & PASCR_SE);
}

/* PPN from PTEL or a data array: bits 28:10, or 31:10 in 32-bit mode */
static uint32_t ptel_ppn(CPUSH4State *env, uint32_t value)
{
    return (value & (addr32_mode(env) ? 0xfffffc00 : 0x1ffffc00)) >> 10;
}

static uint32_t pmb_size(const pmb_t *e)
{
    static const uint32_t sizes[4] = { 16 * MiB, 64 * MiB, 128 * MiB,
                                       512 * MiB };
    return sizes[e->sz];
}

static void pmb_flush_entry(CPUSH4State *env, const pmb_t *e)
{
    uint32_t size = pmb_size(e);

    tlb_flush_range_by_mmuidx(env_cpu(env),
                              ((uint32_t)e->vpn << 24) & ~(size - 1),
                              size, SH4_MMUIDX_ALL, TARGET_LONG_BITS);
}

/*
 * Translate a P1/P2 address through the PMB (7.8.4). Multiple hits are
 * "not guaranteed"; the first match is used and the case is logged.
 */
static int pmb_translate(CPUSH4State *env, vaddr address, hwaddr *physical,
                         uint32_t *page_size)
{
    const pmb_t *match = NULL;
    int i;

    for (i = 0; i < PMB_SIZE; i++) {
        const pmb_t *e = &env->pmb[i];
        uint32_t size = pmb_size(e);

        if (e->v &&
            ((address ^ ((uint32_t)e->vpn << 24)) & ~(vaddr)(size - 1)) == 0) {
            if (match) {
                qemu_log_mask(LOG_GUEST_ERROR, "sh4: multiple PMB hits for "
                              "0x%" VADDR_PRIx " (not guaranteed)\n", address);
                break;
            }
            match = e;
        }
    }
    if (!match) {
        static int pmb_miss_count;
        if (++pmb_miss_count <= 5) {
            fprintf(stderr, "[PMB-MISS] addr=0x%08lx (no match among %d entries)\n",
                    (unsigned long)address, PMB_SIZE);
            for (i = 0; i < PMB_SIZE; i++) {
                const pmb_t *e2 = &env->pmb[i];
                if (e2->v || e2->vpn || e2->ppn) {
                    fprintf(stderr, "  [%d] vpn=0x%02x ppn=0x%02x v=%d "
                            "sz=%d c=%d ub=%d\n",
                            i, e2->vpn, e2->ppn, e2->v, e2->sz,
                            e2->c, e2->ub);
                }
            }
        }
        return MMU_PMB_MISS;
    }
    *page_size = pmb_size(match);
    *physical = (((hwaddr)match->ppn << 24) & ~(hwaddr)(*page_size - 1)) |
                (address & (*page_size - 1));
    return MMU_OK;
}

/* ESZ page size codes (7.4.1); 0 for codes the manual does not define. */
static uint32_t esz_to_size(uint8_t esz)
{
    switch (esz) {
    case 0x0:
        return 1 * KiB;
    case 0x1:
        return 4 * KiB;
    case 0x2:
        return 8 * KiB;
    case 0x4:
        return 64 * KiB;
    case 0x5:
        return 256 * KiB;
    case 0x7:
        return 1 * MiB;
    case 0x8:
        return 4 * MiB;
    case 0xc:
        return 64 * MiB;
    default:
        return 0;
    }
}

/* Set esz and size of an extended-mode entry. */
static void tlb_entry_set_esz(CPUSH4State *env, tlb_t *entry, uint8_t esz)
{
    entry->esz = esz;
    entry->size = esz_to_size(esz);
    if (!entry->size) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh4: TLB entry with undefined ESZ "
                      "0x%x (operation not guaranteed), using 4 KiB\n", esz);
        entry->size = 4 * KiB;
    }
}

/* Set sz and size of a compatible-mode entry: 1K, 4K, 64K or 1M. */
static void tlb_entry_set_sz(tlb_t *entry, uint8_t sz)
{
    static const uint32_t sizes[4] = { 1 * KiB, 4 * KiB, 64 * KiB, 1 * MiB };

    entry->sz = sz & 3;
    entry->size = sizes[entry->sz];
}

/* EPR bit numbers (7.4.1) */
#define EPR_PRIV_READ   5
#define EPR_PRIV_WRITE  4
#define EPR_PRIV_EXEC   3
#define EPR_USER_READ   2
#define EPR_USER_WRITE  1
#define EPR_USER_EXEC   0

/*
 * Does the entry allow this access? In compatible mode PR[1] grants user
 * access and PR[0] grants writes; in extended mode each of privileged and
 * user read, write and execute has its own EPR bit.
 */
static bool tlb_entry_allows(CPUSH4State *env, const tlb_t *entry,
                             MMUAccessType access_type, bool user)
{
    if (tlb_extended_mode(env)) {
        int bit;

        switch (access_type) {
        case MMU_INST_FETCH:
            bit = user ? EPR_USER_EXEC : EPR_PRIV_EXEC;
            break;
        case MMU_DATA_STORE:
            bit = user ? EPR_USER_WRITE : EPR_PRIV_WRITE;
            break;
        default:
            bit = user ? EPR_USER_READ : EPR_PRIV_READ;
            break;
        }
        return entry->epr & (1 << bit);
    }
    if (user && !(entry->pr & 2)) {
        return false;
    }
    return access_type != MMU_DATA_STORE || (entry->pr & 1);
}

/* Find the corresponding entry in the right TLB
   Return entry, MMU_DTLB_MISS or MMU_DTLB_MULTIPLE
*/
static int find_tlb_entry(CPUSH4State *env, vaddr address,
                          tlb_t * entries, uint8_t nbtlb, int use_asid)
{
    int match = MMU_DTLB_MISS;
    uint16_t asid;
    int i;

    asid = cur_asid(env);

    for (i = 0; i < nbtlb; i++) {
        if (tlb_entry_covers(&entries[i], address, use_asid, asid)) {
            if (match != MMU_DTLB_MISS)
                return MMU_DTLB_MULTIPLE; /* Multiple match */
            match = i;
        }
    }
    return match;
}

static void increment_urc(CPUSH4State * env)
{
    uint8_t urb, urc;

    /* Increment URC */
    urb = ((env->mmucr) >> 18) & 0x3f;
    urc = ((env->mmucr) >> 10) & 0x3f;
    urc++;
    /* SH7780/SH7785 manual: replacement range is 0 to URBS-1 */
    if ((urb > 0 && urc >= urb) || urc > (UTLB_SIZE - 1))
        urc = 0;
    env->mmucr = (env->mmucr & 0xffff03ff) | (urc << 10);
}

/* Copy and utlb entry into itlb
   Return entry
*/
static int copy_utlb_entry_itlb(CPUSH4State *env, int utlb)
{
    int itlb;

    tlb_t * ientry;
    itlb = itlb_replacement(env);
    ientry = &env->itlb[itlb];
    if (ientry->v) {
        flush_tlb_entry(env, ientry);
    }
    *ientry = env->utlb[utlb];
    update_itlb_use(env, itlb);
    return itlb;
}

/* Find itlb entry
   Return entry, MMU_ITLB_MISS, MMU_ITLB_MULTIPLE or MMU_DTLB_MULTIPLE
*/
static int find_itlb_entry(CPUSH4State *env, vaddr address,
                           int use_asid)
{
    int e;

    e = find_tlb_entry(env, address, env->itlb, ITLB_SIZE, use_asid);
    if (e == MMU_DTLB_MULTIPLE) {
        e = MMU_ITLB_MULTIPLE;
    } else if (e == MMU_DTLB_MISS) {
        e = MMU_ITLB_MISS;
    } else if (e >= 0) {
        update_itlb_use(env, e);
    }
    return e;
}

/* Find utlb entry
   Return entry, MMU_DTLB_MISS, MMU_DTLB_MULTIPLE */
static int find_utlb_entry(CPUSH4State *env, vaddr address, int use_asid)
{
    /* per utlb access */
    increment_urc(env);

    /* Return entry */
    return find_tlb_entry(env, address, env->utlb, UTLB_SIZE, use_asid);
}

/* Match address against MMU
   Return MMU_OK, MMU_DTLB_MISS_READ, MMU_DTLB_MISS_WRITE,
   MMU_DTLB_INITIAL_WRITE, MMU_DTLB_VIOLATION_READ,
   MMU_DTLB_VIOLATION_WRITE, MMU_ITLB_MISS,
   MMU_ITLB_MULTIPLE, MMU_ITLB_VIOLATION,
   MMU_IADDR_ERROR, MMU_DADDR_ERROR_READ, MMU_DADDR_ERROR_WRITE.
*/
static int get_mmu_address(CPUSH4State *env, hwaddr *physical,
                           int *prot, uint32_t *page_size, vaddr address,
                           MMUAccessType access_type)
{
    int use_asid, n;
    tlb_t *matching = NULL;
    bool user = !(env->sr & (1u << SR_MD));

    use_asid = !(env->mmucr & MMUCR_SV) || user;

    if (access_type == MMU_INST_FETCH) {
        n = find_itlb_entry(env, address, use_asid);
        if (n >= 0) {
            matching = &env->itlb[n];
            if (!tlb_entry_allows(env, matching, MMU_INST_FETCH, user)) {
                n = MMU_ITLB_VIOLATION;
            } else {
                *prot = PAGE_EXEC;
            }
        } else {
            n = find_utlb_entry(env, address, use_asid);
            if (n >= 0) {
                n = copy_utlb_entry_itlb(env, n);
                matching = &env->itlb[n];
                if (!tlb_entry_allows(env, matching, MMU_INST_FETCH, user)) {
                    n = MMU_ITLB_VIOLATION;
                } else {
                    *prot = PAGE_EXEC;
                    if (tlb_entry_allows(env, matching, MMU_DATA_LOAD, user)) {
                        *prot |= PAGE_READ;
                    }
                    if (tlb_entry_allows(env, matching, MMU_DATA_STORE, user)
                        && matching->d) {
                        *prot |= PAGE_WRITE;
                    }
                }
            } else if (n == MMU_DTLB_MULTIPLE) {
                n = MMU_ITLB_MULTIPLE;
            } else if (n == MMU_DTLB_MISS) {
                n = MMU_ITLB_MISS;
            }
        }
    } else {
        n = find_utlb_entry(env, address, use_asid);
        if (n >= 0) {
            matching = &env->utlb[n];
            if (!tlb_entry_allows(env, matching, access_type, user)) {
                n = (access_type == MMU_DATA_STORE)
                    ? MMU_DTLB_VIOLATION_WRITE : MMU_DTLB_VIOLATION_READ;
            } else if ((access_type == MMU_DATA_STORE) && !matching->d) {
                n = MMU_DTLB_INITIAL_WRITE;
            } else {
                *prot = 0;
                if (tlb_entry_allows(env, matching, MMU_DATA_LOAD, user)) {
                    *prot |= PAGE_READ;
                }
                if (tlb_entry_allows(env, matching, MMU_DATA_STORE, user)
                    && matching->d) {
                    *prot |= PAGE_WRITE;
                }
            }
        } else if (n == MMU_DTLB_MISS) {
            n = (access_type == MMU_DATA_STORE)
                ? MMU_DTLB_MISS_WRITE : MMU_DTLB_MISS_READ;
        }
    }
    if (n >= 0) {
        n = MMU_OK;
        *physical = ((matching->ppn << 10) & ~(matching->size - 1))
                    | (address & (matching->size - 1));
        *page_size = matching->size;
    }
    return n;
}

static int get_physical_address(CPUSH4State *env, hwaddr* physical,
                                int *prot, uint32_t *page_size, vaddr address,
                                MMUAccessType access_type)
{
    *page_size = TARGET_PAGE_SIZE;

    /*
     * The instruction in the delay slot of RTE is fetched with the
     * privilege RTE itself had, although SR has already been restored
     * (see sh4_cpu_mmu_index).  Without this, returning to user mode from
     * code in P1 raises an address error whenever the page of the RTE is
     * not in QEMU's TLB at that moment.
     */
    bool privileged = (env->sr & (1u << SR_MD)) ||
                      (access_type == MMU_INST_FETCH &&
                       (env->flags & TB_FLAG_DELAY_SLOT_RTE));

    /* P1, P2 and P4 areas do not use the TLB */
    if ((address >= 0x80000000 && address < 0xc0000000) || address >= 0xe0000000) {
        if (!privileged
                && (address < 0xe0000000 || address >= 0xe4000000)) {
            {
                static int unauth_count;
                if (++unauth_count <= 5) {
                    fprintf(stderr, "[MMU] Unauthorized %s at 0x%08lx "
                            "SR=0x%08x MD=%d PC=0x%08x\n",
                            access_type == MMU_DATA_STORE ? "WRITE" :
                            access_type == MMU_DATA_LOAD ? "READ" : "EXEC",
                            (unsigned long)address, env->sr,
                            (env->sr >> SR_MD) & 1, (uint32_t)env->pc);
                }
            }
            if (access_type == MMU_DATA_LOAD) {
                return MMU_DADDR_ERROR_READ;
            } else if (access_type == MMU_DATA_STORE) {
                return MMU_DADDR_ERROR_WRITE;
            } else {
                return MMU_IADDR_ERROR;
            }
        }
        if (address >= 0x80000000 && address < 0xc0000000) {
            if (addr32_mode(env)) {
                int ret = pmb_translate(env, address, physical, page_size);
                if (ret != MMU_OK) {
                    return ret;
                }
                *prot = PAGE_READ | PAGE_WRITE | PAGE_EXEC;
                return MMU_OK;
            }
            *physical = address & 0x1fffffff;
        } else {
            *physical = address;
        }
        *prot = PAGE_READ | PAGE_WRITE | PAGE_EXEC;
        return MMU_OK;
    }

    /*
     * P3 (0xC0000000-0xDFFFFFFF) is translated by the TLB in both 29-bit
     * and 32-bit mode; the PMB only covers P1/P2 (software manual 7.8).
     * QNX maps its cross-process message transfer windows at 0xD0000000+.
     */

    /* If MMU is disabled, return the corresponding physical page */
    if (!(env->mmucr & MMUCR_AT)) {
        /* U0/P0/P3 are the 32-bit physical address in 32-bit mode */
        *physical = addr32_mode(env) ? address : address & 0x1FFFFFFF;
        *prot = PAGE_READ | PAGE_WRITE | PAGE_EXEC;
        return MMU_OK;
    }

    /* We need to resort to the MMU */
    {
        int ret = get_mmu_address(env, physical, prot, page_size, address,
                                  access_type);
        if ((address & 0xFFFFF000) == 0x7BFF0000 &&
            ret != MMU_OK) {
            fprintf(stderr, "[TLB-MISS] addr=0x%08lx ret=%d "
                    "access=%d sr=0x%08x mmucr=0x%08x asid=%d pc=0x%08x\n",
                    (unsigned long)address, ret, access_type,
                    env->sr, env->mmucr, cur_asid(env), env->pc);
        }
        return ret;
    }
}

/*
 * exact-dcache: how the operand cache treats a data access to @address,
 * from the TLB and PMB as they are now and without touching URC. 0 is
 * uncached, 1 write-through, 2 copy-back. A TLB miss counts as uncached.
 */
int sh4_data_cache_mode(CPUSH4State *env, vaddr address, uint32_t ccr)
{
    const int oce = 1 << 0, wt = 1 << 1, cb = 1 << 2;
    int i, use_asid;

    if (!(ccr & oce) || address >= 0xe0000000) {
        return 0;
    }
    if (address >= 0x80000000 && address < 0xc0000000) {
        if (addr32_mode(env)) {
            for (i = 0; i < PMB_SIZE; i++) {
                const pmb_t *e = &env->pmb[i];

                if (e->v && ((address ^ ((uint32_t)e->vpn << 24)) &
                             ~(vaddr)(pmb_size(e) - 1)) == 0) {
                    return !e->c ? 0 : e->wt ? 1 : 2;
                }
            }
            return 0;
        }
        if (address >= 0xa0000000) {
            return 0;                   /* P2 */
        }
        return ccr & cb ? 2 : 1;        /* P1 */
    }
    if (!(env->mmucr & MMUCR_AT)) {
        return ccr & wt ? 1 : 2;
    }
    use_asid = !(env->mmucr & MMUCR_SV) || !(env->sr & (1u << SR_MD));
    i = find_tlb_entry(env, address, env->utlb, UTLB_SIZE, use_asid);
    if (i < 0) {
        return 0;
    }
    return !env->utlb[i].c ? 0 : env->utlb[i].wt ? 1 : 2;
}

hwaddr superh_cpu_get_phys_addr_debug(CPUState *cs, vaddr addr)
{
    hwaddr physical;
    int prot;
    uint32_t page_size;

    if (get_physical_address(cpu_env(cs), &physical, &prot, &page_size, addr,
                             MMU_DATA_LOAD) == MMU_OK) {
        return physical;
    }

    return -1;
}

/*
 * exact-tlb (-d exact): LDTLB operands that are legal but almost certainly
 * not what the software meant. In TLB extended mode PTEL.SZ1/SZ0/PR1/PR0
 * are ignored (7.2.2 note), so a page size written there instead of in
 * PTEA.ESZ silently gives a different page. Each pattern is reported once.
 */
static void exact_ldtlb_check(CPUSH4State *env, const tlb_t *e)
{
    static GHashTable *seen;
    static const uint32_t compat[4] = { 1 * KiB, 4 * KiB, 64 * KiB, 1 * MiB };
    uint32_t sz = cpu_ptel_sz(env->ptel);
    uint32_t vaddr = e->vpn << 10, paddr = e->ppn << 10;
    const char *what = NULL;
    uint64_t key;

    if (!e->v) {
        return;
    }
    if (tlb_extended_mode(env) && (env->ptel & 0xf0) &&
        compat[sz] != e->size) {
        what = "PTEL.SZ/PR set in TLB extended mode, where they are ignored;"
               " the page size comes from PTEA.ESZ";
    } else if (tlb_extended_mode(env) && !esz_to_size((env->ptea >> 4) & 0xf)) {
        what = "undefined PTEA.ESZ code";
    } else if ((vaddr | paddr) & (e->size - 1) & ~0xfffu) {
        /*
         * Bits below the page size are ignored ("with a 4-Kbyte page, PPN
         * bits [28:12] are valid"), so a larger page maps an aligned
         * block other than the one meant. Linux keeps software flags in
         * PPN bits 10 and 11, hence the 4 KiB floor.
         */
        what = "VPN or PPN not aligned to the page size";
    } else if (e->size == 1 * KiB) {
        what = "1 KiB page";
    }
    if (!what) {
        return;
    }
    if (!seen) {
        seen = g_hash_table_new_full(g_int64_hash, g_int64_equal, g_free,
                                     NULL);
    }
    key = ((uint64_t)(uintptr_t)what << 16) ^ ((env->ptel & 0x1ff) << 8) ^
          ((env->ptea >> 4) & 0xff) ^ ((uint64_t)e->size << 32);
    if (g_hash_table_contains(seen, &key)) {
        return;
    }
    g_hash_table_add(seen, g_memdup2(&key, sizeof(key)));
    qemu_log_mask(LOG_EXACT, "exact-tlb: %s\n"
                  "  ldtlb at pc 0x%08x (pr 0x%08x): PTEH 0x%08x PTEL 0x%08x"
                  " PTEA 0x%08x -> %u KiB page va 0x%08x pa 0x%08x\n",
                  what, env->pc, env->pr, env->pteh, env->ptel, env->ptea,
                  (unsigned)(e->size / KiB), vaddr, paddr);
}

void cpu_load_tlb(CPUSH4State * env)
{
    int n = cpu_mmucr_urc(env->mmucr);
    tlb_t * entry = &env->utlb[n];

    if (entry->v) {
        /* Overwriting valid entry in utlb. */
        flush_tlb_entry(env, entry);
    }

    /* Take values into cpu status from registers. */
    entry->asid = cur_asid(env);
    entry->vpn  = cpu_pteh_vpn(env->pteh);
    entry->v    = (uint8_t)cpu_ptel_v(env->ptel);
    entry->ppn  = ptel_ppn(env, env->ptel);
    if (tlb_extended_mode(env)) {
        /* 7.5.3: PTEA supplies EPR[13:8] and ESZ[7:4]; PTEL SZ/PR unused */
        entry->sz = 0;
        entry->pr = 0;
        entry->epr = (env->ptea >> 8) & 0x3f;
        tlb_entry_set_esz(env, entry, (env->ptea >> 4) & 0xf);
    } else {
        tlb_entry_set_sz(entry, cpu_ptel_sz(env->ptel));
        entry->pr = (uint8_t)cpu_ptel_pr(env->ptel);
    }
    entry->sh   = (uint8_t)cpu_ptel_sh(env->ptel);
    entry->c    = (uint8_t)cpu_ptel_c(env->ptel);
    entry->d    = (uint8_t)cpu_ptel_d(env->ptel);
    entry->wt   = (uint8_t)cpu_ptel_wt(env->ptel);
    if (!(env->features & SH_FEATURE_SH4A)) {
        entry->sa   = (uint8_t)cpu_ptea_sa(env->ptea);
        entry->tc   = (uint8_t)cpu_ptea_tc(env->ptea);
    }
    if (qemu_loglevel_mask(LOG_EXACT)) {
        exact_ldtlb_check(env, entry);
    }

    {
        static int ldtlb_count;
        uint32_t full_va = (uint32_t)(entry->vpn) << 10;
        uint32_t full_pa = (uint32_t)(entry->ppn) << 10;
        if (cic_kt_window > 0) {
            fprintf(stderr, "[KT-L] slot=%d va=0x%08x pa=0x%08x v=%d sz=%d "
                    "pr=%d d=%d asid=%d pteh=%08x pc=0x%08x\n", n, full_va,
                    full_pa, entry->v, entry->sz, entry->pr, entry->d,
                    entry->asid, (uint32_t)env->pteh, (uint32_t)env->pc);
        }
        static int ldtlb_dev_count;
        bool dev_pa = full_pa < 0x08000000 || full_pa >= 0x10000000;
        if (++ldtlb_count <= 300 || (dev_pa && ++ldtlb_dev_count <= 600)) {
            fprintf(stderr, "[LDTLB] #%d slot=%d va=0x%08x pa=0x%08x "
                    "v=%d sz=%d pr=%d c=%d d=%d asid=%d pc=0x%08x\n",
                    ldtlb_count, n, full_va, full_pa,
                    entry->v, entry->sz, entry->pr, entry->c,
                    entry->d, entry->asid, (uint32_t)env->pc);
        }
        if (full_pa >= 0xC0000000 && full_pa < 0xE0000000) {
            fprintf(stderr, "[LDTLB-PCI] slot=%d va=0x%08x pa=0x%08x "
                    "v=%d sz=%d pr=%d c=%d d=%d (#%d)\n",
                    n, full_va, full_pa,
                    entry->v, entry->sz, entry->pr, entry->c,
                    entry->d, ldtlb_count);
        }
    }
}

 void cpu_sh4_invalidate_tlb(CPUSH4State *s)
{
    int i;
    int valid_count = 0;

    /* Save UTLB snapshot for double-fault resolution before clearing */
    memcpy(s->utlb_shadow, s->utlb, sizeof(s->utlb));
    s->utlb_shadow_valid = 1;

    /* UTLB */
    for (i = 0; i < UTLB_SIZE; i++) {
        tlb_t * entry = &s->utlb[i];
        if (entry->v) valid_count++;
        entry->v = 0;
    }
    /* ITLB */
    for (i = 0; i < ITLB_SIZE; i++) {
        tlb_t * entry = &s->itlb[i];
        entry->v = 0;
    }

    {
        static int ti_count;
        if (++ti_count <= 20) {
            fprintf(stderr, "[TLB-TI] invalidate_all #%d: cleared %d valid "
                    "UTLB entries, pc=0x%08x\n",
                    ti_count, valid_count, (uint32_t)s->pc);
        }
    }

    tlb_flush(env_cpu(s));
}

uint32_t cpu_sh4_read_mmaped_itlb_addr(CPUSH4State *s,
                                       hwaddr addr)
{
    int index = (addr & 0x00000300) >> 8;
    tlb_t * entry = &s->itlb[index];

    /* In 16-bit ASID mode the ASID is in address array 2 (A.2.4) */
    return (entry->vpn  << 10) |
           (entry->v    <<  8) |
           (aex_mode(s) ? 0 : entry->asid);
}

void cpu_sh4_write_mmaped_itlb_addr(CPUSH4State *s, hwaddr addr,
                                    uint32_t mem_value)
{
    uint32_t vpn = (mem_value & 0xfffffc00) >> 10;
    uint8_t v = (uint8_t)((mem_value & 0x00000100) >> 8);
    uint8_t asid = (uint8_t)(mem_value & 0x000000ff);

    int index = (addr & 0x00000300) >> 8;
    tlb_t * entry = &s->itlb[index];
    if (entry->v) {
        /* Overwriting valid entry in itlb. */
        flush_tlb_entry(s, entry);
    }
    if (!aex_mode(s)) {
        entry->asid = asid;
    }
    entry->vpn = vpn;
    entry->v = v;
}

uint32_t cpu_sh4_read_mmaped_itlb_data(CPUSH4State *s,
                                       hwaddr addr)
{
    int array = (addr & 0x00800000) >> 23;
    int index = (addr & 0x00000300) >> 8;
    tlb_t * entry = &s->itlb[index];

    if (array == 0) {
        /* ITLB Data Array 1; PR and SZ are reserved in extended mode */
        uint32_t ret = (entry->ppn << 10) |
                       (entry->v   <<  8) |
                       (entry->c   <<  3) |
                       (entry->sh  <<  1);

        if (!tlb_extended_mode(s)) {
            ret |= (entry->pr  <<  5) |
                   ((entry->sz & 1) <<  6) |
                   ((entry->sz & 2) <<  4);
        }
        return ret;
    } else if (s->features & SH_FEATURE_SH4A) {
        /* SH-4A ITLB Data Array 2 (7.7.3): EPR[5,3,2,0] and ESZ */
        if (!tlb_extended_mode(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "sh4: ITLB data array 2 read in "
                          "TLB compatible mode\n");
            return 0;
        }
        return (entry->epr & 0x2d) << 8 | entry->esz << 4;
    } else {
        /* ITLB Data Array 2 */
        return (entry->tc << 1) |
               (entry->sa);
    }
}

void cpu_sh4_write_mmaped_itlb_data(CPUSH4State *s, hwaddr addr,
                                    uint32_t mem_value)
{
    int array = (addr & 0x00800000) >> 23;
    int index = (addr & 0x00000300) >> 8;
    tlb_t * entry = &s->itlb[index];

    if (array == 0) {
        /* ITLB Data Array 1 */
        if (entry->v) {
            /* Overwriting valid entry in itlb. */
            flush_tlb_entry(s, entry);
        }
        entry->ppn = ptel_ppn(s, mem_value);
        entry->v   = (mem_value & 0x00000100) >> 8;
        if (!tlb_extended_mode(s)) {
            tlb_entry_set_sz(entry, (mem_value & 0x00000080) >> 6 |
                                    (mem_value & 0x00000010) >> 4);
            entry->pr  = (mem_value & 0x00000040) >> 5;
        }
        entry->c   = (mem_value & 0x00000008) >> 3;
        entry->sh  = (mem_value & 0x00000002) >> 1;
    } else if (s->features & SH_FEATURE_SH4A) {
        /* SH-4A ITLB Data Array 2 (7.7.3): EPR[5,3,2,0] and ESZ */
        if (!tlb_extended_mode(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "sh4: ITLB data array 2 write in "
                          "TLB compatible mode\n");
            return;
        }
        if (entry->v) {
            flush_tlb_entry(s, entry);
        }
        entry->epr = (mem_value >> 8) & 0x2d;
        tlb_entry_set_esz(s, entry, (mem_value >> 4) & 0xf);
    } else {
        /* ITLB Data Array 2 */
        entry->tc  = (mem_value & 0x00000008) >> 3;
        entry->sa  = (mem_value & 0x00000007);
    }
}

uint32_t cpu_sh4_read_mmaped_utlb_addr(CPUSH4State *s,
                                       hwaddr addr)
{
    int index = (addr & 0x00003f00) >> 8;
    tlb_t * entry = &s->utlb[index];

    increment_urc(s); /* per utlb access */

    return (entry->vpn  << 10) |
           (entry->d    <<  9) |
           (entry->v    <<  8) |
           (aex_mode(s) ? 0 : entry->asid);
}

void cpu_sh4_write_mmaped_utlb_addr(CPUSH4State *s, hwaddr addr,
                                    uint32_t mem_value)
{
    int associate = addr & 0x0000080;
    uint32_t vpn = (mem_value & 0xfffffc00) >> 10;
    uint8_t d = (uint8_t)((mem_value & 0x00000200) >> 9);
    uint8_t v = (uint8_t)((mem_value & 0x00000100) >> 8);
    uint8_t asid = (uint8_t)(mem_value & 0x000000ff);
    int use_asid = !(s->mmucr & MMUCR_SV) || !(s->sr & (1u << SR_MD));

    if (associate) {
        /*
         * The compare uses PTEH.ASID, not the ASID in the data field; in
         * 16-bit ASID mode, where the data field has no ASID, PTEAEX.
         */
        uint16_t pteh_asid = cur_asid(s);
        int i;
        tlb_t * utlb_match_entry = NULL;

        /* search UTLB, with the usual address comparison rules */
        for (i = 0; i < UTLB_SIZE; i++) {
            tlb_t * entry = &s->utlb[i];
            if (!entry->v)
                continue;

            if (tlb_entry_covers(entry, vpn << 10, use_asid, pteh_asid)) {
                if (utlb_match_entry) {
                    CPUState *cs = env_cpu(s);

                    /*
                     * SH-4 raises a data TLB multiple hit exception;
                     * SH-4A does not (SH-4A software manual, list of
                     * changes for 7.7.4). Which entries SH-4A then
                     * writes is not documented; the first match is.
                     */
                    if (!(s->features & SH_FEATURE_SH4A)) {
                        cs->exception_index = 0x140;
                        s->tea = addr;
                    }
                    break;
                }
                flush_tlb_entry(s, entry);
                entry->v = v;
                entry->d = d;
                utlb_match_entry = entry;
            }
            increment_urc(s); /* per utlb access */
        }

        /* search ITLB */
        for (i = 0; i < ITLB_SIZE; i++) {
            tlb_t * entry = &s->itlb[i];
            if (tlb_entry_covers(entry, vpn << 10, use_asid, pteh_asid)) {
                flush_tlb_entry(s, entry);
                if (utlb_match_entry)
                    *entry = *utlb_match_entry;
                else
                    entry->v = v;
                break;
            }
        }
    } else {
        int index = (addr & 0x00003f00) >> 8;
        tlb_t * entry = &s->utlb[index];
        if (entry->v) {
            /* Overwriting valid entry in utlb. */
            flush_tlb_entry(s, entry);
        }
        if (!aex_mode(s)) {
            entry->asid = asid;
        }
        entry->vpn = vpn;
        entry->d = d;
        entry->v = v;
        increment_urc(s);
    }
}

/*
 * ITLB/UTLB address array 2 (A.2.4): the 16-bit ASID of the entry that
 * bits 9:8 (ITLB) or 13:8 (UTLB) select. Only indexed access is
 * documented; Linux (tlb-pteaex.c) also writes it with bit 7 set, as an
 * associative write would be, after an associative write to address
 * array 1 that already compared against PTEAEX. That form is logged and
 * ignored.
 */
static tlb_t *addr2_entry(CPUSH4State *s, hwaddr addr, bool utlb)
{
    return utlb ? &s->utlb[(addr >> 8) & 0x3f] : &s->itlb[(addr >> 8) & 3];
}

uint32_t cpu_sh4_read_mmaped_tlb_addr2(CPUSH4State *s, hwaddr addr,
                                       bool utlb)
{
    if (!aex_mode(s)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh4: TLB address array 2 read"
                      " without MMUCR.AEX (operation not guaranteed)\n");
        return 0;
    }
    return addr2_entry(s, addr, utlb)->asid;
}

void cpu_sh4_write_mmaped_tlb_addr2(CPUSH4State *s, hwaddr addr,
                                    uint32_t mem_value, bool utlb)
{
    tlb_t *entry;

    if (!aex_mode(s)) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh4: TLB address array 2 write"
                      " without MMUCR.AEX (operation not guaranteed)\n");
        return;
    }
    if (addr & 0x80) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh4: TLB address array 2 write"
                      " with bit 7 set (undocumented), ignored\n");
        return;
    }
    entry = addr2_entry(s, addr, utlb);
    if (entry->v) {
        flush_tlb_entry(s, entry);
    }
    entry->asid = mem_value & 0xffff;
}

uint32_t cpu_sh4_read_mmaped_utlb_data(CPUSH4State *s,
                                       hwaddr addr)
{
    int array = (addr & 0x00800000) >> 23;
    int index = (addr & 0x00003f00) >> 8;
    tlb_t * entry = &s->utlb[index];

    increment_urc(s); /* per utlb access */

    if (array == 0) {
        /* UTLB Data Array 1; PR and SZ are reserved in extended mode */
        uint32_t ret = (entry->ppn << 10) |
                       (entry->v   <<  8) |
                       (entry->c   <<  3) |
                       (entry->d   <<  2) |
                       (entry->sh  <<  1) |
                       (entry->wt);

        if (!tlb_extended_mode(s)) {
            ret |= (entry->pr  <<  5) |
                   ((entry->sz & 1) <<  6) |
                   ((entry->sz & 2) <<  4);
        }
        return ret;
    } else if (s->features & SH_FEATURE_SH4A) {
        /* SH-4A UTLB Data Array 2 (7.7.6): EPR and ESZ */
        if (!tlb_extended_mode(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "sh4: UTLB data array 2 read in "
                          "TLB compatible mode\n");
            return 0;
        }
        return entry->epr << 8 | entry->esz << 4;
    } else {
        /* UTLB Data Array 2 */
        return (entry->tc << 1) |
               (entry->sa);
    }
}

void cpu_sh4_write_mmaped_utlb_data(CPUSH4State *s, hwaddr addr,
                                    uint32_t mem_value)
{
    int array = (addr & 0x00800000) >> 23;
    int index = (addr & 0x00003f00) >> 8;
    tlb_t * entry = &s->utlb[index];

    increment_urc(s); /* per utlb access */

    if (array == 0) {
        /* UTLB Data Array 1 */
        if (entry->v) {
            /* Overwriting valid entry in utlb. */
            flush_tlb_entry(s, entry);
        }
        entry->ppn = ptel_ppn(s, mem_value);
        entry->v   = (mem_value & 0x00000100) >> 8;
        /* Debug: trace UTLB entries mapping high physical addresses */
        if (entry->v && (entry->ppn >= 0x300000)) {
            fprintf(stderr, "[UTLB] idx=%d VPN=0x%08x PPN=0x%08x (phys=0x%08x) "
                    "V=%d raw=0x%08x\n",
                    index, entry->vpn << 10, entry->ppn,
                    entry->ppn << 10, entry->v, mem_value);
        }
        if (!tlb_extended_mode(s)) {
            tlb_entry_set_sz(entry, (mem_value & 0x00000080) >> 6 |
                                    (mem_value & 0x00000010) >> 4);
            entry->pr  = (mem_value & 0x00000060) >> 5;
        }
        entry->c   = (mem_value & 0x00000008) >> 3;
        entry->d   = (mem_value & 0x00000004) >> 2;
        entry->sh  = (mem_value & 0x00000002) >> 1;
        entry->wt  = (mem_value & 0x00000001);
    } else if (s->features & SH_FEATURE_SH4A) {
        /* SH-4A UTLB Data Array 2 (7.7.6): EPR and ESZ */
        if (!tlb_extended_mode(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "sh4: UTLB data array 2 write in "
                          "TLB compatible mode\n");
            return;
        }
        if (entry->v) {
            flush_tlb_entry(s, entry);
        }
        entry->epr = (mem_value >> 8) & 0x3f;
        tlb_entry_set_esz(s, entry, (mem_value >> 4) & 0xf);
    } else {
        /* UTLB Data Array 2 */
        entry->tc = (mem_value & 0x00000008) >> 3;
        entry->sa = (mem_value & 0x00000007);
    }
}

int cpu_sh4_is_cached(CPUSH4State *env, uint32_t addr)
{
    int n;
    int use_asid = !(env->mmucr & MMUCR_SV) || !(env->sr & (1u << SR_MD));

    /* check area */
    if (env->sr & (1u << SR_MD)) {
        /* For privileged mode, P2 and P4 area is not cacheable. */
        if ((0xA0000000 <= addr && addr < 0xC0000000) || 0xE0000000 <= addr)
            return 0;
    } else {
        /* For user mode, only U0 area is cacheable. */
        if (0x80000000 <= addr)
            return 0;
    }

    /*
     * TODO : Evaluate CCR and check if the cache is on or off.
     *        Now CCR is not in CPUSH4State, but in SH7750State.
     *        When you move the ccr into CPUSH4State, the code will be
     *        as follows.
     */
#if 0
    /* check if operand cache is enabled or not. */
    if (!(env->ccr & 1))
        return 0;
#endif

    /* if MMU is off, no check for TLB. */
    if (env->mmucr & MMUCR_AT)
        return 1;

    /* check TLB */
    n = find_tlb_entry(env, addr, env->itlb, ITLB_SIZE, use_asid);
    if (n >= 0)
        return env->itlb[n].c;

    n = find_tlb_entry(env, addr, env->utlb, UTLB_SIZE, use_asid);
    if (n >= 0)
        return env->utlb[n].c;

    return 0;
}

bool superh_cpu_exec_interrupt(CPUState *cs, int interrupt_request)
{
    if (interrupt_request & CPU_INTERRUPT_HARD) {
        /* Delay slots are indivisible, ignore interrupts */
        if (cpu_env(cs)->flags & TB_FLAG_DELAY_SLOT_MASK) {
            return false;
        } else {
            superh_cpu_do_interrupt(cs);
            return true;
        }
    }
    return false;
}

bool superh_cpu_tlb_fill(CPUState *cs, vaddr address, int size,
                         MMUAccessType access_type, int mmu_idx,
                         bool probe, uintptr_t retaddr)
{
    CPUSH4State *env = cpu_env(cs);
    int ret;

    hwaddr physical;
    int prot;
    uint32_t page_size;

    ret = get_physical_address(env, &physical, &prot, &page_size, address,
                               access_type);

    if (ret == MMU_OK) {
        /*
         * A 1 KiB page is smaller than TARGET_PAGE_SIZE. Passing its size
         * makes the softmmu check every access again, so neighbouring
         * 1 KiB pages still miss or fault. The access itself uses the
         * TARGET_PAGE_SIZE frame, which is only right if the virtual and
         * physical address agree above the 1 KiB offset.
         */
        if ((address ^ physical) & ~(hwaddr)(page_size - 1) &
            ~TARGET_PAGE_MASK) {
            qemu_log_mask(LOG_UNIMP, "sh4: 1 KiB page at 0x%" VADDR_PRIx
                          " maps to 0x%" HWADDR_PRIx ", which differs in bits"
                          " [11:10]; accesses will use the wrong address\n",
                          address, physical);
        }
        address &= TARGET_PAGE_MASK;
        physical &= TARGET_PAGE_MASK;
        tlb_set_page(cs, address, physical, prot, mmu_idx, page_size);
        return true;
    }
    if (probe) {
        return false;
    }

    if (ret != MMU_DTLB_MULTIPLE && ret != MMU_ITLB_MULTIPLE) {
        env->pteh = (env->pteh & PTEH_ASID_MASK) | (address & PTEH_VPN_MASK);
    }

    env->tea = address;
    {
        static int tlb_err_count;
        if (++tlb_err_count <= 20) {
            fprintf(stderr, "[TLB-ERR] addr=0x%08lx ret=%d exc=? "
                    "access=%d sr=0x%08x bl=%d md=%d "
                    "pc=0x%08x mmucr=0x%08x\n",
                    (unsigned long)address, ret, access_type,
                    (uint32_t)env->sr,
                    (int)((env->sr >> SR_BL) & 1),
                    (int)((env->sr >> SR_MD) & 1),
                    (uint32_t)env->pc, (uint32_t)env->mmucr);
        }
    }
    switch (ret) {
    case MMU_ITLB_MISS:
    case MMU_DTLB_MISS_READ:
        cs->exception_index = 0x040;
        break;
    case MMU_DTLB_MULTIPLE:
    case MMU_ITLB_MULTIPLE:
        cs->exception_index = 0x140;
        break;
    case MMU_PMB_MISS:
        /* 7.8.4: a P1/P2 access without a PMB entry resets the CPU */
        qemu_log_mask(LOG_GUEST_ERROR, "sh4: PMB miss at 0x%" VADDR_PRIx
                      ", TLB reset\n", address);
        cs->exception_index = 0x140;
        break;
    case MMU_ITLB_VIOLATION:
        cs->exception_index = 0x0a0;
        break;
    case MMU_DTLB_MISS_WRITE:
        cs->exception_index = 0x060;
        break;
    case MMU_DTLB_INITIAL_WRITE:
        cs->exception_index = 0x080;
        break;
    case MMU_DTLB_VIOLATION_READ:
        cs->exception_index = 0x0a0;
        break;
    case MMU_DTLB_VIOLATION_WRITE:
        cs->exception_index = 0x0c0;
        break;
    case MMU_IADDR_ERROR:
    case MMU_DADDR_ERROR_READ:
        cs->exception_index = 0x0e0;
        break;
    case MMU_DADDR_ERROR_WRITE:
        cs->exception_index = 0x100;
        break;
    default:
        cpu_abort(cs, "Unhandled MMU fault");
    }
    cpu_loop_exit_restore(cs, retaddr);
}
/*
 * Memory-mapped PMB (7.8.5): address array H'F610 0000 (VPN[31:24], V),
 * data array H'F710 0000 (PPN[31:24], UB, V, SZ in bits 7 and 4, C, WT).
 * The entry is selected by address bits 11:8.
 */
uint32_t cpu_sh4_read_mmaped_pmb_addr(CPUSH4State *s, hwaddr addr)
{
    pmb_t *e = &s->pmb[(addr >> 8) & 0xf];

    return (uint32_t)e->vpn << 24 | e->v << 8;
}

void cpu_sh4_write_mmaped_pmb_addr(CPUSH4State *s, hwaddr addr,
                                   uint32_t mem_value)
{
    int idx = (addr >> 8) & 0xf;
    pmb_t *e = &s->pmb[idx];

    if (e->v) {
        pmb_flush_entry(s, e);
    }
    e->vpn = mem_value >> 24;
    e->v = (mem_value >> 8) & 1;
    fprintf(stderr, "[PMB] addr[%d] <= 0x%08x (VPN=0x%02x V=%d)\n",
            idx, mem_value, e->vpn, e->v);
}

uint32_t cpu_sh4_read_mmaped_pmb_data(CPUSH4State *s, hwaddr addr)
{
    pmb_t *e = &s->pmb[(addr >> 8) & 0xf];

    return (uint32_t)e->ppn << 24 | e->ub << 9 | e->v << 8 | (e->sz & 2) << 6 |
           (e->sz & 1) << 4 | e->c << 3 | e->wt;
}

void cpu_sh4_write_mmaped_pmb_data(CPUSH4State *s, hwaddr addr,
                                   uint32_t mem_value)
{
    int idx = (addr >> 8) & 0xf;
    pmb_t *e = &s->pmb[idx];

    if (e->v) {
        pmb_flush_entry(s, e);
    }
    e->ppn = mem_value >> 24;
    e->ub = (mem_value >> 9) & 1;
    e->v = (mem_value >> 8) & 1;
    e->sz = ((mem_value >> 6) & 2) | ((mem_value >> 4) & 1);
    e->c = (mem_value >> 3) & 1;
    e->wt = mem_value & 1;
    fprintf(stderr, "[PMB] data[%d] <= 0x%08x (PPN=0x%02x V=%d SZ=%d "
            "C=%d UB=%d WT=%d)\n",
            idx, mem_value, e->ppn, e->v, e->sz, e->c, e->ub, e->wt);
}

/* PASCR (7.8.6): SE bit 31, UB bits 7:0. Changing SE remaps everything. */
void cpu_sh4_write_pascr(CPUSH4State *s, uint32_t value)
{
    value &= PASCR_SE | 0xff;
    if ((s->pascr ^ value) & PASCR_SE) {
        fprintf(stderr, "[PASCR] SE %d → %d (flushing TLB)\n",
                (s->pascr >> 31) & 1, (value >> 31) & 1);
        tlb_flush(env_cpu(s));
    }
    s->pascr = value;
}

#endif /* !CONFIG_USER_ONLY */


