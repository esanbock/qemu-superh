/*
 * Renesas SH7785 (SH-4A, SH-X2 core)
 *
 * Source: SH7785 Hardware Manual REJ09B0261-0100 and SH-4A Extended
 * Functions Software Manual R01US0060EJ0200. Section numbers in comments
 * refer to the hardware manual unless noted.
 *
 * Modelled: CCN/MMU registers including TLB extended mode, 32-bit address
 * extended mode with the PMB, memory-mapped TLB and PMB arrays,
 * INTC/INTC2, SCIF0-5, TMU0-5, on-chip IL/OL/U memory.
 * Every other register listed in section 31 is a plain register with its
 * power-on reset value, and every access to it is traced, so a guest that
 * relies on real behaviour there shows up in the log.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/sysbus.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/core/or-irq.h"
#include "hw/sh4/sh.h"
#include "hw/sh4/sh7785.h"
#include "hw/intc/sh7785_intc.h"
#include "hw/pci-host/sh7785_pcic.h"
#include "hw/timer/tmu012.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "target/sh4/cpu.h"
#include "exec/cputlb.h"
#include "trace.h"

typedef struct {
    uint32_t addr;
    uint8_t size;
    uint32_t reset;
    uint8_t undefined;
    const char *name;
} SH7785Reg;

#include "sh7785_regs.h"

/*
 * DMAC (section 14): two units of six channels at H'FC80 8000 and
 * H'FCC0 8000.  A transfer runs to completion as soon as the channel
 * is enabled, whatever the request source.
 */
typedef struct SH7785Dmac {
    MemoryRegion mr, mr_a7;
    int unit;
    uint32_t sar[6], dar[6], tcr[6], chcr[6];
    uint32_t dmaor;
    uint32_t misc[0x1100 / 4];  /* SARB/DARB/TCRB, DMARS: plain storage */
    qemu_irq irq[6];
} SH7785Dmac;

struct SH7785State {
    SuperHCPU *cpu;
    SH7785Dmac dmac[2];
    MemoryRegion ccn, ccn_a7;
    MemoryRegion mmct;
    MemoryRegion regfile, regfile_a7;
    MemoryRegion il_ram, ol_ram, u_ram;
    SH7785IntcState *intc;
    SH7785PCICState *pcic;
    uint32_t ccr, qacr[2], ramcr, irmcr;
    MemoryRegion mmselr_mr;
    uint32_t mmselr;
    void (*mmselr_hook)(void *opaque, int areasel);
    void *mmselr_opaque;
    uint32_t regvals[ARRAY_SIZE(sh7785_regs)];
    unsigned int console_scif;
};

/*
 * CCN / MMU control registers, H'FF00 0000 (sections 7 and 8 of the SH-4A
 * software manual)
 */
#define CCN_PTEH    0x00
#define CCN_PTEL    0x04
#define CCN_TTB     0x08
#define CCN_TEA     0x0c
#define CCN_MMUCR   0x10
#define CCN_CCR     0x1c
#define CCN_TRA     0x20
#define CCN_EXPEVT  0x24
#define CCN_INTEVT  0x28
#define CCN_PVR     0x30
#define CCN_PTEA    0x34
#define CCN_QACR0   0x38
#define CCN_QACR1   0x3c
#define CCN_CVR     0x40
#define CCN_PRR     0x44
#define CCN_PASCR   0x70
#define CCN_RAMCR   0x74
#define CCN_IRMCR   0x78

/* MMUCR bits that can be written: LRUI, URB, URC, SQMD, SV, ME, TI, AT */
#define MMUCR_WMASK 0xfcfcff85
/* PTEA: EPR[13:8], ESZ[7:4] (7.2.6 of the software manual) */
#define PTEA_WMASK  0x00003ff0
/* CCR: ICI (bit 11) and OCI (bit 3) always read as 0 */
#define CCR_ICI     (1 << 11)
#define CCR_OCI     (1 << 3)

static uint64_t sh7785_ccn_read(void *opaque, hwaddr addr, unsigned size)
{
    SH7785State *s = opaque;
    CPUSH4State *env = &s->cpu->env;
    SuperHCPUClass *scc = SUPERH_CPU_GET_CLASS(s->cpu);

    switch (addr) {
    case CCN_PTEH:
        return env->pteh;
    case CCN_PTEL:
        return env->ptel;
    case CCN_TTB:
        return env->ttb;
    case CCN_TEA:
        return env->tea;
    case CCN_MMUCR:
        return env->mmucr;
    case CCN_CCR:
        return s->ccr;
    case CCN_TRA:
        return env->tra;
    case CCN_EXPEVT:
        return env->expevt;
    case CCN_INTEVT:
        return env->intevt;
    case CCN_PVR:
        return scc->pvr;
    case CCN_PTEA:
        return env->ptea;
    case CCN_QACR0:
    case CCN_QACR1:
        return s->qacr[(addr - CCN_QACR0) / 4];
    case CCN_CVR:
        return scc->cvr;
    case CCN_PRR:
        return scc->prr;
    case CCN_PASCR:
        return env->pascr;
    case CCN_RAMCR:
        return s->ramcr;
    case CCN_IRMCR:
        return s->irmcr;
    }
    qemu_log_mask(LOG_UNIMP, "sh7785: read of unknown CCN register "
                  "0x%" HWADDR_PRIx "\n", addr);
    return 0;
}

static void sh7785_ccn_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    SH7785State *s = opaque;
    CPUSH4State *env = &s->cpu->env;
    uint32_t old;

    switch (addr) {
    case CCN_PTEH:
        /* The softmmu TLB is not tagged with the ASID */
        if ((env->pteh & 0xff) != (val & 0xff)) {
            tlb_flush(CPU(s->cpu));
        }
        env->pteh = val;
        return;
    case CCN_PTEL:
        /* PPN[31:29] and UB (bit 9) exist only in 32-bit mode (7.8.6) */
        env->ptel = val & (env->pascr & PASCR_SE ? 0xffffffff : 0x1ffffdff);
        return;
    case CCN_TTB:
        env->ttb = val;
        return;
    case CCN_TEA:
        env->tea = val;
        return;
    case CCN_MMUCR:
        old = env->mmucr;
        env->mmucr = val & MMUCR_WMASK & ~MMUCR_TI;
        if (val & MMUCR_TI) {
            cpu_sh4_invalidate_tlb(env);
        } else if ((old ^ env->mmucr) & (MMUCR_AT | MMUCR_SV | MMUCR_ME)) {
            /* Softmmu entries depend on AT, SV and ME */
            tlb_flush(CPU(s->cpu));
        }
        return;
    case CCN_CCR:
        s->ccr = val & ~(CCR_ICI | CCR_OCI);
        sh4_exact_ccr_write(val);
        return;
    case CCN_TRA:
        env->tra = val & 0x000003fc;
        return;
    case CCN_EXPEVT:
        env->expevt = val & 0x00000fff;
        return;
    case CCN_INTEVT:
        env->intevt = val & 0x00003fff;
        return;
    case CCN_PTEA:
        env->ptea = val & PTEA_WMASK;
        return;
    case CCN_QACR0:
    case CCN_QACR1:
        s->qacr[(addr - CCN_QACR0) / 4] = val & 0x1c;
        return;
    case CCN_PASCR:
        cpu_sh4_write_pascr(env, val);
        return;
    case CCN_RAMCR:
        s->ramcr = val;
        return;
    case CCN_IRMCR:
        s->irmcr = val & 0x1f;
        return;
    case CCN_PVR:
    case CCN_CVR:
    case CCN_PRR:
        return;
    }
    qemu_log_mask(LOG_UNIMP, "sh7785: write of unknown CCN register "
                  "0x%" HWADDR_PRIx "\n", addr);
}

static const MemoryRegionOps sh7785_ccn_ops = {
    .read = sh7785_ccn_read,
    .write = sh7785_ccn_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * Memory-mapped cache, TLB and PMB arrays, H'F000 0000 - H'F7FF FFFF
 * (software manual 7.7, 7.8.5, 8.6)
 */
static uint64_t sh7785_mmct_read(void *opaque, hwaddr addr, unsigned size)
{
    SH7785State *s = opaque;
    CPUSH4State *env = &s->cpu->env;

    switch (addr >> 24) {
    case 0x0: /* IC address array */
    case 0x1: /* IC data array */
    case 0x4: /* OC address array */
    case 0x5: /* OC data array */
        return 0;       /* caches are not modelled */
    case 0x2:
        return cpu_sh4_read_mmaped_itlb_addr(env, addr);
    case 0x3:
        return cpu_sh4_read_mmaped_itlb_data(env, addr);
    case 0x6:
        if ((addr & 0x00f00000) == 0) {
            return cpu_sh4_read_mmaped_utlb_addr(env, addr);
        }
        if ((addr & 0x00f00000) == 0x00100000) {
            return cpu_sh4_read_mmaped_pmb_addr(env, addr);
        }
        break;
    case 0x7:
        if ((addr & 0x00700000) == 0) {
            return cpu_sh4_read_mmaped_utlb_data(env, addr);
        }
        if ((addr & 0x00f00000) == 0x00100000) {
            return cpu_sh4_read_mmaped_pmb_data(env, addr);
        }
        break;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "sh7785: read of reserved array address"
                  " 0x%08" HWADDR_PRIx "\n", addr + 0xf0000000);
    return 0;
}

static void sh7785_mmct_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    SH7785State *s = opaque;
    CPUSH4State *env = &s->cpu->env;

    switch (addr >> 24) {
    case 0x0:
        sh4_exact_ic_array_write(addr, val);
        return;
    case 0x4:
        sh4_exact_oc_array_write(addr, val);
        return;
    case 0x1:
    case 0x5:
        return;
    case 0x2:
        cpu_sh4_write_mmaped_itlb_addr(env, addr, val);
        return;
    case 0x3:
        cpu_sh4_write_mmaped_itlb_data(env, addr, val);
        return;
    case 0x6:
        if ((addr & 0x00f00000) == 0) {
            cpu_sh4_write_mmaped_utlb_addr(env, addr, val);
            return;
        }
        if ((addr & 0x00f00000) == 0x00100000) {
            cpu_sh4_write_mmaped_pmb_addr(env, addr, val);
            return;
        }
        break;
    case 0x7:
        if ((addr & 0x00700000) == 0) {
            cpu_sh4_write_mmaped_utlb_data(env, addr, val);
            return;
        }
        if ((addr & 0x00f00000) == 0x00100000) {
            cpu_sh4_write_mmaped_pmb_data(env, addr, val);
            return;
        }
        break;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "sh7785: write of reserved array "
                  "address 0x%08" HWADDR_PRIx "\n", addr + 0xf0000000);
}

static const MemoryRegionOps sh7785_mmct_ops = {
    .read = sh7785_mmct_read,
    .write = sh7785_mmct_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/*
 * Catch-all for the rest of H'FC00 0000 - H'FFFF FFFF: registers from
 * section 31 hold their value, everything else reads as 0.
 */
static int sh7785_reg_find(uint32_t addr)
{
    int lo = 0, hi = ARRAY_SIZE(sh7785_regs) - 1;

    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        const SH7785Reg *r = &sh7785_regs[mid];

        if (addr < r->addr) {
            hi = mid - 1;
        } else if (addr >= r->addr + r->size) {
            lo = mid + 1;
        } else {
            return mid;
        }
    }
    return -1;
}

static uint64_t sh7785_regfile_read(void *opaque, hwaddr addr, unsigned size)
{
    SH7785State *s = opaque;
    uint32_t a = 0xfc000000 + addr;
    int i = sh7785_reg_find(a);
    uint64_t val;

    if (i < 0) {
        qemu_log_mask(LOG_UNIMP, "sh7785: read of unknown register "
                      "0x%08x\n", a);
        return 0;
    }
    val = s->regvals[i] >> ((a - sh7785_regs[i].addr) * 8);
    trace_sh7785_reg_read(sh7785_regs[i].name, a, size, val);
    /* CLK-READ trace disabled for performance */
    return val;
}

static void sh7785_regfile_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    SH7785State *s = opaque;
    uint32_t a = 0xfc000000 + addr;
    int i = sh7785_reg_find(a);
    unsigned shift;
    uint64_t mask;

    if (i < 0) {
        qemu_log_mask(LOG_UNIMP, "sh7785: write of unknown register "
                      "0x%08x = 0x%" PRIx64 "\n", a, val);
        return;
    }
    trace_sh7785_reg_write(sh7785_regs[i].name, a, size, val);
    shift = (a - sh7785_regs[i].addr) * 8;
    mask = MAKE_64BIT_MASK(shift, size * 8);
    s->regvals[i] = (s->regvals[i] & ~mask) | ((val << shift) & mask);
}

static const MemoryRegionOps sh7785_regfile_ops = {
    .read = sh7785_regfile_read,
    .write = sh7785_regfile_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void sh7785_alias(MemoryRegion *sysmem, MemoryRegion *alias,
                         const char *name, MemoryRegion *mr, hwaddr p4,
                         int prio);

#define DMAC_CHCR_DE    (1u << 0)
#define DMAC_CHCR_TE    (1u << 1)
#define DMAC_CHCR_IE    (1u << 2)
#define DMAC_DMAOR_DME  (1u << 0)

static int sh7785_dmac_chan(hwaddr addr)
{
    switch (addr & ~0xf) {
    case 0x20: return 0;
    case 0x30: return 1;
    case 0x40: return 2;
    case 0x50: return 3;
    case 0x70: return 4;
    case 0x80: return 5;
    }
    return -1;
}

static void sh7785_dmac_update_irq(SH7785Dmac *d, int ch)
{
    qemu_set_irq(d->irq[ch], (d->chcr[ch] & DMAC_CHCR_TE) &&
                             (d->chcr[ch] & DMAC_CHCR_IE));
}

static void sh7785_dmac_run(SH7785Dmac *d, int ch)
{
    static const uint8_t unit_size[8] = { 1, 2, 4, 16, 32, 4, 4, 4 };
    uint32_t chcr = d->chcr[ch];
    unsigned size, sm, dm;
    uint32_t count, sar, dar, i;
    uint8_t buf[32];
    static int nlog;

    if (!(d->dmaor & DMAC_DMAOR_DME) || (d->dmaor & 6) ||
        !(chcr & DMAC_CHCR_DE) || (chcr & DMAC_CHCR_TE)) {
        return;
    }
    size = unit_size[(((chcr >> 20) & 1) << 2) | ((chcr >> 3) & 3)];
    sm = (chcr >> 12) & 3;
    dm = (chcr >> 14) & 3;
    count = d->tcr[ch] ? d->tcr[ch] : 0x1000000;
    sar = d->sar[ch];
    dar = d->dar[ch];
    if (++nlog <= 60) {
        fprintf(stderr, "[DMAC] ch%d sar=0x%08x dar=0x%08x count=%u x %u "
                "chcr=0x%08x (#%d)\n", d->unit * 6 + ch, sar, dar, count,
                size, chcr, nlog);
    }
    for (i = 0; i < count; i++) {
        address_space_read(&address_space_memory, sar,
                           MEMTXATTRS_UNSPECIFIED, buf, size);
        address_space_write(&address_space_memory, dar,
                            MEMTXATTRS_UNSPECIFIED, buf, size);
        sar += sm == 1 ? size : sm == 2 ? -size : 0;
        dar += dm == 1 ? size : dm == 2 ? -size : 0;
    }
    d->sar[ch] = sar;
    d->dar[ch] = dar;
    d->tcr[ch] = 0;
    d->chcr[ch] |= DMAC_CHCR_TE;
    sh7785_dmac_update_irq(d, ch);
}

static uint64_t sh7785_dmac_read(void *opaque, hwaddr addr, unsigned size)
{
    SH7785Dmac *d = opaque;
    int ch = sh7785_dmac_chan(addr);
    uint32_t val;

    if (ch >= 0) {
        switch (addr & 0xc) {
        case 0x0: val = d->sar[ch]; break;
        case 0x4: val = d->dar[ch]; break;
        case 0x8: val = d->tcr[ch]; break;
        default:  val = d->chcr[ch]; break;
        }
    } else if ((addr & ~3) == 0x60) {
        val = d->dmaor;
    } else {
        val = d->misc[addr >> 2];
    }
    return (val >> ((addr & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void sh7785_dmac_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    SH7785Dmac *d = opaque;
    int ch = sh7785_dmac_chan(addr);
    unsigned shift = (addr & 3) * 8;
    uint32_t mask = MAKE_64BIT_MASK(shift, size * 8);
    uint32_t *reg, old;

    if (ch >= 0) {
        switch (addr & 0xc) {
        case 0x0: reg = &d->sar[ch]; break;
        case 0x4: reg = &d->dar[ch]; break;
        case 0x8: reg = &d->tcr[ch]; break;
        default:  reg = &d->chcr[ch]; break;
        }
    } else if ((addr & ~3) == 0x60) {
        reg = &d->dmaor;
    } else {
        reg = &d->misc[addr >> 2];
    }
    old = *reg;
    *reg = (old & ~mask) | ((val << shift) & mask);
    if (ch >= 0 && (addr & 0xc) == 0xc) {
        /* TE is only cleared by software, never set */
        if (!(old & DMAC_CHCR_TE)) {
            *reg &= ~DMAC_CHCR_TE;
        }
        sh7785_dmac_update_irq(d, ch);
        sh7785_dmac_run(d, ch);
    } else if (reg == &d->dmaor) {
        for (ch = 0; ch < 6; ch++) {
            sh7785_dmac_run(d, ch);
        }
    }
}

static const MemoryRegionOps sh7785_dmac_ops = {
    .read = sh7785_dmac_read,
    .write = sh7785_dmac_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void sh7785_dmac_init(SH7785State *s, MemoryRegion *sysmem, int unit,
                             hwaddr base, int first_irq)
{
    SH7785Dmac *d = &s->dmac[unit];
    DeviceState *intc = DEVICE(s->intc);

    d->unit = unit;
    for (int ch = 0; ch < 6; ch++) {
        d->irq[ch] = qdev_get_gpio_in_named(intc, "onchip", first_irq + ch);
    }
    memory_region_init_io(&d->mr, NULL, &sh7785_dmac_ops, d, "sh7785-dmac",
                          0x1100);
    sh7785_alias(sysmem, &d->mr_a7, "sh7785-dmac-a7", &d->mr, base, 2);
}

/*
 * State after a power-on or manual reset with the mode pins selecting
 * 32-bit boot (7.9.1 of the SH-4A software manual, PPN from 7.9.1 of the
 * SH7785 manual): SE set, P1 and P2 mapped to physical 0 in 512 MiB pages.
 */
void sh7785_reset_32bit_boot(SH7785State *s)
{
    CPUSH4State *env = &s->cpu->env;

    env->pascr = PASCR_SE;
    env->pmb[0] = (pmb_t) { .vpn = 0x80, .ppn = 0x00, .v = 1, .sz = 3,
                            .c = 1, .ub = 0, .wt = 1 };
    env->pmb[1] = (pmb_t) { .vpn = 0xa0, .ppn = 0x00, .v = 1, .sz = 3,
                            .c = 0, .ub = 0, .wt = 0 };
    tlb_flush(CPU(s->cpu));
}

void sh7785_set_reg(SH7785State *s, uint32_t addr, uint32_t val)
{
    int i = sh7785_reg_find(addr);

    assert(i >= 0);
    s->regvals[i] = val;
}

/* MMSELR, H'FC40 0020 (11.4.1): writes need H'A5A5 in bits 31:16 */
static uint64_t sh7785_mmselr_read(void *opaque, hwaddr addr, unsigned size)
{
    SH7785State *s = opaque;

    return s->mmselr;
}

static void sh7785_mmselr_write(void *opaque, hwaddr addr, uint64_t val,
                                unsigned size)
{
    SH7785State *s = opaque;

    if ((val >> 16) != 0xa5a5) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh7785: MMSELR write without the "
                      "H'A5A5 code ignored (0x%" PRIx64 ")\n", val);
        return;
    }
    s->mmselr = val & 7;
    if (s->mmselr > 6) {
        qemu_log_mask(LOG_GUEST_ERROR, "sh7785: MMSELR.AREASEL 7 is "
                      "reserved\n");
    }
    if (s->mmselr_hook) {
        s->mmselr_hook(s->mmselr_opaque, s->mmselr);
    }
}

static const MemoryRegionOps sh7785_mmselr_ops = {
    .read = sh7785_mmselr_read,
    .write = sh7785_mmselr_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

void sh7785_set_mmselr_hook(SH7785State *s,
                            void (*hook)(void *opaque, int areasel),
                            void *opaque)
{
    s->mmselr_hook = hook;
    s->mmselr_opaque = opaque;
    hook(opaque, s->mmselr);
}

void sh7785_preset_mmselr(SH7785State *s, int areasel)
{
    s->mmselr = areasel;
    if (s->mmselr_hook) {
        s->mmselr_hook(s->mmselr_opaque, areasel);
    }
}

static void sh7785_alias(MemoryRegion *sysmem, MemoryRegion *alias,
                         const char *name, MemoryRegion *mr, hwaddr p4,
                         int prio)
{
    memory_region_add_subregion_overlap(sysmem, p4, mr, prio);
    memory_region_init_alias(alias, NULL, name, mr, 0,
                             memory_region_size(mr));
    memory_region_add_subregion_overlap(sysmem, A7ADDR(p4), alias, prio);
}

static void sh7785_map_sysbus(MemoryRegion *sysmem, SysBusDevice *sb, int n,
                              hwaddr p4)
{
    MemoryRegion *mr = sysbus_mmio_get_region(sb, n);
    MemoryRegion *alias = g_new(MemoryRegion, 1);

    memory_region_add_subregion(sysmem, p4, mr);
    memory_region_init_alias(alias, NULL, "a7-alias", mr, 0,
                             memory_region_size(mr));
    memory_region_add_subregion(sysmem, A7ADDR(p4), alias);
}

/*
 * PCIC (section 13): registers at H'FE04 0000, PCI memory space 0 at
 * H'FD00 0000, I/O at H'FE20 0000, memory space 2 at physical H'C000 0000.
 * Memory space 1 (area 4) is mapped by the board as MMSELR selects.
 */
static void sh7785_pcic_init(SH7785State *s, MemoryRegion *sysmem)
{
    DeviceState *dev = qdev_new(TYPE_SH7785_PCIC);
    SysBusDevice *sb = SYS_BUS_DEVICE(dev);
    DeviceState *intc = DEVICE(s->intc);

    sysbus_realize_and_unref(sb, &error_fatal);
    s->pcic = SH7785_PCIC(dev);
    sh7785_alias(sysmem, g_new(MemoryRegion, 1), "sh7785-pcic-a7",
                 sysbus_mmio_get_region(sb, SH7785_PCIC_MMIO_REGS),
                 0xfe040000, 1);
    sh7785_alias(sysmem, g_new(MemoryRegion, 1), "sh7785-pcic.mem0-a7",
                 sysbus_mmio_get_region(sb, SH7785_PCIC_MMIO_MEM0),
                 0xfd000000, 1);
    sh7785_alias(sysmem, g_new(MemoryRegion, 1), "sh7785-pcic.io-a7",
                 sysbus_mmio_get_region(sb, SH7785_PCIC_MMIO_IO),
                 0xfe200000, 1);
    memory_region_add_subregion(sysmem, 0xc0000000,
                        sysbus_mmio_get_region(sb, SH7785_PCIC_MMIO_MEM2));
    for (int i = 0; i < 4; i++) {
        sysbus_connect_irq(sb, i, qdev_get_gpio_in_named(intc, "onchip",
                                                 SH7785_IRQ_PCIINTA + i));
    }
}

/* SCIF0-5 at H'FFEA 0000 + n * H'1 0000 (section 21) */
static void sh7785_scif_init(SH7785State *s, MemoryRegion *sysmem, int n)
{
    static const int single[4] = {
        SH7785_IRQ_SCIF2, SH7785_IRQ_SCIF3, SH7785_IRQ_SCIF4, SH7785_IRQ_SCIF5
    };
    DeviceState *dev = qdev_new(TYPE_SH_SERIAL);
    DeviceState *intc = DEVICE(s->intc);
    SysBusDevice *sb = SYS_BUS_DEVICE(dev);

    dev->id = g_strdup_printf("scif%d", n);
    qdev_prop_set_chr(dev, "chardev",
                      serial_hd(n == s->console_scif ? 0 :
                                n < s->console_scif ? n + 1 : n));
    qdev_prop_set_uint8(dev, "features",
                        SH_SERIAL_FEAT_SCIF | SH_SERIAL_FEAT_FIFODATA);
    sysbus_realize_and_unref(sb, &error_fatal);
    sh7785_map_sysbus(sysmem, sb, 0, 0xffea0000 + n * 0x10000);

    if (n < 2) {
        int base = n == 0 ? SH7785_IRQ_ERI0 : SH7785_IRQ_ERI1;

        qdev_connect_gpio_out_named(dev, "eri", 0,
            qdev_get_gpio_in_named(intc, "onchip", base));
        qdev_connect_gpio_out_named(dev, "rxi", 0,
            qdev_get_gpio_in_named(intc, "onchip", base + 1));
        qdev_connect_gpio_out_named(dev, "bri", 0,
            qdev_get_gpio_in_named(intc, "onchip", base + 2));
        qdev_connect_gpio_out_named(dev, "txi", 0,
            qdev_get_gpio_in_named(intc, "onchip", base + 3));
    } else {
        /* SCIF2-5 have one INTEVT code for all four sources (table 10.1) */
        DeviceState *or = qdev_new(TYPE_OR_IRQ);

        qdev_prop_set_uint16(or, "num-lines", 4);
        qdev_realize_and_unref(or, NULL, &error_fatal);
        qdev_connect_gpio_out(or, 0,
            qdev_get_gpio_in_named(intc, "onchip", single[n - 2]));
        qdev_connect_gpio_out_named(dev, "eri", 0, qdev_get_gpio_in(or, 0));
        qdev_connect_gpio_out_named(dev, "rxi", 0, qdev_get_gpio_in(or, 1));
        qdev_connect_gpio_out_named(dev, "bri", 0, qdev_get_gpio_in(or, 2));
        qdev_connect_gpio_out_named(dev, "txi", 0, qdev_get_gpio_in(or, 3));
    }
}

SH7785State *sh7785_init(SuperHCPU *cpu, MemoryRegion *sysmem,
                         uint32_t pclk_hz, unsigned int console_scif)
{
    SH7785State *s = g_new0(SH7785State, 1);
    DeviceState *intc;
    SysBusDevice *sb;
    int i;

    s->cpu = cpu;
    assert(console_scif < 6);
    s->console_scif = console_scif;
    for (i = 0; i < ARRAY_SIZE(sh7785_regs); i++) {
        s->regvals[i] = sh7785_regs[i].reset;
    }

    /* Catch-all register file below everything else */
    memory_region_init_io(&s->regfile, NULL, &sh7785_regfile_ops, s,
                          "sh7785-regs", 64 * MiB);
    sh7785_alias(sysmem, &s->regfile_a7, "sh7785-regs-a7", &s->regfile,
                 0xfc000000, -1);

    memory_region_init_io(&s->ccn, NULL, &sh7785_ccn_ops, s, "sh7785-ccn",
                          0x100);
    sh7785_alias(sysmem, &s->ccn_a7, "sh7785-ccn-a7", &s->ccn, 0xff000000, 0);

    memory_region_init_io(&s->mmselr_mr, NULL, &sh7785_mmselr_ops, s,
                          "sh7785-mmselr", 4);
    memory_region_add_subregion(sysmem, 0xfc400020, &s->mmselr_mr);

    memory_region_init_io(&s->mmct, NULL, &sh7785_mmct_ops, s,
                          "sh7785-cache-tlb", 128 * MiB);
    memory_region_add_subregion(sysmem, 0xf0000000, &s->mmct);

    /* On-chip memory (9.1): OL 16 KiB, IL 8 KiB, U 128 KiB */
    memory_region_init_ram(&s->ol_ram, NULL, "sh7785-ol-ram", 16 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0xe500e000, &s->ol_ram);
    memory_region_init_ram(&s->il_ram, NULL, "sh7785-il-ram", 8 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0xe5200000, &s->il_ram);
    memory_region_init_ram(&s->u_ram, NULL, "sh7785-u-ram", 128 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, 0xe55f0000, &s->u_ram);

    /* INTC (section 10) */
    intc = qdev_new(TYPE_SH7785_INTC);
    object_property_set_link(OBJECT(intc), "cpu", OBJECT(cpu), &error_abort);
    sb = SYS_BUS_DEVICE(intc);
    sysbus_realize_and_unref(sb, &error_fatal);
    s->intc = SH7785_INTC(intc);
    sh7785_map_sysbus(sysmem, sb, 0, 0xffd00000);
    sh7785_map_sysbus(sysmem, sb, 1, 0xffd30000);
    sh7785_map_sysbus(sysmem, sb, 2, 0xffd40000);
    cpu->env.intc_handle = s->intc;
    cpu->env.intc_get_vector = sh7785_intc_get_vector;

    /* TMU0-2 and TMU3-5 (section 18), clocked by Pck */
    tmu012_init(sysmem, 0xffd80000, TMU012_FEAT_3CHAN, pclk_hz,
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI0),
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI1),
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI2),
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TICPI2));
    tmu012_init(sysmem, 0xffdc0000, TMU012_FEAT_3CHAN, pclk_hz,
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI3),
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI4),
                qdev_get_gpio_in_named(intc, "onchip", SH7785_IRQ_TUNI5),
                NULL);

    sh7785_dmac_init(s, sysmem, 0, 0xfc808000, SH7785_IRQ_DMINT0);
    sh7785_dmac_init(s, sysmem, 1, 0xfcc08000, SH7785_IRQ_DMINT6);

    for (i = 0; i < 6; i++) {
        sh7785_scif_init(s, sysmem, i);
    }
    sh7785_pcic_init(s, sysmem);
    return s;
}

SH7785PCICState *sh7785_pcic(SH7785State *s)
{
    return s->pcic;
}

qemu_irq sh7785_irq_pin(SH7785State *s, int n)
{
    return qdev_get_gpio_in_named(DEVICE(s->intc), "irq", n);
}

qemu_irq sh7785_irl_input(SH7785State *s)
{
    return qdev_get_gpio_in_named(DEVICE(s->intc), "irl", 0);
}
