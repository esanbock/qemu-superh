/*
 * BMW CIC (Car Information Computer) — Harman/Becker L6 platform
 *
 * SH7785 (SH-4A) running QNX 6.3.2.  The CIC uses the same SoC as the
 * SH7785LCR evaluation board but with different external peripherals:
 *
 *   0x08000000  256 MiB DDR by default (the real unit has more)
 *   0xFFE00000  SCIF0 — serial console / debug
 *   0xFFEB0000  SCIF1 — secondary serial
 *   PCI slot    Fujitsu Carmine 2D GPU (stubbed)
 *   IDE/SATA    75 GB HDD (navi, cddb, data, user, media, debug)
 *   NOR flash   8 partitions (p0..p7)
 *
 * With -kernel the decompressed QNX IFS is loaded at the CIC's
 * image_paddr (0x08010000) and entered at startup_vaddr (0x880138E0).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "cpu.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/sh4/sh.h"
#include "hw/sh4/sh7785.h"
#include "hw/pci-host/sh7785_pcic.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_device.h"
#include "hw/sh4/bmw_cic_dm642.h"
#include "hw/core/sysbus.h"
#include "hw/sh4/bmw_cic_fpga.h"
#include "net/net.h"
#include "system/blockdev.h"
#include "hw/block/flash.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "qemu/timer.h"

/*
 * CIC memory map (29-bit mode).  The QNX startup header says
 * image_paddr = ram_paddr = 0x0801_0000, and the startup code
 * requests 84 MB with "-n84M".
 */
#define CIC_RAM_BASE    0x08000000
#define CIC_RAM_SIZE        (384 * MiB)
#define CIC_RAM_LOW_SIZE    (256 * MiB)     /* visible at 0x08000000 */
#define CIC_RAM_HIGH_BASE   0x58000000      /* the rest */
#define CIC_FLASH_SIZE  (128 * MiB)

/* QNX startup header values from the CIC IFS */
#define QNX_IMAGE_PADDR     0x08010000
#define QNX_STARTUP_VADDR   0x880138E0

#define FRQCR0              0xffc80000
#define FRQMR1              0xffc80014
/* clock mode 16 as the CIC's dev-nvram expects to read it back */
#define FRQMR1_MODE16       0x122524f8
#define PCLK_HZ             50000000

#define TYPE_BMW_CIC_MACHINE MACHINE_TYPE_NAME("bmw-cic")
OBJECT_DECLARE_SIMPLE_TYPE(BMWCICMachineState, BMW_CIC_MACHINE)

struct BMWCICMachineState {
    MachineState parent_obj;

    SuperHCPU *cpu;
    SH7785State *soc;
    PCIDevice *carmine;
    uint32_t vector;
    bool kernel;
    MemoryRegion ram;
    MemoryRegion ram2;
    MemoryRegion null_page;
    PCIDevice *fpga;
    uint64_t ram_size;
    uint64_t ram2_size;
};

static MemoryRegion *cic_ram_ref;

static int cic_reset_count;

static void cic_cpu_reset(void *opaque)
{
    BMWCICMachineState *s = opaque;
    CPUSH4State *env = &s->cpu->env;
    fprintf(stderr, "[CIC] cic_cpu_reset called (#%d)\n", ++cic_reset_count);

    cpu_reset(CPU(s->cpu));

    /*
     * The CIC IPL configures PMB entries before jumping to QNX startup.
     * The startup code later enables PASCR.SE (32-bit addressing), at
     * which point P1/P2 accesses go through the PMB.  Without these
     * entries, the first P1 instruction fetch after SE=1 causes a PMB
     * miss which resets the CPU.
     *
     * Map P1 (0x80000000, cached) and P2 (0xA0000000, uncached) as
     * 512 MiB identity windows to physical 0x00000000, matching the
     * 29-bit address space layout.
     */
    env->pmb[0] = (pmb_t) { .vpn = 0x80, .ppn = 0x00, .v = 1,
                             .sz = 3, .c = 1, .ub = 0, .wt = 0 };
    env->pmb[1] = (pmb_t) { .vpn = 0xa0, .ppn = 0x00, .v = 1,
                             .sz = 3, .c = 0, .ub = 0, .wt = 0 };

    env->pc = s->vector;

    if (s->carmine) {
        extern QEMUTimer cic_bar_timer;
        timer_mod(&cic_bar_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1);
    }

}

PCIDevice *cic_carmine_ref;
QEMUTimer cic_bar_timer;

static void cic_bar_check(void *opaque)
{
    PCIDevice *d = opaque;
    fprintf(stderr, "[CIC] BAR check: BAR2=0x%08x BAR3=0x%08x CMD=0x%04x\n",
            pci_get_long(d->config + PCI_BASE_ADDRESS_2),
            pci_get_long(d->config + PCI_BASE_ADDRESS_3),
            pci_get_word(d->config + PCI_COMMAND));
}

static SuperHCPU *cic_cpu_ref;
static QEMUTimer cic_pc_sampler;
static int cic_sample_count;

static void cic_pc_sample(void *opaque)
{
    if (!cic_cpu_ref) return;
    cic_sample_count++;

    if (cic_sample_count <= 15) {
        fprintf(stderr, "[CIC] PC sample #%d: PC=0x%08x\n",
                cic_sample_count, (uint32_t)cic_cpu_ref->env.pc);
    }

    /* Periodic BAR check every 5 seconds */
    if (cic_carmine_ref && (cic_sample_count % 5 == 0) && cic_sample_count <= 120) {
        PCIDevice *d = cic_carmine_ref;
        fprintf(stderr, "[CIC] BAR@%ds: BAR2=0x%08x BAR3=0x%08x CMD=0x%04x\n",
                cic_sample_count,
                pci_get_long(d->config + PCI_BASE_ADDRESS_2),
                pci_get_long(d->config + PCI_BASE_ADDRESS_3),
                pci_get_word(d->config + PCI_COMMAND));
    }

    if (cic_sample_count == 5) {
        CPUSH4State *env = &cic_cpu_ref->env;
        fprintf(stderr, "[CIC] PASCR=0x%08x (SE=%d) MMUCR=0x%08x\n",
                env->pascr, (env->pascr >> 31) & 1, env->mmucr);
        fprintf(stderr, "[CIC] PMB entries after boot:\n");
        for (int i = 0; i < 16; i++) {
            if (env->pmb[i].v) {
                fprintf(stderr, "  PMB[%d]: VPN=0x%02x PPN=0x%02x SZ=%d "
                        "C=%d UB=%d WT=%d\n",
                        i, env->pmb[i].vpn, env->pmb[i].ppn,
                        env->pmb[i].sz, env->pmb[i].c,
                        env->pmb[i].ub, env->pmb[i].wt);
            }
        }
        if (cic_ram_ref) {
            uint8_t *ram = memory_region_get_ram_ptr(cic_ram_ref);
            if (ram) {
                uint8_t *sp = ram + 0xa000;
                fprintf(stderr, "[CIC] Syspage header (offset 0xa000, "
                        "0x%x bytes):\n",
                        (unsigned)(sp[0] | (sp[1] << 8)));
                int hdr_sz = sp[0] | (sp[1] << 8);
                if (hdr_sz > 256) hdr_sz = 256;
                for (int i = 0; i < hdr_sz; i += 16) {
                    fprintf(stderr, "  %04x:", i);
                    for (int j = 0; j < 16 && i+j < hdr_sz; j++)
                        fprintf(stderr, " %02x", sp[i + j]);
                    fprintf(stderr, "\n");
                }
                /* Dump all entry_info pairs */
                fprintf(stderr, "[CIC] Entry info table:\n");
                for (int i = 8; i + 3 < hdr_sz; i += 4) {
                    uint16_t eoff = sp[i] | (sp[i+1] << 8);
                    uint16_t esz = sp[i+2] | (sp[i+3] << 8);
                    if (eoff || esz)
                        fprintf(stderr, "  hdr[0x%02x] => sp+0x%04x "
                                "size=0x%04x\n", i, eoff, esz);
                }
                uint16_t total = sp[2] | (sp[3] << 8);
                fprintf(stderr, "[CIC] Syspage total_size=0x%04x\n", total);
                /* Dump the asinfo section — it's the one at hdr[0x0c]
                 * (sp+0x02e0, 512 bytes) based on data analysis. */
                {
                    uint16_t as_off = sp[0x0c] | (sp[0x0d] << 8);
                    uint16_t as_sz  = sp[0x0e] | (sp[0x0f] << 8);
                    fprintf(stderr, "[CIC] Section at hdr[0x0c]: "
                            "sp+0x%04x size=0x%04x\n", as_off, as_sz);
                    /* Parse as 32-byte entries: u64 start, u64 end,
                     * u16 owner, u16 name, u16 attr, u16 prio, u64 pad */
                    for (unsigned e = 0; e + 31 < as_sz; e += 32) {
                        uint8_t *p = sp + as_off + e;
                        uint64_t s64 = p[0]|(p[1]<<8)|(p[2]<<16)|
                                       ((uint64_t)p[3]<<24)|
                                       ((uint64_t)p[4]<<32)|
                                       ((uint64_t)p[5]<<40);
                        uint64_t e64 = p[8]|(p[9]<<8)|(p[10]<<16)|
                                       ((uint64_t)p[11]<<24)|
                                       ((uint64_t)p[12]<<32)|
                                       ((uint64_t)p[13]<<40);
                        uint16_t own = p[16] | (p[17] << 8);
                        uint16_t nam = p[18] | (p[19] << 8);
                        uint16_t attr = p[20] | (p[21] << 8);
                        fprintf(stderr, "  [%2u] 0x%09lx-0x%09lx "
                                "own=%04x name=%04x attr=%04x",
                                e / 32, (unsigned long)s64,
                                (unsigned long)e64, own, nam, attr);
                        /* raw hex of entry */
                        fprintf(stderr, " |");
                        for (int j = 0; j < 32; j++)
                            fprintf(stderr, "%02x", p[j]);
                        fprintf(stderr, "|\n");
                    }
                }
            }
        }
    }

    timer_mod(&cic_pc_sampler,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000000LL);
}


static void cic_exit_dump(void)
{
    if (!cic_ram_ref) return;
    void *ram = memory_region_get_ram_ptr(cic_ram_ref);
    if (!ram) return;
    /* Syspage at physical 0x0800a000 → RAM offset 0xa000 */
    uint32_t *sp = (uint32_t *)((uint8_t *)ram + 0xa000);
    uint16_t total_size = *(uint16_t *)((uint8_t *)ram + 0xa002);
    /* Dump qtime section from syspage at offset 0x0128 */
    uint32_t *qt = (uint32_t *)((uint8_t *)ram + 0xa000 + 0x0128);
    fprintf(stderr, "\n=== QTIME DUMP (syspage+0x0128) ===\n");
    for (int i = 0; i < 32; i++) {
        if (i % 4 == 0) fprintf(stderr, "%04x: ", i * 4);
        fprintf(stderr, "%08x ", qt[i]);
        if (i % 4 == 3) fprintf(stderr, "\n");
    }
    fprintf(stderr, "=== END QTIME ===\n");

    /* Dump the syspage + 2KB beyond for callout stubs */
    int dump_size = total_size + 2048;
    int words = dump_size / 4;
    if (words > 2048) words = 2048;
    fprintf(stderr, "\n=== SYSPAGE DUMP (phys 0x0800a000, total=%d, dump=%d) ===\n",
            total_size, dump_size);
    for (int i = 0; i < words; i++) {
        if (i % 4 == 0) fprintf(stderr, "%04x: ", i * 4);
        fprintf(stderr, "%08x ", sp[i]);
        if (i % 4 == 3) fprintf(stderr, "\n");
    }
    fprintf(stderr, "=== END SYSPAGE ===\n");
}

static void cic_init(MachineState *machine)
{
    BMWCICMachineState *s = BMW_CIC_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();

    /* Create the CPU */
    s->cpu = SUPERH_CPU(cpu_create(machine->cpu_type));
    s->vector = 0xa0000000;
    qemu_register_reset(cic_cpu_reset, s);

    /*
     * DDR.  The SH7785's DDR lives in the 32-bit address space; the 256 MiB
     * from 0x48000000 are also visible in the 29-bit space at 0x08000000,
     * where QNX is linked to run.  The CIC's QNX startup takes one RAM
     * size (the image carries it in a startup-info entry, see below) and
     * for more than 256 MiB keeps the first 256 MiB at 0x08000000 and
     * expects the rest at 0x58000000, right after the aliased part.
     *
     * The default is 384 MiB: 256 at 0x08000000 and 128 at 0x58000000.
     * That is what the unit's PCI server sets the bus-master windows up
     * for (PCI 0x40000000-0x5fffffff, the 32-bit view of a 512 MiB DDR
     * whose first 128 MiB have no 29-bit address).  Drivers allocate from
     * the top of memory: with 512 MiB the Ethernet driver's descriptors
     * land above 0x60000000, outside the window, and with 1 GiB the DSP
     * driver's 32-bit mem_offset() call fails above 0x7fffffff.
     * CIC_RAM_MB overrides the size.
     */
    s->ram_size = CIC_RAM_SIZE;
    if (getenv("CIC_RAM_MB")) {
        s->ram_size = (uint64_t)atoi(getenv("CIC_RAM_MB")) * MiB;
    }
    memory_region_init_ram(&s->ram, NULL, "bmw-cic.ram",
                           MIN(s->ram_size, CIC_RAM_LOW_SIZE), &error_fatal);
    memory_region_add_subregion(sysmem, CIC_RAM_BASE, &s->ram);
    if (s->ram_size > CIC_RAM_LOW_SIZE) {
        s->ram2_size = s->ram_size - CIC_RAM_LOW_SIZE;
        memory_region_init_ram(&s->ram2, NULL, "bmw-cic.ram-high",
                               s->ram2_size, &error_fatal);
        memory_region_add_subregion(sysmem, CIC_RAM_HIGH_BASE, &s->ram2);
    }

    /*
     * 4 KiB scratch RAM at PA 0 — catches NULL-pointer accesses.
     *
     * When a user process has a corrupted stack pointer (r15 near
     * zero), the QNX kernel's TLB-miss exception handler tries to
     * access memory through r15 before switching to the kernel stack.
     * Without physical memory at PA 0, this causes an infinite
     * double-fault loop.  A small RAM region here lets the handler
     * proceed and deliver SIGSEGV to the offending process.
     */
    {
        DriveInfo *dinfo = drive_get(IF_PFLASH, 0, 0);

        if (dinfo) {
            /*
             * NOR flash at physical 0: two Spansion S29GL512N (x16) side
             * by side on the 32-bit bus, 128 MiB, 256 KiB erase units
             * (the IPL names the part; the F3S partitions use 256 KiB
             * units).  Layout: IPL, F3S partitions, the boot IFS at
             * 0x280000, a second imagefs at 0x740000, BIOSCTRL at the top.
             */
            pflash_cfi02_register_with_device_width(
                0, "bmw-cic.flash", CIC_FLASH_SIZE,
                blk_by_legacy_dinfo(dinfo), 256 * KiB, 1, 4, 2,
                0x0001, 0x227e, 0x2223, 0x2201, 0x555, 0x2aa, 0);
        } else {
            memory_region_init_ram(&s->null_page, NULL, "bmw-cic.null-page",
                                   4096, &error_fatal);
            memory_region_add_subregion(sysmem, 0, &s->null_page);
        }
    }

    cic_ram_ref = &s->ram;
    cic_cpu_ref = s->cpu;
    atexit(cic_exit_dump);

    timer_init_ns(&cic_pc_sampler, QEMU_CLOCK_VIRTUAL, cic_pc_sample, NULL);
    timer_mod(&cic_pc_sampler,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000000LL);


    /*
     * SH7785 SoC: INTC, SCIF0-5, TMU0-5, PCI host, on-chip RAM.
     * Console on SCIF0 (the CIC's debug serial).
     */
    s->soc = sh7785_init(s->cpu, sysmem, PCLK_HZ, 0);
    sh7785_set_reg(s->soc, FRQCR0, FRQMR1_MODE16);
    sh7785_set_reg(s->soc, FRQMR1, FRQMR1_MODE16);

    /* 29-bit mode: tell the SoC MMSELR.AREASEL = 010 (area 2 = DDR) */
    sh7785_preset_mmselr(s->soc, 2);

    /*
     * The IPL normally configures the watchdog timer before handing off.
     * QNX startup checks (WDTCSR & 0xE0) == 0xE0 and spins if not set.
     */
    sh7785_set_reg(s->soc, 0xffcc0004, 0xe0);  /* WDTCSR */

    /*
     * Fujitsu Carmine GPU at PCI slot 0.
     *
     * The PCI server hardcodes MBR2=0xC0000000 and allocates BAR0
     * there — we can't redirect this.  Map both mem1 (P0, 256 MiB)
     * and mem2 (P3, 512 MiB) so CPU accesses to either reach the
     * PCI bus.  BAR2 (VRAM, 128 MiB) is preset at 0x18000000 (mem1).
     */
    {
        SH7785PCICState *pcic = sh7785_pcic(s->soc);
        PCIBus *pci_bus = PCI_HOST_BRIDGE(pcic)->bus;

        {
            SysBusDevice *sb = SYS_BUS_DEVICE(pcic);
            MemoryRegion *mem1 = sysbus_mmio_get_region(sb,
                                                SH7785_PCIC_MMIO_MEM1);
            /* PCI memory space 1 sits where RAM beyond 128 MiB goes */
            if (s->ram_size <= 128 * MiB) {
                memory_region_add_subregion(sysmem, 0x10000000, mem1);
            }
            /* mem2 at 0xC0000000 is already mapped by sh7785 SoC init */
        }

        sh7785_pcic_preset_windows(pcic,
            0xDF000000, 0x00FC0000,  /* MBR0/MBMR0: 16 MiB, the FPGA BAR */
            0xC0000000, 0x1FFC0000,  /* MBR2/MBMR2: 512 MiB at 0xC0000000 */
            0xFE200000, 0x001C0000); /* IOBR/IOBMR: 2 MiB I/O */
        pcic->mbr_preset[1]  = 0x10000000;
        pcic->mbmr_preset[1] = 0x0FFC0000;  /* 256 MiB */
        pcic->mbr[1]  = 0x10000000;
        pcic->mbmr[1] = 0x0FFC0000;
        /*
         * The QNX PCI driver sets DMA target0 to 128 MiB (0x08000000-
         * 0x0FFFFFFF) and target1 to 512 MiB (0x40000000-0x5FFFFFFF).
         * With 256 MiB low RAM (0x08000000-0x17FFFFFF), addresses
         * 0x10000000-0x3FFFFFFF fall in a gap.  Bridge it so DMA to
         * any part of RAM succeeds.
         */
        sh7785_pcic_add_dma_passthrough(pcic, 0x10000000,
                                        0x40000000 - 0x10000000);
        s->carmine = pci_create_simple(pci_bus,
                                       PCI_DEVFN(0, 0), "carmine");
        cic_carmine_ref = s->carmine;

        extern void carmine_preset_bars(PCIDevice *, uint32_t, uint32_t);
        /*
         * Firmware-style assignment: the QNX PCI server only allocates the
         * first BAR itself and expects BAR2 (VRAM) and BAR3 (registers) to
         * be set up already.  Both go in PCI memory window 2.
         */
        carmine_preset_bars(s->carmine, 0xC0000000, 0xC8000000);

        /*
         * Board FPGA (PCI 10EE:7534) in slot 1, placed by the firmware
         * at PCI 0xDF000000 (CPU 0xFD000000 through memory window 0).  It encodes the board's interrupt sources onto
         * IRL3-0: the Carmine is source 4 (QNX vector 4, INTEVT 0x280),
         * per "setirq -s 0 -f 0 -i 4" in pci-l6_B001.cfg.
         */
        s->fpga = pci_new(PCI_DEVFN(1, 0), TYPE_CIC_FPGA);
        cic_fpga_setup(s->fpga, 0xdf000000, sh7785_irl_input(s->soc));
        pci_realize_and_unref(s->fpga, pci_bus, &error_fatal);
        /* -drive if=ide,index=0 is the hard disk, index=1 the DVD */
        cic_fpga_attach_drives(s->fpga, drive_get(IF_IDE, 0, 0),
                               drive_get(IF_IDE, 0, 1));

        extern void carmine_set_irq(PCIDevice *, qemu_irq);
        carmine_set_irq(s->carmine,
                        qdev_get_gpio_in(DEVICE(s->fpga),
                                         CIC_FPGA_IRQ_CARMINE));

        /*
         * Ethernet: a Micrel KSZ8841 (devn-micrel8841.so).  Slot 5 is the
         * one pci-l6_B001.cfg gives interrupt source 2 ("setirq -s 5 -f 0
         * -i 2"); which slot the chip really sits in is not known.
         */
        {
            PCIDevice *eth = pci_new(PCI_DEVFN(5, 0), "ksz8841-pci");
            NetClientState *diag = qemu_find_netdev("diag");

            /*
             * The real CIC uses a 2-port Micrel KSZ8842 (dual MAC): en0 is the
             * link-local port, en1 (160.48.199.99 = front.l6.bmw) is the
             * diagnostic port.  When a second backend named "diag" is present,
             * model the 8842 so the coded firmware brings en1 up and its
             * telnetd becomes reachable, exactly as on the car.  Otherwise the
             * device stays a single-port 8841 (en0 only).
             */
            if (diag) {
                qdev_prop_set_bit(DEVICE(eth), "dual", true);
                qdev_prop_set_netdev(DEVICE(eth), "netdev2", diag);
            }
            qemu_configure_nic_device(DEVICE(eth), true, NULL);
            pci_realize_and_unref(eth, pci_bus, &error_fatal);
            qdev_connect_gpio_out(DEVICE(eth), 0,
                                  qdev_get_gpio_in(DEVICE(s->fpga),
                                                   CIC_FPGA_IRQ_ETH));
        }

        /*
         * Video DSP: a TI DM642 (dspipc-dm642.so attaches 104C:9065).  Its
         * slot is not known either; slot 6 is a single-function one in
         * pci-l6_B001.cfg, with interrupt source 0.  The PCI server leaves
         * its BARs alone, so they are placed here, in memory window 2
         * behind the Carmine.  CIC_NO_DM642 leaves the chip out.
         */
        if (!getenv("CIC_NO_DM642")) {
            PCIDevice *dsp = pci_new(PCI_DEVFN(6, 0), TYPE_CIC_DM642);

            cic_dm642_setup(dsp, 0xd0000000, 0xd0800000,
                            qdev_get_gpio_in(DEVICE(s->fpga), 0));
            pci_realize_and_unref(dsp, pci_bus, &error_fatal);
            /*
             * The DSP's video port is the second input of the capture
             * unit (videoctrl-L6.cfg), which devg-carmine takes from the
             * Carmine's shared RGB/656 port; the first, the 656-only
             * port, has the analogue video decoder.
             */
            if (s->carmine) {
                typedef bool (*VideoSource)(void *, const uint8_t **, int *,
                                            int *);
                extern void carmine_set_video_source(PCIDevice *, int,
                                                     VideoSource, void *);
                carmine_set_video_source(s->carmine, 1,
                                         cic_dm642_video_frame, dsp);
            }
        }

        timer_init_ns(&cic_bar_timer, QEMU_CLOCK_VIRTUAL,
                       cic_bar_check, s->carmine);
    }

    /*
     * Load the QNX IFS.  It is not ELF — it starts with the QNX startup
     * header (signature 0x00FF7EEB).  We load it raw at the physical
     * address the IPL would place it and enter at startup_vaddr.
     */
    if (machine->kernel_filename) {
        int64_t fsize = get_image_size(machine->kernel_filename, NULL);
        if (fsize < 0) {
            error_report("could not stat QNX IFS '%s'",
                         machine->kernel_filename);
            exit(1);
        }
        uint8_t *buf = g_malloc(fsize);
        if (load_image_size(machine->kernel_filename, buf, fsize) != fsize) {
            error_report("could not load QNX IFS '%s'",
                         machine->kernel_filename);
            exit(1);
        }

        /*
         * Patch the startup code's device memory range table:
         * 1) Extend range 2: 0x10000000-0x1BFFFFFF → 0x10000000-0x1FFFFFFF
         *    so BAR2 (128 MiB at 0x18000000) fits in P0 device memory.
         * 2) Widen range 3: 0x1F000000-0x1FFFFFFF → 0xC0000000-0xDFFFFFFF
         *    so BAR0 (2 MiB, PCI server allocates at 0xC0000000) has
         *    P3 device memory for mmap_device_memory.
         *
         * NOTE: In the IFS, the range table stores range 3 as
         * (end, start) — 0x1FFFFFFF then 0x1F000000.
         */
        {
            uint8_t pat[] = { 0x00,0x00,0x00,0x10,  /* start: 0x10000000 */
                              0xFF,0xFF,0xFF,0x1B }; /* end: 0x1BFFFFFF */
            uint8_t *p = memmem(buf, fsize, pat, sizeof(pat));
            if (p) {
                p[7] = 0x1F;  /* end: 0x1BFFFFFF → 0x1FFFFFFF */
                fprintf(stderr, "[CIC] Patched IFS: P0 device memory "
                        "extended to 0x1FFFFFFF\n");
            } else {
                fprintf(stderr, "[CIC] WARNING: P0 device memory pattern "
                        "not found\n");
            }
        }
        {
            uint8_t pat[] = { 0xFF,0xFF,0xFF,0x1F,  /* end: 0x1FFFFFFF */
                              0x00,0x00,0x00,0x1F }; /* start: 0x1F000000 */
            uint8_t *p = memmem(buf, fsize, pat, sizeof(pat));
            if (p) {
                p[3] = 0xDF;   /* end:   0x1FFFFFFF → 0xDFFFFFFF */
                p[7] = 0xC0;   /* start: 0x1F000000 → 0xC0000000 */
                fprintf(stderr, "[CIC] Patched IFS: P3 device memory "
                        "0xC0000000-0xDFFFFFFF\n");
            } else {
                fprintf(stderr, "[CIC] WARNING: P3 device memory pattern "
                        "not found\n");
            }
        }

        /*
         * Startup info "RAM" entry (type 1, 12 bytes: base, size) that an
         * earlier patch of the image set to 128 MiB at 0x08000000.
         */
        {
            static const uint8_t pat[] = { 0x01, 0x00, 0x0c, 0x00,
                                           0x00, 0x00, 0x00, 0x08 };
            uint8_t *p = memmem(buf, 0x100, pat, sizeof(pat));
            if (p) {
                stl_le_p(p + 8, s->ram_size);
                fprintf(stderr, "[CIC] Patched IFS: startup RAM size "
                        "%" PRIu64 " MiB\n", s->ram_size / MiB);
            }
        }

        /*
         * NOTE: imagefs directory offsets are relative to the image
         * header at file offset 0xd108, not to the start of the file.
         * The config files in the IFS are intact; do not patch them.
         */

        /*
         * Disable pci-sh7785's dlopen("pci-sh7785.so") by NUL-ing out the
         * target filename.  The .so normally lives on the EFS partition which
         * we don't emulate.  When dlopen fails (returns NULL), the PCI server
         * falls back to its built-in PCIC code instead of trying to call the
         * missing pci_entry symbol from the .so (which would crash).
         */
        {
            const char target[] = "pci-sh7785.so";
            uint8_t *p = memmem(buf, fsize, target, sizeof(target));
            if (p) {
                p[0] = '\0';
                fprintf(stderr, "[CIC] Patched IFS: disabled pci-sh7785.so "
                        "dlopen (force built-in PCIC)\n");
            }
        }

        /*
         * Rewrite the tail of the boot script (proc/boot/.script).
         * Entries 7..11 of the image (srv-starter placeholder, sh and
         * three unused debug entries, 1896 bytes at CIC_SCRIPT_TAIL)
         * are replaced by the display chain followed by the shell.
         *
         * Entry layout (sys/image.h): size_lo, size_hi, type, spare.
         *   type 0 external: cpu, flags, extsched[2], policy, priority,
         *                    argc, envc, then path\0 argv..\0 env..\0
         *   type 1 waitfor:  checks_lo, checks_hi (100 ms each), path\0
         *   type 4 symlink:  target\0 linkname\0
         */
        {
#define CIC_SCRIPT_TAIL 0x826c4
#define CIC_SCRIPT_TAIL_SIZE 1896
#define CIC_SH_ENTRY_SIZE 368
            static const uint8_t pat[] = {
                0x94, 0x01, 0x03, 0x00, '[','s','r','v','-','s','t','a'
            };
            uint8_t *p = buf + CIC_SCRIPT_TAIL;
            if (fsize > CIC_SCRIPT_TAIL + CIC_SCRIPT_TAIL_SIZE &&
                !memcmp(p, pat, sizeof(pat)) &&
                p[404] == (CIC_SH_ENTRY_SIZE & 0xff) && p[404 + 2] == 0) {
                uint8_t sh_entry[CIC_SH_ENTRY_SIZE];
                uint8_t *w = p;
                uint8_t *e;
                size_t n;

                memcpy(sh_entry, p + 404, sizeof(sh_entry));
                memset(p, 0, CIC_SCRIPT_TAIL_SIZE);

#define ENT_BEGIN(type) do { e = w; e[2] = (type); n = 4; } while (0)
#define ENT_EXT(flags, prio, argc, envc) do { ENT_BEGIN(0); \
        e[5] = (flags); e[8] = 2; e[9] = (prio); \
        e[10] = (argc); e[11] = (envc); n = 12; } while (0)
#define S(s) do { memcpy(e + n, s, sizeof(s)); n += sizeof(s); } while (0)
#define ENT_END() do { n = (n + 3) & ~3; e[0] = n & 0xff; \
        e[1] = n >> 8; w += n; } while (0)
#define ENT_WAITFOR(path, checks) do { ENT_BEGIN(1); e[4] = (checks); \
        n = 6; S(path); ENT_END(); } while (0)
#define CIC_ENV \
        S("PATH=/proc/boot:/bin:/sbin:/usr/sbin:/usr/bin"); \
        S("LD_LIBRARY_PATH=/proc/boot:/lib:/lib/dll:/usr/lib")

                if (getenv("CIC_SRV_STARTER")) {
                    /*
                     * Start everything the way the real unit does: the
                     * original srv-starter entry, but in the background
                     * so the shell still comes up.  The main application
                     * links the display configuration and splash picture
                     * for the display variant itself.
                     */
                    ENT_EXT(0x24, 30, 6, 5);
                    S("/usr/bin/srv-starter-QNX"); S("srv-starter-QNX");
                    S("-c"); S("/etc/starter.cfg");
                    S("-vvv"); S("-g"); S("-u");
                    S("PATH=/proc/boot:/bin:/sbin:/usr/sbin:/usr/bin:"
                      "/usr/Hmi/bin:/mnt/EFS_RO/bin:/mnt/EFS_RO/sbin:"
                      "/mnt/EFS_RO/usr/bin:/mnt/EFS_RO/opt/bin:"
                      "/mnt/EFS_RO/usr/sbin");
                    S("LD_LIBRARY_PATH=/proc/boot:/lib:/lib/dll:/usr/lib:"
                      "/usr/Hmi/otf:/mnt/EFS_RO/Hmi/lib:"
                      "/mnt/EFS_RO/lib/dll:/mnt/EFS_RO/usr/lib");
                    S("SYSNAME=nto"); S("TERM=vt100");
                    S("MALLOC_MMAP_NOZERO=1");
                    ENT_END();
                } else {
                    ENT_EXT(0x04, 10, 5, 2);
                    S("/usr/bin/pci-sh7785"); S("pci-sh7785");
                    S("-c"); S("/proc/boot/pci-l6_B001.cfg");
                    S("-w"); S("50");
                    CIC_ENV;
                    ENT_END();

                    ENT_WAITFOR("/dev/pci", 100);

                    ENT_EXT(0x04, 10, 4, 2);
                    S("/sbin/io-display"); S("io-display");
                    S("-dvid=0x10cf,did=0x202b");
                    S("-c"); S("/etc/system/config/display_narrow.conf");
                    CIC_ENV;
                    ENT_END();

                    ENT_WAITFOR("/dev/io-display", 100);

                    /* layermanager.cfg wants /etc/splash.png */
                    ENT_BEGIN(4);
                    S("/etc/splash_narrow.png"); S("/etc/splash.png");
                    ENT_END();

                    /*
                     * Image executables are run-once (IFS_INO_RUNONCE_ELF):
                     * set CIC_NO_LAYERMANAGER=1 to start it by hand instead.
                     */
                    if (!getenv("CIC_NO_LAYERMANAGER")) {
                        ENT_EXT(0x24, 11, 3, 2);
                        S("/usr/bin/layermanager"); S("layermanager");
                        S("-c"); S("/etc/layermanager.cfg");
                        CIC_ENV;
                        ENT_END();
                    }
                }

                /*
                 * With everything running the shell (priority 10) gets no
                 * CPU time; CIC_SH_PRIO=<n> starts it round-robin at n.
                 */
                if (getenv("CIC_SH_PRIO")) {
                    sh_entry[5] |= 0x04;
                    sh_entry[8] = 2;
                    sh_entry[9] = atoi(getenv("CIC_SH_PRIO"));
                }
                memcpy(w, sh_entry, sizeof(sh_entry));
                w += sizeof(sh_entry);

                /* pad the rest with one empty display-msg entry */
                n = CIC_SCRIPT_TAIL_SIZE - (w - p);
                w[0] = n & 0xff; w[1] = n >> 8; w[2] = 3;
                fprintf(stderr, "[CIC] Patched IFS: boot script tail "
                        "rewritten (%zu bytes pad)\n", n);
#undef ENT_BEGIN
#undef ENT_EXT
#undef S
#undef ENT_END
#undef ENT_WAITFOR
#undef CIC_ENV
            } else {
                fprintf(stderr, "[CIC] WARNING: boot script tail not "
                        "recognised, not patched\n");
            }
        }

        rom_add_blob_fixed("qnx-ifs", buf, fsize, QNX_IMAGE_PADDR);
        g_free(buf);

        s->kernel = true;
        s->vector = QNX_STARTUP_VADDR;
    }
}

static void cic_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "BMW CIC (Harman/Becker L6, SH7785 + QNX)";
    mc->init = cic_init;
    mc->default_cpu_type = TYPE_SH7785_CPU;
    mc->default_ram_id = NULL;  /* we manage RAM ourselves */
    mc->block_default_type = IF_IDE;
}

static const TypeInfo cic_machine_type = {
    .name = TYPE_BMW_CIC_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(BMWCICMachineState),
    .class_init = cic_machine_class_init,
};

static void cic_machine_register(void)
{
    type_register_static(&cic_machine_type);
}

type_init(cic_machine_register)
