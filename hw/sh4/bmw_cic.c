/*
 * BMW CIC (Car Information Computer) — Harman/Becker L6 platform
 *
 * SH7785 (SH-4A) running QNX 6.3.2.  The CIC uses the same SoC as the
 * SH7785LCR evaluation board but with different external peripherals:
 *
 *   0x08000000  128 MiB DDR (29-bit area 2)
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
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "cpu.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/sh4/sh.h"
#include "hw/sh4/sh7785.h"
#include "hw/pci-host/sh7785_pcic.h"
#include "hw/pci/pci.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "qemu/timer.h"

/*
 * CIC memory map (29-bit mode).  The QNX startup header says
 * image_paddr = ram_paddr = 0x0801_0000, and the startup code
 * requests 84 MB with "-n84M".
 */
#define CIC_RAM_BASE    0x08000000
#define CIC_RAM_SIZE    (128 * MiB)

/* QNX startup header values from the CIC IFS */
#define QNX_IMAGE_PADDR     0x08010000
#define QNX_STARTUP_VADDR   0x880138E0

#define FRQCR0              0xffc80000
#define FRQMR1              0xffc80014
#define FRQMR1_MODE16       0x12252448
#define PCLK_HZ             50000000

#define TYPE_BMW_CIC_MACHINE MACHINE_TYPE_NAME("bmw-cic")
OBJECT_DECLARE_SIMPLE_TYPE(BMWCICMachineState, BMW_CIC_MACHINE)

struct BMWCICMachineState {
    MachineState parent_obj;

    SuperHCPU *cpu;
    SH7785State *soc;
    uint32_t vector;
    bool kernel;
    MemoryRegion ram;
};

static void cic_cpu_reset(void *opaque)
{
    BMWCICMachineState *s = opaque;
    CPUSH4State *env = &s->cpu->env;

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
}

static MemoryRegion *cic_ram_ref;
static SuperHCPU *cic_cpu_ref;
static QEMUTimer cic_pc_sampler;
static int cic_sample_count;

static void cic_pc_sample(void *opaque)
{
    if (!cic_cpu_ref) return;
    cic_sample_count++;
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

    /* 128 MiB RAM at 0x08000000 (29-bit area 2) */
    memory_region_init_ram(&s->ram, NULL, "bmw-cic.ram", CIC_RAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, CIC_RAM_BASE, &s->ram);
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
     * Fujitsu Carmine GPU at PCI slot 0.  The real CIC boots io-display
     * with devg-carmine targeting vid=0x10cf did=0x202b.  The stub
     * provides a 32 MiB VRAM framebuffer viewable via -vnc :0.
     */
    {
        PCIBus *pci_bus = PCI_HOST_BRIDGE(sh7785_pcic(s->soc))->bus;
        pci_create_simple(pci_bus, PCI_DEVFN(0, 0), "carmine");
    }

    /*
     * Load the QNX IFS.  It is not ELF — it starts with the QNX startup
     * header (signature 0x00FF7EEB).  We load it raw at the physical
     * address the IPL would place it and enter at startup_vaddr.
     */
    if (machine->kernel_filename) {
        int size = load_image_targphys(machine->kernel_filename,
                                       QNX_IMAGE_PADDR,
                                       CIC_RAM_SIZE, NULL);
        if (size < 0) {
            error_report("could not load QNX IFS '%s'",
                         machine->kernel_filename);
            exit(1);
        }
        s->kernel = true;
        /* P1 address — startup-sh7785 runs cached */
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
