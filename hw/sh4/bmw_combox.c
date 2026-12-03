/*
 * BMW Combox (telephone / media box) — Harman/Becker "M2ULF" platform
 *
 * SH7785 (SH-4A) running QNX 6.3.2, a sibling of the CIC head unit:
 *
 *   0x00000000  128 MiB NOR flash (IPL, FPGA image, boot IFS, F3S
 *               partitions, the hbcifs application image)
 *   0x08000000  DDR
 *   0xFFEB0000  SCIF1 — console (devc-sersci, 57600 baud)
 *   PCI         board FPGA 10EE:B019 (system registers, interrupt encoder,
 *               MLB to the MOST INIC, I2C, SPI), Micrel KSZ8841 Ethernet
 *
 * The flash update files in BMW's SP-Daten do not include the first-stage
 * IPL, so the machine does the IPL's part: with -kernel it places the
 * decompressed boot IFS (QNX startup header first) at the header's
 * image_paddr, fills in the startup-info RAM record and enters at
 * startup_vaddr.  -drive if=pflash attaches the flash image.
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
#include "hw/core/sysbus.h"
#include "hw/sh4/bmw_combox_fpga.h"
#include "net/net.h"
#include "system/blockdev.h"
#include "hw/block/flash.h"
#include "hw/core/qdev-properties.h"
#include "system/address-spaces.h"
#include "system/reset.h"

#define COMBOX_RAM_BASE     0x08000000
#define COMBOX_RAM_SIZE     (128 * MiB)
#define COMBOX_FLASH_SIZE   (128 * MiB)

#define QNX_STARTUP_SIG     0x00ff7eeb
#define QNX_HDR_STARTUP_VADDR   0x0c
#define QNX_HDR_IMAGE_PADDR     0x14
#define QNX_HDR_INFO            0x40    /* startup-info records, to 0x100 */
#define QNX_INFO_MEM            1

#define FRQCR0              0xffc80000
#define FRQMR1              0xffc80014
#define FRQMR1_MODE16       0x122524f8  /* clock mode 16, as on the CIC */
#define PCLK_HZ             50000000
#define WDTCSR              0xffcc0004
#define SCIF0_BASE          0xffea0000
#define DBG_SCIF_BASE       0xffe00000

#define TYPE_BMW_COMBOX_MACHINE MACHINE_TYPE_NAME("bmw-combox")
OBJECT_DECLARE_SIMPLE_TYPE(BMWComboxMachineState, BMW_COMBOX_MACHINE)

struct BMWComboxMachineState {
    MachineState parent_obj;

    SuperHCPU *cpu;
    SH7785State *soc;
    PCIDevice *fpga;
    MemoryRegion ram;
    MemoryRegion null_page;
    MemoryRegion dbg_scif;
    uint64_t ram_size;
    uint32_t vector;
};

static void combox_cpu_reset(void *opaque)
{
    BMWComboxMachineState *s = opaque;
    CPUSH4State *env = &s->cpu->env;

    cpu_reset(CPU(s->cpu));

    /*
     * The IPL sets up PMB entries before it jumps to the QNX startup,
     * which later turns on PASCR.SE: P1 (cached) and P2 (uncached) as
     * 512 MiB windows onto physical 0, as in 29-bit mode.
     */
    env->pmb[0] = (pmb_t) { .vpn = 0x80, .ppn = 0x00, .v = 1,
                             .sz = 3, .c = 1, .ub = 0, .wt = 0 };
    env->pmb[1] = (pmb_t) { .vpn = 0xa0, .ppn = 0x00, .v = 1,
                             .sz = 3, .c = 0, .ub = 0, .wt = 0 };
    env->pc = s->vector;
}

static void combox_load_ifs(BMWComboxMachineState *s, const char *filename)
{
    int64_t fsize = get_image_size(filename, NULL);
    g_autofree uint8_t *buf = NULL;
    uint32_t paddr;
    uint8_t *info;

    if (fsize < 0x100) {
        error_report("could not read QNX IFS '%s'", filename);
        exit(1);
    }
    buf = g_malloc(fsize);
    if (load_image_size(filename, buf, fsize) != fsize) {
        error_report("could not load QNX IFS '%s'", filename);
        exit(1);
    }
    if (ldl_le_p(buf) != QNX_STARTUP_SIG) {
        error_report("'%s' does not start with a QNX startup header",
                     filename);
        exit(1);
    }
    if (buf[6] & 0x1c) {
        error_report("'%s' is compressed: unpack it first "
                     "(combox_emulator/cbx_ifs.py unpack)", filename);
        exit(1);
    }
    paddr = ldl_le_p(buf + QNX_HDR_IMAGE_PADDR);
    s->vector = ldl_le_p(buf + QNX_HDR_STARTUP_VADDR);

    /*
     * Startup info, normally filled in by the IPL.  Records are
     * {u16 type, u16 size, data}; the layout and the two Harman types are
     * the ones found in a CIC image as its IPL left it:
     *   0x8000  a flags word (0x100bde31 on the CIC)
     *   1       memory: base, length
     *   0x8001  address of an option string; DBG_IF=scif puts the
     *           startup and kernel debug output on SCIF0
     */
    info = buf + QNX_HDR_INFO;
    if (ldl_le_p(info)) {
        goto load;      /* the image brings its own records */
    }
    stw_le_p(info, 0x8000);
    stw_le_p(info + 2, 8);
    stl_le_p(info + 4, 0x100bde31);
    stw_le_p(info + 8, QNX_INFO_MEM);
    stw_le_p(info + 10, 12);
    stl_le_p(info + 12, COMBOX_RAM_BASE);
    stl_le_p(info + 16, s->ram_size);
    stw_le_p(info + 20, 0x8001);
    stw_le_p(info + 22, 8);
    stl_le_p(info + 24, (paddr | 0x80000000) + QNX_HDR_INFO + 0x20);
    strcpy((char *)info + 0x20, "DBG_IF=scif");

load:
    rom_add_blob_fixed("qnx-ifs", buf, fsize, paddr);
}

static void combox_init(MachineState *machine)
{
    BMWComboxMachineState *s = BMW_COMBOX_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    DriveInfo *dinfo = drive_get(IF_PFLASH, 0, 0);
    SH7785PCICState *pcic;
    PCIBus *pci_bus;
    PCIDevice *eth;

    s->cpu = SUPERH_CPU(cpu_create(machine->cpu_type));
    s->vector = 0xa0000000;
    qemu_register_reset(combox_cpu_reset, s);

    s->ram_size = COMBOX_RAM_SIZE;
    if (getenv("COMBOX_RAM_MB")) {
        s->ram_size = (uint64_t)atoi(getenv("COMBOX_RAM_MB")) * MiB;
    }
    memory_region_init_ram(&s->ram, NULL, "bmw-combox.ram", s->ram_size,
                           &error_fatal);
    memory_region_add_subregion(sysmem, COMBOX_RAM_BASE, &s->ram);

    if (dinfo) {
        /*
         * One 1 Gbit x16 NOR flash with 128 KiB sectors: the partition
         * table (cfg/FPart.cfg in the boot IFS) has 128 KiB partitions,
         * which rules out the CIC's pair of chips with 256 KiB units.
         * The part is not known; the IDs are a Spansion S29GL01GP's.
         */
        pflash_cfi02_register(0, "bmw-combox.flash", COMBOX_FLASH_SIZE,
                              blk_by_legacy_dinfo(dinfo), 128 * KiB, 1, 2,
                              0x0001, 0x227e, 0x2228, 0x2201,
                              0x555, 0x2aa, 0);
    } else {
        /* something readable at physical 0 for stray NULL accesses */
        memory_region_init_ram(&s->null_page, NULL, "bmw-combox.null-page",
                               4096, &error_fatal);
        memory_region_add_subregion(sysmem, 0, &s->null_page);
    }

    s->soc = sh7785_init(s->cpu, sysmem, PCLK_HZ, 0);
    sh7785_set_reg(s->soc, FRQCR0, FRQMR1_MODE16);
    sh7785_set_reg(s->soc, FRQMR1, FRQMR1_MODE16);
    sh7785_preset_mmselr(s->soc, 2);        /* area 2 = DDR */
    /* the startup spins unless the IPL left the watchdog configured */
    sh7785_set_reg(s->soc, WDTCSR, 0xe0);

    /*
     * Harman's startup and kernel debug callouts (DBG_IF=scif) drive a
     * SCIF at 0xFFE00000, where the SH7780 has its SCIF0.  Show SCIF0
     * there as well so that this output appears on the first serial port.
     */
    {
        MemoryRegionSection sec = memory_region_find(sysmem, SCIF0_BASE,
                                                     0x100);

        assert(sec.mr);
        memory_region_init_alias(&s->dbg_scif, NULL, "bmw-combox.dbg-scif",
                                 sec.mr, sec.offset_within_region, 0x100);
        memory_region_add_subregion_overlap(sysmem, DBG_SCIF_BASE,
                                            &s->dbg_scif, 1);
        memory_region_unref(sec.mr);
    }

    pcic = sh7785_pcic(s->soc);
    pci_bus = PCI_HOST_BRIDGE(pcic)->bus;
    if (s->ram_size <= 128 * MiB) {
        memory_region_add_subregion(sysmem, 0x10000000,
            sysbus_mmio_get_region(SYS_BUS_DEVICE(pcic),
                                   SH7785_PCIC_MMIO_MEM1));
    }
    /*
     * The boot loader's window setup is not run here.  pci-sh7785 knows two
     * memory ranges, 0xC0000000-0xDFFFFFFF and 0xFD000000-0xFDFFFFFF, and
     * places the FPGA's 16 MiB BAR at PCI 0xC0000000, while the kernel's
     * interrupt callouts keep using the FPGA at CPU 0xFD000000.  So both
     * windows must show PCI 0xC0000000: window 0 its first 16 MiB.
     */
    sh7785_pcic_preset_windows(pcic,
        0xC0000000, 0x00FC0000,     /* MBR0/MBMR0: 16 MiB, CPU 0xFD000000 */
        0xC0000000, 0x1FFC0000,     /* MBR2/MBMR2: 512 MiB at 0xC0000000 */
        0xFE200000, 0x001C0000);    /* IOBR/IOBMR: 2 MiB I/O */

    /*
     * pci-combox.cfg routes slots 0 and 2 to interrupt 4 and slot 3 to
     * interrupt 2.  Which slot holds what is an assumption: the FPGA in
     * slot 0, the Ethernet chip in slot 3 (interrupt 2, as on the CIC).
     */
    s->fpga = pci_new(PCI_DEVFN(0, 0), TYPE_COMBOX_FPGA);
    combox_fpga_setup(s->fpga, 0xc0000000, sh7785_irl_input(s->soc));
    pci_realize_and_unref(s->fpga, pci_bus, &error_fatal);

    eth = pci_new(PCI_DEVFN(3, 0), "ksz8841-pci");
    qemu_configure_nic_device(DEVICE(eth), true, NULL);
    pci_realize_and_unref(eth, pci_bus, &error_fatal);
    qdev_connect_gpio_out(DEVICE(eth), 0,
                          qdev_get_gpio_in(DEVICE(s->fpga),
                                           COMBOX_FPGA_IRQ_ETH));

    /*
     * USB host controller in slot 2 with three functions, as pci-combox.cfg
     * lists them: an NXP ISP1561 (two OHCI functions 1131:1561 and one
     * EHCI function 1131:1562).  usbPowerMonitor attaches to it by ID.
     */
    for (int fn = 0; fn < 3; fn++) {
        PCIDevice *usb = pci_new_multifunction(PCI_DEVFN(2, fn),
                                               fn < 2 ? "pci-ohci" : "usb-ehci");

        pci_realize_and_unref(usb, pci_bus, &error_fatal);
        pci_config_set_vendor_id(usb->config, 0x1131);
        pci_config_set_device_id(usb->config, fn < 2 ? 0x1561 : 0x1562);
    }

    if (machine->kernel_filename) {
        combox_load_ifs(s, machine->kernel_filename);
    }
}

static void combox_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "BMW Combox (Harman/Becker M2ULF, SH7785 + QNX)";
    mc->init = combox_init;
    mc->default_cpu_type = TYPE_SH7785_CPU;
    mc->default_ram_id = NULL;
}

static const TypeInfo combox_machine_type = {
    .name = TYPE_BMW_COMBOX_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(BMWComboxMachineState),
    .class_init = combox_machine_class_init,
};

static void combox_machine_register(void)
{
    type_register_static(&combox_machine_type);
}

type_init(combox_machine_register)
