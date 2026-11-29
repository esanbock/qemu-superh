/*
 * BMW CIC board FPGA (Harman/Becker "L6", Xilinx, PCI 10EE:7534)
 *
 * One PCI function with a single 16 MiB memory BAR.  The firmware (and
 * later the QNX PCI server, allocating top-down in memory window 2) puts
 * it at PCI 0xDF000000; PCI memory window 0 points there too, so the CPU
 * also sees it at 0xFD000000, which is where the kernel's interrupt
 * callouts reach IntLvlMask.  It carries the board's system registers and a set of
 * cores (IPC to the vehicle I/O controller, MOST/MLB, audio, DSP link,
 * serial ports, SPI, IDE, NVRAM), each at a fixed offset.  It also
 * encodes the board's interrupt sources onto the CPU's IRL3-0 pins:
 * source n is IRL code n (QNX vector n), masked by bit n of IntLvlMask.
 *
 * Register names follow /etc/sysregs-l6-7534.cfg from the CIC image.
 * Unknown registers hold the value written and are logged.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "hw/core/resettable.h"
#include "hw/core/cpu.h"
#include "target/sh4/cpu.h"
#include "qom/object.h"
#include "hw/sh4/bmw_cic_fpga.h"

#define FPGA_VENDOR_ID      0x10ee  /* Xilinx */
#define FPGA_DEVICE_ID      0x7534
#define FPGA_BAR_SIZE       (16 * MiB)

/* System registers */
#define FPGA_INT_LVL_MASK   0x000018    /* bit n masks interrupt level n */
#define FPGA_VERSION        0x000024    /* year:month:day:code */
#define FPGA_VERSION_VALUE  0x00010d00  /* "FPGA CIC D A11 10504A" */

OBJECT_DECLARE_SIMPLE_TYPE(CICFpgaState, CIC_FPGA)

struct CICFpgaState {
    PCIDevice pci;

    MemoryRegion mmio;
    uint32_t *regs;
    uint32_t bar0_preset;

    qemu_irq irl;           /* 0 = idle, n + 1 = IRL code n */
    uint32_t pending;       /* bit n: source n asserted */
};

static void cic_fpga_update_irl(CICFpgaState *s)
{
    uint32_t active = s->pending & ~s->regs[FPGA_INT_LVL_MASK >> 2] & 0x7fff;

    qemu_set_irq(s->irl, active ? ctz32(active) + 1 : 0);
}

static void cic_fpga_irq_in(void *opaque, int n, int level)
{
    CICFpgaState *s = opaque;

    s->pending = deposit32(s->pending, n, 1, !!level);
    cic_fpga_update_irl(s);
}

static void cic_fpga_log(const char *op, hwaddr addr, unsigned size,
                         uint32_t val)
{
    static int count;
    static uint32_t seen[256][2];
    static int nseen;
    uint32_t pr = current_cpu ? cpu_env(current_cpu)->pr : 0;
    int i;

    if (addr == FPGA_INT_LVL_MASK) {
        return;     /* touched on every interrupt */
    }
    if (++count <= 4000) {
        fprintf(stderr, "[FPGA] %s%u 0x%06x %s 0x%08x pr=%08x\n", op, size,
                (uint32_t)addr, op[0] == 'R' ? "=>" : "<=", val, pr);
    }
    /* one line per distinct (register, caller) after the log is capped */
    for (i = 0; i < nseen; i++) {
        if (seen[i][0] == addr && seen[i][1] == pr) {
            return;
        }
    }
    if (nseen < 256) {
        seen[nseen][0] = addr;
        seen[nseen++][1] = pr;
        if (count > 4000) {
            fprintf(stderr, "[FPGA] %s%u 0x%06x %s 0x%08x pr=%08x (new)\n",
                    op, size, (uint32_t)addr, op[0] == 'R' ? "=>" : "<=",
                    val, pr);
        }
    }
}

static uint64_t cic_fpga_read(void *opaque, hwaddr addr, unsigned size)
{
    CICFpgaState *s = opaque;
    uint32_t val = s->regs[addr >> 2];

    if ((addr & ~3) == FPGA_VERSION) {
        val = FPGA_VERSION_VALUE;
    }
    val >>= (addr & 3) * 8;
    if (size < 4) {
        val &= (1u << (size * 8)) - 1;
    }
    cic_fpga_log("R", addr, size, val);
    return val;
}

static void cic_fpga_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    CICFpgaState *s = opaque;
    unsigned shift = (addr & 3) * 8;
    uint32_t mask = (size >= 4 ? 0xffffffffu : ((1u << (size * 8)) - 1))
                    << shift;

    cic_fpga_log("W", addr, size, val);
    s->regs[addr >> 2] = (s->regs[addr >> 2] & ~mask) |
                         (((uint32_t)val << shift) & mask);
    if ((addr & ~3) == FPGA_INT_LVL_MASK) {
        cic_fpga_update_irl(s);
    }
}

static const MemoryRegionOps cic_fpga_ops = {
    .read = cic_fpga_read,
    .write = cic_fpga_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void cic_fpga_realize(PCIDevice *dev, Error **errp)
{
    CICFpgaState *s = CIC_FPGA(dev);

    s->regs = g_malloc0(FPGA_BAR_SIZE);
    memory_region_init_io(&s->mmio, OBJECT(dev), &cic_fpga_ops, s,
                          "cic-fpga", FPGA_BAR_SIZE);
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);
    pci_set_byte(&dev->config[PCI_INTERRUPT_PIN], 1);
    qdev_init_gpio_in(DEVICE(dev), cic_fpga_irq_in, CIC_FPGA_NR_IRQS);
}

static void cic_fpga_reset_exit(Object *obj, ResetType type)
{
    CICFpgaState *s = CIC_FPGA(obj);
    PCIDevice *d = &s->pci;

    s->regs[FPGA_INT_LVL_MASK >> 2] = 0x7fff;
    if (s->bar0_preset) {
        pci_default_write_config(d, PCI_BASE_ADDRESS_0, s->bar0_preset, 4);
        pci_default_write_config(d, PCI_COMMAND,
                                 PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER, 2);
    }
    cic_fpga_update_irl(s);
}

static void cic_fpga_config_write(PCIDevice *dev, uint32_t addr,
                                  uint32_t val, int len)
{
    /* Memory decoding stays on; the kernel uses the device before PCI is up */
    if (addr == PCI_COMMAND) {
        val |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
    }
    pci_default_write_config(dev, addr, val, len);
}

void cic_fpga_setup(PCIDevice *dev, uint32_t bar0, qemu_irq irl)
{
    CICFpgaState *s = CIC_FPGA(dev);

    s->bar0_preset = bar0;
    s->irl = irl;
}

static void cic_fpga_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->vendor_id = FPGA_VENDOR_ID;
    k->device_id = FPGA_DEVICE_ID;
    k->class_id = PCI_CLASS_OTHERS;
    k->realize = cic_fpga_realize;
    k->config_write = cic_fpga_config_write;
    rc->phases.exit = cic_fpga_reset_exit;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo cic_fpga_info = {
    .name          = TYPE_CIC_FPGA,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(CICFpgaState),
    .class_init    = cic_fpga_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void cic_fpga_register_types(void)
{
    type_register_static(&cic_fpga_info);
}

type_init(cic_fpga_register_types)
