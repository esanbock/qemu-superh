/*
 * BMW Combox board FPGA (Harman/Becker "M2ULF", Xilinx, PCI 10EE:B019)
 *
 * The Combox is built like the CIC: an SH7785 with one board FPGA behind
 * PCI that carries the system registers, the interrupt encoder for the
 * CPU's IRL3-0 pins and a set of cores.  The Combox image names the cores
 * it uses by BAR offset (MoCCA/Executables/Startup.cfg in the boot IFS):
 *
 *   0x001800  system registers   dev-sysregs -A 0x00001800,2k
 *   0x080000  MLB to the MOST INIC  dev-mlb / io-pkt-mlb, interrupt 8
 *   0x480000  I2C master         dev-i2c-hbfpga -A 0x480000, interrupt 5
 *   0x540000  SPI                devc-spi -A0x540000, interrupt 9
 *
 * This model is the common part only: a register file that holds what is
 * written, the interrupt mask and encoder, and an access log.  The cores
 * are added as the drivers that use them are brought up.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "chardev/char.h"
#include "chardev/char-fe.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "hw/core/resettable.h"
#include "hw/core/cpu.h"
#include "target/sh4/cpu.h"
#include "qom/object.h"
#include "hw/sh4/bmw_combox_fpga.h"

#define FPGA_VENDOR_ID      0x10ee  /* Xilinx */
#define FPGA_DEVICE_ID      0xb019
#define FPGA_BAR_SIZE       (16 * MiB)

/* As on the CIC: bit n masks interrupt level n */
#define FPGA_INT_LVL_MASK   0x000018

#define FPGA_LOG_LINES      4000

/*
 * Cores identify themselves through an indexed register, as on the CIC:
 * the driver writes an index 0..7 and reads back one identity byte.
 * Byte 0 is the core type, byte 2 its revision, bytes 4..6 a date code.
 * The values are ones the drivers in the Combox image accept; what the
 * real FPGA reports was not captured.
 *
 *   MLB (dev-mlb):   core version 55010000, 55020000 or 57010000
 *   SPI (devc-spi):  type 09 rev 02 dated 04075a, 04103a or 04243a,
 *                    or rev 01 dated 06131a
 */
#define FPGA_MLB_ID         0x08001c
#define FPGA_SPI_ID         0x540020

/*
 * FPGA version, as dev-sysregs checks it against the <fpgaid> lines of
 * /usr/lib/sysregs-m2ulf-7530.cfg (upper three bytes): year, month, day,
 * code.  0x090806xx is the newest one listed for device B019.
 */
#define FPGA_VERSION        0x000024
#define FPGA_VERSION_CODE   0x09080601

static const struct {
    uint32_t reg;
    uint8_t id[8];
} combox_fpga_ids[] = {
    { FPGA_MLB_ID, { 0x57, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
    { FPGA_SPI_ID, { 0x09, 0x00, 0x02, 0x00, 0x04, 0x24, 0x3a, 0x00 } },
};

/*
 * MLB core at 0x080000 (dev-mlb, the same driver as in the CIC): the link
 * to the MOST network controller (INIC).  A set of "modules", each a
 * one-way message pipe with a 32-byte register block from 0x080020:
 *
 *   +0x00  data FIFO, 32-bit words
 *   +0x04  tag: bit 18 first chunk of a message, bit 17 chunk valid,
 *          bit 16 last chunk, bit 19 error, low 16 bits words in the chunk
 *   +0x08  channel
 *   +0x0c  configuration: type << 24 | buffers << 16 | FIFO words.  Zero
 *          ends the module list.
 *   +0x18  interrupt source, bit 0; write 1 to clear
 *   +0x1c  interrupt enable
 *
 * The firmware uses mod1 for INIC port messages (it starts with the sync
 * command 00 03 02 18 80) and mod3 for Ethernet-over-MOST packets from
 * io-pkt-mlb, so the modules are control rx/tx, then asynchronous rx/tx.
 * The sizes are assumptions.  Nothing answers yet: there is no INIC model.
 */
#define FPGA_MLB_BASE       0x080000
#define FPGA_MLB_SIZE       0x001000
#define MLB_NUM_MODULES     4
#define MLB_FIFO_WORDS      512
#define MLB_MOD_BASE        0x20
#define MLB_MOD_SIZE        0x20
#define MLB_MOD_DATA        0x00
#define MLB_MOD_TAG         0x04
#define MLB_MOD_CHANNEL     0x08
#define MLB_MOD_CONFIG      0x0c
#define MLB_MOD_INT_SOURCE  0x18
#define MLB_MOD_INT_ENABLE  0x1c
#define MLB_TYPE_CTRL_RX    0x01
#define MLB_TYPE_ASYNC_RX   0x02
#define MLB_TYPE_CTRL_TX    0x10
#define MLB_TYPE_ASYNC_TX   0x20

static const uint8_t mlb_types[MLB_NUM_MODULES] = {
    MLB_TYPE_CTRL_RX, MLB_TYPE_CTRL_TX, MLB_TYPE_ASYNC_RX, MLB_TYPE_ASYNC_TX,
};

OBJECT_DECLARE_SIMPLE_TYPE(ComboxFpgaState, COMBOX_FPGA)

struct ComboxFpgaState {
    PCIDevice pci;
    MemoryRegion mmio;
    uint32_t *regs;
    uint32_t bar0_preset;
    qemu_irq irl;           /* 0 = idle, n + 1 = IRL code n */
    uint32_t pending;       /* bit n: source n asserted */
    /* MLB modules */
    struct {
        uint32_t chan, int_source, int_enable;
        uint32_t tx[MLB_FIFO_WORDS];
        unsigned tx_len;
        uint32_t rx[MLB_FIFO_WORDS];
        unsigned rx_len, rx_pos;
        uint32_t rx_tag;
    } mlb[MLB_NUM_MODULES];
    QEMUTimer *mlb_tx_timer;
    uint32_t mlb_tx_done;   /* bit n: module n owes its "sent" interrupt */
    /* INIC port messages, to and from the chardev "combox-inic" */
    CharFrontend inic;
    GQueue inic_rxq;        /* GByteArray: messages waiting for mod0 */
    uint8_t inic_in[MLB_FIFO_WORDS * 4];
    unsigned inic_in_len;
    bool log;
};

/* COMBOX_MLB_TRACE=1 logs every MediaLB register access and interrupt change. */
static bool mlb_trace(void)
{
    static int on = -1;

    if (on < 0) {
        on = getenv("COMBOX_MLB_TRACE") != NULL;
    }
    return on;
}

static void combox_fpga_update_irl(ComboxFpgaState *s)
{
    uint32_t active = s->pending & ~s->regs[FPGA_INT_LVL_MASK >> 2] & 0x7fff;

    if (mlb_trace()) {
        static uint32_t last = ~0u;
        static int cnt;
        if (active != last && cnt++ < 300) {
            fprintf(stderr, "[CBX-FPGA] irl active %04x (pending %04x mask %04x)\n",
                    active, s->pending, s->regs[FPGA_INT_LVL_MASK >> 2] & 0x7fff);
            for (int i = 0; i < MLB_NUM_MODULES; i++) {
                fprintf(stderr, " mod%d src %x en %x", i, s->mlb[i].int_source,
                        s->mlb[i].int_enable);
            }
            fprintf(stderr, "\n");
        }
        last = active;
    }
    qemu_set_irq(s->irl, active ? ctz32(active) + 1 : 0);
}

static void combox_fpga_irq_in(void *opaque, int n, int level)
{
    ComboxFpgaState *s = opaque;

    s->pending = deposit32(s->pending, n, 1, !!level);
    combox_fpga_update_irl(s);
}

static void combox_fpga_log(ComboxFpgaState *s, const char *op, hwaddr addr,
                            unsigned size, uint32_t val)
{
    static int count;

    if (!s->log || (addr & ~3) == FPGA_INT_LVL_MASK ||
        ++count > FPGA_LOG_LINES) {
        return;
    }
    fprintf(stderr, "[CBX-FPGA] %s%u 0x%06x %s 0x%08x pc=%08x pr=%08x\n",
            op, size, (uint32_t)addr, op[0] == 'R' ? "=>" : "<=", val,
            current_cpu ? cpu_env(current_cpu)->pc : 0,
            current_cpu ? cpu_env(current_cpu)->pr : 0);
}


static void mlb_update_irq(ComboxFpgaState *s)
{
    int level = 0;

    for (int i = 0; i < MLB_NUM_MODULES; i++) {
        level |= s->mlb[i].int_source & s->mlb[i].int_enable & 1;
    }
    combox_fpga_irq_in(s, COMBOX_FPGA_IRQ_MLB, level);
}

/* Hand the next INIC message to the control receive module, if it is free */
static void mlb_rx_next(ComboxFpgaState *s)
{
    GByteArray *m;
    unsigned n = 0;     /* control rx */

    if (s->mlb[n].rx_pos < s->mlb[n].rx_len) {
        return;
    }
    s->mlb[n].rx_len = s->mlb[n].rx_pos = 0;
    s->mlb[n].rx_tag = 0;
    m = g_queue_pop_head(&s->inic_rxq);
    if (!m) {
        return;
    }
    for (unsigned i = 0; i < m->len; i++) {
        if (!(i & 3)) {
            s->mlb[n].rx[i >> 2] = 0;
        }
        s->mlb[n].rx[i >> 2] |= m->data[i] << (24 - 8 * (i & 3));
    }
    s->mlb[n].rx_len = DIV_ROUND_UP(m->len, 4);
    s->mlb[n].rx_tag = 0x00070000 | s->mlb[n].rx_len;
    s->mlb[n].int_source |= 1;
    fprintf(stderr, "[CBX-MLB] mod0 rx %u bytes:", m->len);
    for (unsigned i = 0; i < MIN(m->len, 32); i++) {
        fprintf(stderr, " %02x", m->data[i]);
    }
    fprintf(stderr, "\n");
    g_byte_array_unref(m);
}

static int inic_can_receive(void *opaque)
{
    ComboxFpgaState *s = opaque;

    return sizeof(s->inic_in) - s->inic_in_len;
}

/* The stream is a sequence of port messages: 16-bit length, then the rest */
static void inic_receive(void *opaque, const uint8_t *buf, int size)
{
    ComboxFpgaState *s = opaque;

    memcpy(s->inic_in + s->inic_in_len, buf, size);
    s->inic_in_len += size;
    for (;;) {
        unsigned len;

        if (s->inic_in_len < 2) {
            break;
        }
        len = (s->inic_in[0] << 8 | s->inic_in[1]) + 2;
        if (len > sizeof(s->inic_in)) {
            s->inic_in_len = 0;         /* out of step: drop */
            break;
        }
        if (s->inic_in_len < len) {
            break;
        }
        g_queue_push_tail(&s->inic_rxq,
                          g_byte_array_append(g_byte_array_new(),
                                              s->inic_in, len));
        memmove(s->inic_in, s->inic_in + len, s->inic_in_len - len);
        s->inic_in_len -= len;
    }
    mlb_rx_next(s);
    mlb_update_irq(s);
}

static void mlb_tx_done(void *opaque)
{
    ComboxFpgaState *s = opaque;

    for (int i = 0; i < MLB_NUM_MODULES; i++) {
        if (s->mlb_tx_done & (1u << i)) {
            s->mlb[i].int_source |= 1;
        }
    }
    s->mlb_tx_done = 0;
    mlb_update_irq(s);
}

static bool mlb_read(ComboxFpgaState *s, uint32_t off, uint32_t *val)
{
    unsigned n = (off - MLB_MOD_BASE) / MLB_MOD_SIZE;

    if (off < MLB_MOD_BASE) {
        static int cnt;
        if (mlb_trace() && cnt++ < 100) {
            fprintf(stderr, "[CBX-MLB] R global +%02x = %08x pc=%08x\n", off,
                    *val, current_cpu ? cpu_env(current_cpu)->pc : 0);
        }
        return false;
    }
    if (n >= MLB_NUM_MODULES) {
        *val = 0;           /* no more modules */
        return true;
    }
    switch (off & (MLB_MOD_SIZE - 1)) {
    case MLB_MOD_DATA:
        *val = s->mlb[n].rx_pos < s->mlb[n].rx_len ?
               s->mlb[n].rx[s->mlb[n].rx_pos++] : 0;
        if (n == 0 && s->mlb[n].rx_pos >= s->mlb[n].rx_len) {
            mlb_rx_next(s);
            mlb_update_irq(s);
        }
        break;
    case MLB_MOD_TAG:           *val = s->mlb[n].rx_tag; break;
    case MLB_MOD_CHANNEL:       *val = s->mlb[n].chan; break;
    case MLB_MOD_CONFIG:
        *val = mlb_types[n] << 24 | 4 << 16 | MLB_FIFO_WORDS;
        break;
    case MLB_MOD_INT_SOURCE:
        /*
         * Only enabled sources show: the driver's handler stops at the
         * first module with its source bit set, and masks just that one.
         */
        *val = s->mlb[n].int_source & s->mlb[n].int_enable;
        break;
    case MLB_MOD_INT_ENABLE:    *val = s->mlb[n].int_enable; break;
    default:                    *val = 0; break;
    }
    if (mlb_trace()) {
        static int cnt;
        if ((s->mlb[0].rx_tag || n == 0) && cnt++ < 200) {
            fprintf(stderr, "[CBX-MLB] R mod%u +%02x = %08x pc=%08x\n", n,
                    off & (MLB_MOD_SIZE - 1), *val,
                    current_cpu ? cpu_env(current_cpu)->pc : 0);
        }
    }
    return true;
}

static void mlb_write(ComboxFpgaState *s, uint32_t off, uint32_t val)
{
    unsigned n = (off - MLB_MOD_BASE) / MLB_MOD_SIZE;

    if (off < MLB_MOD_BASE || n >= MLB_NUM_MODULES) {
        if (mlb_trace()) {
            fprintf(stderr, "[CBX-MLB] W global +%02x = %08x pc=%08x\n", off,
                    val, current_cpu ? cpu_env(current_cpu)->pc : 0);
        }
        return;
    }
    if (mlb_trace() && (off & (MLB_MOD_SIZE - 1))) {
        static int cnt;
        if (cnt++ < 200) {
            fprintf(stderr, "[CBX-MLB] W mod%u +%02x = %08x pc=%08x\n", n,
                    off & (MLB_MOD_SIZE - 1), val,
                    current_cpu ? cpu_env(current_cpu)->pc : 0);
        }
    }
    switch (off & (MLB_MOD_SIZE - 1)) {
    case MLB_MOD_DATA:
        if (s->mlb[n].tx_len < MLB_FIFO_WORDS) {
            s->mlb[n].tx[s->mlb[n].tx_len++] = val;
        }
        return;
    case MLB_MOD_TAG:
        fprintf(stderr, "[CBX-MLB] mod%u tx tag 0x%08x:", n, val);
        for (unsigned i = 0; i < MIN(s->mlb[n].tx_len, 24); i++) {
            fprintf(stderr, " %08x", s->mlb[n].tx[i]);
        }
        fprintf(stderr, "\n");
        if (n == 1 && s->mlb[n].tx_len && qemu_chr_fe_backend_connected(&s->inic)) {
            uint8_t out[MLB_FIFO_WORDS * 4];
            unsigned len;

            for (unsigned i = 0; i < s->mlb[n].tx_len; i++) {
                stl_be_p(out + 4 * i, s->mlb[n].tx[i]);
            }
            len = MIN((out[0] << 8 | out[1]) + 2, s->mlb[n].tx_len * 4);
            qemu_chr_fe_write_all(&s->inic, out, len);
        }
        s->mlb[n].tx_len = 0;
        /*
         * "Sent" comes a little later: the driver arms its interrupt
         * handler for the module only after writing the tag.
         */
        s->mlb_tx_done |= 1u << n;
        timer_mod(s->mlb_tx_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 500 * SCALE_US);
        return;
        break;
    case MLB_MOD_CHANNEL:       s->mlb[n].chan = val; break;
    case MLB_MOD_INT_SOURCE:
        s->mlb[n].int_source &= ~val;
        if (s->mlb[n].rx_pos < s->mlb[n].rx_len) {
            s->mlb[n].int_source |= 1;      /* still a message to fetch */
        }
        break;
    case MLB_MOD_INT_ENABLE:    s->mlb[n].int_enable = val; break;
    default:
        return;
    }
    mlb_update_irq(s);
}

static uint64_t combox_fpga_read(void *opaque, hwaddr addr, unsigned size)
{
    ComboxFpgaState *s = opaque;
    uint32_t val = s->regs[addr >> 2];

    for (int i = 0; i < ARRAY_SIZE(combox_fpga_ids); i++) {
        if (combox_fpga_ids[i].reg == (addr & ~3) && val < 8) {
            val = combox_fpga_ids[i].id[val];
        }
    }
    if (addr >= FPGA_MLB_BASE && addr < FPGA_MLB_BASE + FPGA_MLB_SIZE) {
        mlb_read(s, (addr & ~3) - FPGA_MLB_BASE, &val);
    }
    val >>= (addr & 3) * 8;
    if (size < 4) {
        val &= (1u << (size * 8)) - 1;
    }
    combox_fpga_log(s, "R", addr, size, val);
    return val;
}

static void combox_fpga_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    ComboxFpgaState *s = opaque;
    unsigned shift = (addr & 3) * 8;
    uint32_t mask = (size >= 4 ? 0xffffffffu : ((1u << (size * 8)) - 1))
                    << shift;

    combox_fpga_log(s, "W", addr, size, val);
    if ((addr & ~3) == FPGA_VERSION) {
        return;
    }
    s->regs[addr >> 2] = (s->regs[addr >> 2] & ~mask) |
                         (((uint32_t)val << shift) & mask);
    if ((addr & ~3) == FPGA_INT_LVL_MASK) {
        if (mlb_trace()) {
            fprintf(stderr, "[CBX-FPGA] int mask = %08x pending %08x pc=%08x\n",
                    s->regs[addr >> 2], s->pending,
                    current_cpu ? cpu_env(current_cpu)->pc : 0);
        }
        combox_fpga_update_irl(s);
    }    if (addr >= FPGA_MLB_BASE && addr < FPGA_MLB_BASE + FPGA_MLB_SIZE) {
        mlb_write(s, (addr & ~3) - FPGA_MLB_BASE, s->regs[addr >> 2]);
    }
}

static const MemoryRegionOps combox_fpga_ops = {
    .read = combox_fpga_read,
    .write = combox_fpga_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static void combox_fpga_realize(PCIDevice *dev, Error **errp)
{
    ComboxFpgaState *s = COMBOX_FPGA(dev);
    Chardev *chr;

    s->regs = g_malloc0(FPGA_BAR_SIZE);
    s->log = !getenv("COMBOX_FPGA_QUIET");
    memory_region_init_io(&s->mmio, OBJECT(dev), &combox_fpga_ops, s,
                          "combox-fpga", FPGA_BAR_SIZE);
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);
    qdev_init_gpio_in(DEVICE(dev), combox_fpga_irq_in, COMBOX_FPGA_NR_IRQS);
    g_queue_init(&s->inic_rxq);
    s->mlb_tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, mlb_tx_done, s);
    chr = qemu_chr_find("combox-inic");
    if (chr && qemu_chr_fe_init(&s->inic, chr, errp)) {
        qemu_chr_fe_set_handlers(&s->inic, inic_can_receive, inic_receive,
                                 NULL, NULL, s, NULL, true);
    }
}

static void combox_fpga_reset_exit(Object *obj, ResetType type)
{
    ComboxFpgaState *s = COMBOX_FPGA(obj);
    PCIDevice *d = &s->pci;

    s->regs[FPGA_INT_LVL_MASK >> 2] = 0x7fff;
    s->regs[FPGA_VERSION >> 2] = FPGA_VERSION_CODE;
    if (s->bar0_preset) {
        pci_default_write_config(d, PCI_BASE_ADDRESS_0, s->bar0_preset, 4);
        pci_default_write_config(d, PCI_COMMAND,
                                 PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER, 2);
    }
    combox_fpga_update_irl(s);
}

static void combox_fpga_config_write(PCIDevice *dev, uint32_t addr,
                                     uint32_t val, int len)
{
    /* Memory decoding stays on; the kernel uses the device before PCI is up */
    if (addr == PCI_COMMAND) {
        val |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
    }
    if (mlb_trace()) {
        fprintf(stderr, "[CBX-FPGA] cfg W%d 0x%02x = %08x pc=%08x\n", len, addr,
                val, current_cpu ? cpu_env(current_cpu)->pc : 0);
    }
    pci_default_write_config(dev, addr, val, len);
}

void combox_fpga_setup(PCIDevice *dev, uint32_t bar0, qemu_irq irl)
{
    ComboxFpgaState *s = COMBOX_FPGA(dev);

    s->bar0_preset = bar0;
    s->irl = irl;
}

static void combox_fpga_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->vendor_id = FPGA_VENDOR_ID;
    k->device_id = FPGA_DEVICE_ID;
    k->class_id = PCI_CLASS_OTHERS;
    k->realize = combox_fpga_realize;
    k->config_write = combox_fpga_config_write;
    rc->phases.exit = combox_fpga_reset_exit;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo combox_fpga_info = {
    .name          = TYPE_COMBOX_FPGA,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(ComboxFpgaState),
    .class_init    = combox_fpga_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void combox_fpga_register_types(void)
{
    type_register_static(&combox_fpga_info);
}

type_init(combox_fpga_register_types)
