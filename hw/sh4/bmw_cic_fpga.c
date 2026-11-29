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
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "hw/core/resettable.h"
#include "hw/core/cpu.h"
#include "target/sh4/cpu.h"
#include "qom/object.h"
#include "hw/sh4/bmw_cic_fpga.h"
#include "hw/ide/ide-bus.h"
#include "hw/ide/ide-internal.h"
#include "system/blockdev.h"

#define FPGA_VENDOR_ID      0x10ee  /* Xilinx */
#define FPGA_DEVICE_ID      0x7534
#define FPGA_BAR_SIZE       (16 * MiB)

/* System registers */
#define FPGA_INT_LVL_MASK   0x000018    /* bit n masks interrupt level n */
#define FPGA_VERSION        0x000024    /* year:month:day:code */
#define FPGA_VERSION_VALUE  0x00010d00  /* "FPGA CIC D A11 10504A" */

/*
 * IPC core at 0x0B0000: a two-sided mailbox between the SH-4 (side B)
 * and the vehicle I/O controller (side A).  Register names are the ones
 * dev-ipc prints in its register dump.
 *
 *   DATA_B  frame data, 32-bit words, both directions
 *   CTRL_B  0x02 begin transmit, 0x10 end transmit (frame goes to A),
 *           0x01 begin receive, 0x40 receive done,
 *           0x20 / 0x80 acknowledge the interrupt of the same bit
 *   INT_B   0x20 frame from A waiting, 0x80 A has taken our frame
 *   IEN_B   interrupt enables for the same bits
 *
 * Frame: byte 0 = number of bytes after the first two, byte 1 = channel.
 * Channel 0 is flow control: byte 2 = protocol version (0x10), byte 3 =
 * entry count, then 4-byte entries {channel, clients, on, 0}.
 */
#define FPGA_IPC_BASE       0x0b0000
#define IPC_DATA_B          (FPGA_IPC_BASE + 0x10)
#define IPC_CTRL_B          (FPGA_IPC_BASE + 0x14)
#define IPC_INT_B           (FPGA_IPC_BASE + 0x18)
#define IPC_IEN_B           (FPGA_IPC_BASE + 0x1c)
#define IPC_INT_RX          0x20
#define IPC_INT_TXACK       0x80
#define IPC_MAX_WORDS       72
#define IPC_RXQ_FRAMES      16
#define IPC_VERSION         0x10
#define CIC_FPGA_IRQ_IPC    10

/*
 * Two IDE interfaces (devb-eide-hbfpga): the DVD drive is the master on
 * the first, the hard disk the slave on the second.  Each has a small
 * control block at its base and a standard ATA register file at +0x40
 * with the registers 4 bytes apart (device control / alternate status
 * at +0x78).  Both raise interrupt source 12.  The driver is told to
 * use an FPGA DMA engine at base + 0x10000, which is not modelled.
 */
#define FPGA_IDE0_BASE      0x060000
#define FPGA_IDE1_BASE      0x800000
#define FPGA_IDE_TASKFILE   0x40
#define FPGA_IDE_CONTROL    0x78
#define CIC_FPGA_IRQ_IDE    12

OBJECT_DECLARE_SIMPLE_TYPE(CICFpgaState, CIC_FPGA)

struct CICFpgaState {
    PCIDevice pci;

    MemoryRegion mmio;
    uint32_t *regs;
    uint32_t bar0_preset;

    qemu_irq irl;           /* 0 = idle, n + 1 = IRL code n */
    uint32_t pending;       /* bit n: source n asserted */

    IDEBus ide[2];
    bool ide_irq_level[2];

    /* IPC core, host (B) side, with a built-in I/O controller peer */
    uint32_t ipc_int, ipc_ien;
    uint32_t ipc_tx[IPC_MAX_WORDS];
    unsigned ipc_tx_len;
    bool ipc_tx_open;
    uint32_t ipc_rxq[IPC_RXQ_FRAMES][IPC_MAX_WORDS];
    unsigned ipc_rxq_words[IPC_RXQ_FRAMES];
    unsigned ipc_rx_head, ipc_rx_count, ipc_rx_pos;
    bool ipc_flow_sent;
    uint8_t ioc_wakeup_reason, ioc_bus_status, ioc_voltage;
    uint8_t ioc_last_event, ioc_last_data, ioc_status_len;
    uint8_t *ioc_eeprom;
    QEMUTimer ipc_timer;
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

static void ipc_update_irq(CICFpgaState *s)
{
    cic_fpga_irq_in(s, CIC_FPGA_IRQ_IPC, (s->ipc_int & s->ipc_ien) != 0);
}

static void ipc_log_frame(const char *dir, const uint32_t *w, unsigned words)
{
    static int count;
    unsigned len = (w[0] & 0xff) + 2, i;

    if (++count > 3000) {
        return;
    }
    fprintf(stderr, "[IPC] %s ch%u len=%u:", dir, (w[0] >> 8) & 0xff,
            w[0] & 0xff);
    for (i = 2; i < len && i < words * 4; i++) {
        fprintf(stderr, " %02x", (w[i / 4] >> ((i % 4) * 8)) & 0xff);
    }
    fprintf(stderr, "\n");
}

/* Queue a frame from the I/O controller to the host */
static void ipc_ioc_send(CICFpgaState *s, const uint8_t *bytes, unsigned n)
{
    unsigned slot, i;

    if (s->ipc_rx_count == IPC_RXQ_FRAMES || n > IPC_MAX_WORDS * 4) {
        fprintf(stderr, "[IPC] IOC frame dropped\n");
        return;
    }
    slot = (s->ipc_rx_head + s->ipc_rx_count) % IPC_RXQ_FRAMES;
    memset(s->ipc_rxq[slot], 0, sizeof(s->ipc_rxq[slot]));
    for (i = 0; i < n; i++) {
        s->ipc_rxq[slot][i / 4] |= (uint32_t)bytes[i] << ((i % 4) * 8);
    }
    s->ipc_rxq_words[slot] = (n + 3) / 4;
    ipc_log_frame("IOC->SH4", s->ipc_rxq[slot], s->ipc_rxq_words[slot]);
    if (s->ipc_rx_count++ == 0) {
        s->ipc_rx_pos = 0;
        s->ipc_int |= IPC_INT_RX;
        ipc_update_irq(s);
    }
}

static void ipc_ioc_status(CICFpgaState *s, uint8_t event, uint8_t data);

/* The I/O controller's own flow-control frame: every channel switched on */
static void ipc_ioc_flow(void *opaque)
{
    CICFpgaState *s = opaque;
    uint8_t f[4 + 9 * 4];
    int ch;

    f[0] = sizeof(f) - 2;
    f[1] = 0;
    f[2] = IPC_VERSION;
    f[3] = 9;
    for (ch = 0; ch < 9; ch++) {
        f[4 + ch * 4] = ch;
        f[5 + ch * 4] = 1;
        f[6 + ch * 4] = 1;
        f[7 + ch * 4] = 0;
    }
    ipc_ioc_send(s, f, sizeof(f));
    ipc_ioc_status(s, 0, 0);    /* then the controller's first status */
}

/*
 * Channel 2 carries the on/off status exchange (CGOnOffDevCtrl in the
 * application).  The I/O controller's status, as the application
 * decodes it:
 *   [0] protocol version, must be 0x12
 *   [1] wakeup reason (6, 13..16, 18..20 are handled)
 *   [3] bits 3:0 external MOST status, bit 4 external CAN status
 *   [5] supply voltage, raw
 *   [6] event id, [7] event data; 0x55 acknowledges a host event
 * The host's status has its event id in [2] and event data in [4].
 */
#define IOC_CH_ONOFF        2
#define IOC_ONOFF_VERSION   0x12
#define IOC_EVENT_ACK       0x55

static void ipc_ioc_status(CICFpgaState *s, uint8_t event, uint8_t data)
{
    uint8_t f[2 + 16] = { s->ioc_status_len, IOC_CH_ONOFF };

    f[2 + 0] = IOC_ONOFF_VERSION;
    f[2 + 1] = s->ioc_wakeup_reason;
    f[2 + 3] = s->ioc_bus_status;
    f[2 + 5] = s->ioc_voltage;
    f[2 + 6] = event;
    f[2 + 7] = data;
    ipc_ioc_send(s, f, 2 + s->ioc_status_len);
}

/*
 * Channel 6 is the "tunnel" (vdev-tunnelipc): the first data byte picks
 * a sub-channel.  Sub-channel 3 is the EEPROM the I/O controller owns
 * (vdev-eeprom):
 *   host: 01 addr_lo addr_hi len 01           read request
 *   ioc:  AA .. .. .. 01                      acknowledge
 *   ioc:  03 addr_lo addr_hi len data...      "update" with the data
 *   host: AA 01 00 01 01                      acknowledge
 *   host: 02 addr_lo addr_hi len data... 01   write request (then ack)
 */
#define IOC_CH_TUNNEL       6
#define IOC_TUNNEL_E2P      3
#define IOC_E2P_SIZE        0x10000

static uint8_t ipc_tx_byte(CICFpgaState *s, unsigned i)
{
    return i < s->ipc_tx_len * 4 ? (s->ipc_tx[i / 4] >> ((i % 4) * 8)) & 0xff
                                 : 0;
}

static void ipc_ioc_eeprom(CICFpgaState *s, unsigned frame_len)
{
    static const uint8_t ack[] = { 5 + 1, IOC_CH_TUNNEL, IOC_TUNNEL_E2P,
                                   0xaa, 0x01, 0x00, 0x01,
                                   0x01 };
    uint8_t cmd = ipc_tx_byte(s, 3);
    unsigned addr = ipc_tx_byte(s, 4) | (ipc_tx_byte(s, 5) << 8);
    unsigned len = ipc_tx_byte(s, 6), i;
    uint8_t f[3 + 4 + 255];

    if (cmd == 0x01) {
        ipc_ioc_send(s, ack, sizeof(ack));
        f[0] = 1 + 4 + len;
        f[1] = IOC_CH_TUNNEL;
        f[2] = IOC_TUNNEL_E2P;
        f[3] = 0x03;
        f[4] = addr & 0xff;
        f[5] = addr >> 8;
        f[6] = len;
        for (i = 0; i < len; i++) {
            f[7 + i] = s->ioc_eeprom[(addr + i) % IOC_E2P_SIZE];
        }
        ipc_ioc_send(s, f, 7 + len);
    } else if (cmd == 0x02) {
        for (i = 0; i < len && 7 + i < frame_len; i++) {
            s->ioc_eeprom[(addr + i) % IOC_E2P_SIZE] = ipc_tx_byte(s, 7 + i);
        }
        ipc_ioc_send(s, ack, sizeof(ack));
    }
}

/* A complete frame from the host has reached the I/O controller */
static void ipc_host_frame(CICFpgaState *s)
{
    if (s->ipc_tx_len) {
        unsigned ch = (s->ipc_tx[0] >> 8) & 0xff;

        ipc_log_frame("SH4->IOC", s->ipc_tx, s->ipc_tx_len);
        if (ch == 0 && !s->ipc_flow_sent) {
            s->ipc_flow_sent = true;
            timer_mod(&s->ipc_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
        } else if (ch == IOC_CH_ONOFF && (s->ipc_tx[0] & 0xff) >= 7) {
            uint8_t event = s->ipc_tx[1] & 0xff;        /* byte 4: [2] */
            uint8_t data = (s->ipc_tx[1] >> 16) & 0xff; /* byte 6: [4] */

            if (event && (event != s->ioc_last_event ||
                          data != s->ioc_last_data)) {
                ipc_ioc_status(s, event, IOC_EVENT_ACK);
            }
            s->ioc_last_event = event;
            s->ioc_last_data = data;
        } else if (ch == IOC_CH_TUNNEL &&
                   ipc_tx_byte(s, 2) == IOC_TUNNEL_E2P) {
            ipc_ioc_eeprom(s, (s->ipc_tx[0] & 0xff) + 2);
        }
    }
    s->ipc_int |= IPC_INT_TXACK;
    ipc_update_irq(s);
}

static void ipc_ctrl_write(CICFpgaState *s, uint32_t val)
{
    /*
     * Interrupts are events: one per frame.  The handler acknowledges in
     * interrupt context and reads the frame later from a thread.
     */
    s->ipc_int &= ~(val & (IPC_INT_RX | IPC_INT_TXACK));
    if (val & 0x02) {
        s->ipc_tx_open = true;
        s->ipc_tx_len = 0;
    }
    if (val & 0x10) {
        s->ipc_tx_open = false;
        ipc_host_frame(s);
    }
    if (val & 0x01) {
        s->ipc_rx_pos = 0;
    }
    if (val & 0x40) {
        if (s->ipc_rx_count) {
            s->ipc_rx_head = (s->ipc_rx_head + 1) % IPC_RXQ_FRAMES;
            s->ipc_rx_count--;
            s->ipc_rx_pos = 0;
        }
        if (s->ipc_rx_count) {
            s->ipc_int |= IPC_INT_RX;   /* next frame */
        }
    }
    ipc_update_irq(s);
}

static uint32_t ipc_data_read(CICFpgaState *s)
{
    if (!s->ipc_rx_count || s->ipc_rx_pos >= IPC_MAX_WORDS) {
        return 0;
    }
    return s->ipc_rxq[s->ipc_rx_head][s->ipc_rx_pos++];
}

/* Returns the bus index and sets *reg to the ATA register (8 = control) */
static int cic_fpga_ide_decode(hwaddr addr, int *reg)
{
    hwaddr base = (addr & ~0xffffULL) == FPGA_IDE0_BASE ? FPGA_IDE0_BASE :
                  (addr & ~0xffffULL) == FPGA_IDE1_BASE ? FPGA_IDE1_BASE : 1;
    hwaddr off = addr - base;

    if (base == 1) {
        return -1;
    }
    if (off >= FPGA_IDE_TASKFILE && off < FPGA_IDE_TASKFILE + 8 * 4) {
        *reg = (off - FPGA_IDE_TASKFILE) / 4;
    } else if ((off & ~3) == FPGA_IDE_CONTROL) {
        *reg = 8;
    } else {
        return -1;
    }
    return base == FPGA_IDE1_BASE;
}

static void cic_fpga_ide_irq(void *opaque, int n, int level)
{
    CICFpgaState *s = opaque;

    s->ide_irq_level[n] = level;
    cic_fpga_irq_in(s, CIC_FPGA_IRQ_IDE,
                    s->ide_irq_level[0] || s->ide_irq_level[1]);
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

    int ide_reg, ide = cic_fpga_ide_decode(addr, &ide_reg);

    if (ide >= 0) {
        if (ide_reg == 0) {
            return size == 4 ? ide_data_readl(&s->ide[ide], 0)
                             : ide_data_readw(&s->ide[ide], 0);
        }
        return ide_reg == 8 ? ide_status_read(&s->ide[ide], 0)
                            : ide_ioport_read(&s->ide[ide], ide_reg);
    }
    if ((addr & ~3) == FPGA_VERSION) {
        val = FPGA_VERSION_VALUE;
    } else if (addr == IPC_DATA_B && size == 4) {
        return ipc_data_read(s);
    } else if ((addr & ~3) == IPC_INT_B) {
        val = s->ipc_int;
    } else if ((addr & ~3) == IPC_IEN_B) {
        val = s->ipc_ien;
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

    int ide_reg, ide = cic_fpga_ide_decode(addr, &ide_reg);

    if (ide >= 0) {
        if (ide_reg == 0) {
            if (size == 4) {
                ide_data_writel(&s->ide[ide], 0, val);
            } else {
                ide_data_writew(&s->ide[ide], 0, val);
            }
        } else if (ide_reg == 8) {
            ide_ctrl_write(&s->ide[ide], 0, val & 0xff);
        } else {
            if (ide_reg == 7) {
                static int n;
                if (++n <= 400) {
                    fprintf(stderr, "[FPGA-IDE] bus %d command 0x%02x\n",
                            ide, (unsigned)val & 0xff);
                }
            }
            ide_ioport_write(&s->ide[ide], ide_reg, val & 0xff);
        }
        return;
    }
    if (addr == IPC_DATA_B && size == 4) {
        if (s->ipc_tx_open && s->ipc_tx_len < IPC_MAX_WORDS) {
            s->ipc_tx[s->ipc_tx_len++] = val;
        }
        return;
    } else if (addr == IPC_CTRL_B) {
        ipc_ctrl_write(s, val);
        return;
    } else if (addr == IPC_IEN_B) {
        s->ipc_ien = val;
        ipc_update_irq(s);
        return;
    }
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
    for (int i = 0; i < 2; i++) {
        ide_bus_init(&s->ide[i], sizeof(s->ide[i]), DEVICE(dev), i, 2);
        ide_bus_init_output_irq(&s->ide[i],
                                qemu_allocate_irq(cic_fpga_ide_irq, s, i));
    }
    timer_init_ms(&s->ipc_timer, QEMU_CLOCK_VIRTUAL, ipc_ioc_flow, s);
    /* The capture has no EEPROM image: start erased */
    s->ioc_eeprom = g_malloc(IOC_E2P_SIZE);
    memset(s->ioc_eeprom, 0xff, IOC_E2P_SIZE);
    {
        /* Bring-up knobs until the right values are known */
        const char *e;

        s->ioc_wakeup_reason = (e = getenv("CIC_IOC_WUR")) ? atoi(e) : 16;
        s->ioc_bus_status = (e = getenv("CIC_IOC_BUS")) ?
                            strtoul(e, NULL, 0) : 0x10;
        s->ioc_status_len = (e = getenv("CIC_IOC_LEN")) ? atoi(e) : 9;
        s->ioc_voltage = (e = getenv("CIC_IOC_VOLT")) ?
                         strtoul(e, NULL, 0) : 0x80;
    }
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

void cic_fpga_attach_drives(PCIDevice *dev, DriveInfo *hd, DriveInfo *dvd)
{
    CICFpgaState *s = CIC_FPGA(dev);

    if (dvd) {
        ide_bus_create_drive(&s->ide[0], 0, dvd);   /* master */
    }
    if (hd) {
        ide_bus_create_drive(&s->ide[1], 1, hd);    /* slave */
    }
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
