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
#include "chardev/char.h"
#include "chardev/char-fe.h"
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
#include "ui/input.h"
#include "standard-headers/linux/input.h"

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
#define MLB_NUM_MODULES     4
#define MLB_FIFO_WORDS      512
#define DSP_MSG_WORDS       512     /* 2 KiB shared memory */
#define DSP_Q_LEN           16
#define IPC_MAX_WORDS       72
#define IPC_RXQ_FRAMES      64
#define IPC_VERSION         0x10
#define RING_MAX_RECORD     4096
#define CIC_FPGA_IRQ_IPC    10

/*
 * Function blocks identify themselves through an indexed register: the
 * driver writes an index 0..7 and reads back one identity byte.  Bytes
 * 0..3 are the core type and revision, bytes 4..6 its build date code.
 * The values are ones the drivers in the CIC image accept; what the real
 * FPGA reports was not captured.
 *
 *   MLB (dev-mlb):      core version 55010000, 55020000 or 57010000
 *   DSP EMIF (dspipc):  type 44, byte 2 = 01, date 06275a or 06304a
 */
#define FPGA_MLB_ID         0x08001c
#define FPGA_EMIF_ID        0x040000

static const struct {
    uint32_t reg;
    uint8_t id[8];
} cic_fpga_ids[] = {
    { FPGA_MLB_ID,  { 0x57, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } },
    { FPGA_EMIF_ID, { 0x44, 0x00, 0x01, 0x00, 0x06, 0x30, 0x4a, 0x00 } },
};

/* Returns the identity byte selected at register @addr, or -1. */
static int cic_fpga_id_read(uint32_t addr, uint32_t index)
{
    for (int i = 0; i < ARRAY_SIZE(cic_fpga_ids); i++) {
        if (cic_fpga_ids[i].reg == addr && index < 8) {
            return cic_fpga_ids[i].id[index];
        }
    }
    return -1;
}

/*
 * Audio buffers (io-audio, deva-ctrl-hb_fpga.so).  A playback buffer has
 * its sample FIFO at the block base and byte registers from +0x8000:
 * +0x800c is the FIFO size in units of 64 bytes (the driver divides by
 * it, so it must not read as zero), +0x8010/+0x8018/+0x801c are control.
 * The capture buffer has 16-bit registers: control +0, status +4 and
 * feature +8, whose low nibble n gives a buffer of 2^(n+1) bytes.
 * The sizes are assumptions; the real FPGA's values were not captured.
 */
#define FPGA_AUDIO_PLAY_SIZE    0x800c
#define FPGA_AUDIO_CAP_BASE     0x0e0000
#define FPGA_AUDIO_CAP_FEATURE  0x08

static const uint32_t cic_fpga_audio_play[] = {
    0x180000, 0x160000, 0x2a0000, 0x2c0000, 0x280000,
};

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
    unsigned ioc_eeprom_used;
    QEMUTimer ipc_timer;
    QEMUTimer ioc_status_timer;
    unsigned ioc_status_period_ms;
    QEMUTimer most_timer;
    uint8_t most_mpr, most_sbc, most_rx_seq;
    QEMUTimer veh_timer;
    bool veh_notify;
    uint16_t veh_addr;      /* the invented vehicle node: address, position */
    uint8_t veh_pos;
    /* the car's MOST ring, on the chardev "cic-most" (see ring_receive) */
    CharFrontend ring;
    bool ring_attached, most_net_on;
    uint8_t ring_mpr;
    uint8_t ring_in[2 + RING_MAX_RECORD];
    unsigned ring_in_len;
    /* iDrive controller (FBlock 0xE5) on the same node */
    bool ctl_notify;
    uint8_t ctl_count;
    uint8_t hmi_lang;
    uint16_t ctl_pos;
    uint16_t ctl_hidden;        /* turns made while diverted */
    uint8_t veh_clamp[24], veh_terminal[24];
    unsigned veh_clamp_len, veh_terminal_len;
    /* audio DSP stand-in */
    uint32_t dsp_ctrl, dsp_int, dsp_ien, dsp_imask;
    uint32_t dsp_mtx, dsp_mrx, dsp_ctx, dsp_crx, dsp_crx_count;
    uint32_t dsp_todo;          /* events to raise when dsp_timer fires */
    uint32_t dsp_todo_crx;
    QEMUTimer dsp_timer;
    /* messages to the host: the DSP's side of the shared memory, a queue */
    uint32_t dsp_out[DSP_MSG_WORDS];
    uint32_t dsp_q[DSP_Q_LEN][1 + DSP_MSG_WORDS];   /* mailbox, data */
    unsigned dsp_q_head, dsp_q_count;
    bool dsp_out_busy;          /* host has not fetched the last one yet */
    QEMUTimer dsp_out_timer;
    QEMUTimer dsp_alive_timer;
    uint32_t dsp_msg_id;
    /* MLB modules */
    struct {
        uint32_t chan, int_source, int_enable;
        uint32_t tx[MLB_FIFO_WORDS];
        unsigned tx_len;
        uint32_t rx[MLB_FIFO_WORDS];
        unsigned rx_len, rx_pos;
        uint32_t rx_tag;
    } mlb[MLB_NUM_MODULES];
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
    unsigned ch = (w[0] >> 8) & 0xff;

    /* the periodic status (2) and MOST (4) channels fill the log quickly */
    if ((ch == 2 || ch == 4) && ++count > 3000) {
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
    timer_mod(&s->ioc_status_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->ioc_status_period_ms);
}

/*
 * The application reads the controller's status with a 1.5 s timeout and
 * treats a timeout as a dead link, so the status is repeated cyclically.
 */
static void ipc_ioc_status_tick(void *opaque)
{
    CICFpgaState *s = opaque;

    if (s->ipc_rx_count < 2) {
        ipc_ioc_status(s, 0, 0);
    }
    timer_mod(&s->ioc_status_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->ioc_status_period_ms);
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

/*
 * CIC_EEPROM=<file> is the EEPROM image: loaded at start (a shorter file
 * leaves the rest erased), and with CIC_EEPROM_SAVE=1 written back after
 * every write, so that what the unit stores survives a restart.
 *
 * The unit's own /dev/eeprom/.raw is the 8 KiB device without its first
 * 12 bytes; a file of that size (8180 bytes) is taken to be such a dump
 * and loaded at address 12.  Saved images are always the full device.
 */
#define IOC_E2P_DEV_SIZE    0x2000
#define IOC_E2P_RAW_SKIP    12

static void ioc_eeprom_load(CICFpgaState *s)
{
    const char *path = getenv("CIC_EEPROM");
    FILE *f = path ? fopen(path, "rb") : NULL;

    memset(s->ioc_eeprom, 0xff, IOC_E2P_SIZE);
    if (f) {
        size_t n = fread(s->ioc_eeprom, 1, IOC_E2P_SIZE, f);

        fclose(f);
        if (n == IOC_E2P_DEV_SIZE - IOC_E2P_RAW_SKIP) {
            memmove(s->ioc_eeprom + IOC_E2P_RAW_SKIP, s->ioc_eeprom, n);
            memset(s->ioc_eeprom, 0xff, IOC_E2P_RAW_SKIP);
            n += IOC_E2P_RAW_SKIP;
        }
        s->ioc_eeprom_used = n;
        fprintf(stderr, "[E2P] loaded %zu bytes from %s\n", n, path);
    } else if (path && !getenv("CIC_EEPROM_SAVE")) {
        fprintf(stderr, "[E2P] cannot read %s: starting erased\n", path);
    }
}

static void ioc_eeprom_save(CICFpgaState *s)
{
    const char *path = getenv("CIC_EEPROM");
    FILE *f;

    if (!path || !getenv("CIC_EEPROM_SAVE")) {
        return;
    }
    f = fopen(path, "wb");
    if (f) {
        fwrite(s->ioc_eeprom, 1,
               MAX(s->ioc_eeprom_used, (unsigned)IOC_E2P_DEV_SIZE), f);
        fclose(f);
    }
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
        if (getenv("CIC_EEPROM_LOG")) {
            fprintf(stderr, "[E2P] read  0x%04x len %u :", addr, len);
            for (i = 0; i < len && i < 16; i++) {
                fprintf(stderr, " %02x", s->ioc_eeprom[(addr + i) % IOC_E2P_SIZE]);
            }
            fprintf(stderr, "\n");
        }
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
        if (getenv("CIC_EEPROM_LOG")) {
            fprintf(stderr, "[E2P] write 0x%04x len %u\n", addr, len);
        }
        ioc_eeprom_save(s);
        ipc_ioc_send(s, ack, sizeof(ack));
    }
}

/* A complete frame from the host has reached the I/O controller */
/*
 * Channel 3 is the "IPC decoder" link between the application's MOST layer
 * and the I/O controller, which owns the MOST network controller.  The
 * first data byte is a class: 0 resources, 1 network events, 2 MOST
 * messages, 3 general.  A general frame of type 0 is the start-up info
 * {timestamp[4], IPC version[3]} that each side sends the other; the
 * application speaks version 1.3.0.  Only that exchange is answered so far.
 */
#define IOC_CH_MOST         3
#define IOC_MOST_GENERAL    3
#define IOC_MOST_STARTUP    0
/*
 * Class 1 frames are network events: a 16-bit big-endian event code and
 * parameters.  Code 2 is the network state: 0 = NetOn followed by three
 * bytes (maximum position, i.e. the number of nodes; an unknown byte; the
 * synchronous boundary), 1 = NetOff, 3 = Start.  Code 24 = NetReady,
 * 25 = NetNotReady.
 */
#define IOC_MOST_EVENT      1
#define IOC_MOST_EV_STATE   2
#define IOC_MOST_STATE_ON   0

static void ipc_ioc_most_neton(void *opaque)
{
    CICFpgaState *s = opaque;
    uint8_t f[2 + 7] = { 7, IOC_CH_MOST, IOC_MOST_EVENT,
                         0, IOC_MOST_EV_STATE, IOC_MOST_STATE_ON,
                         s->most_mpr, 0, s->most_sbc };
    /* code 32: the node count changed, {new, old}; this starts the scan */
    uint8_t m[2 + 5] = { 5, IOC_CH_MOST, IOC_MOST_EVENT, 0, 32,
                         s->most_mpr, 0 };

    s->most_net_on = true;
    ipc_ioc_send(s, f, sizeof(f));
    ipc_ioc_send(s, m, sizeof(m));
    if (getenv("CIC_MOST_SCAN")) {
        /*
         * Experiment: announce function blocks lo..hi (instance 1) as
         * hosted by the I/O controller and see which ones the application
         * subscribes to.  CIC_MOST_SCAN=lo-hi[,type]
         */
        unsigned lo = 3, hi = 0x21, type = 0, inst = 1;

        sscanf(getenv("CIC_MOST_SCAN"), "%x-%x,%u,%x", &lo, &hi, &type,
               &inst);
        for (unsigned fb = lo; fb <= hi; ) {
            uint8_t g[2 + 2 + 2 * 20] = { 0, IOC_CH_MOST, 0, type };
            unsigned n = 0;

            for (; fb <= hi && n < 20; fb++) {
                g[4 + 2 * n] = fb;
                g[5 + 2 * n] = inst;
                n++;
            }
            g[0] = 2 + 2 * n;
            ipc_ioc_send(s, g, 4 + 2 * n);
        }
    }
}

static void ipc_ioc_most(CICFpgaState *s, unsigned len)
{
    if (len >= 9 && ipc_tx_byte(s, 2) == IOC_MOST_GENERAL &&
        ipc_tx_byte(s, 3) == IOC_MOST_STARTUP) {
        uint8_t f[2 + 9] = { 9, IOC_CH_MOST, IOC_MOST_GENERAL,
                             IOC_MOST_STARTUP, 0, 0, 0, 1,
                             ipc_tx_byte(s, 8), ipc_tx_byte(s, 9),
                             ipc_tx_byte(s, 10) };
        ipc_ioc_send(s, f, sizeof(f));
        if (s->most_mpr) {
            timer_mod(&s->most_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 200);
        }
    } else if (len == 4 && ipc_tx_byte(s, 2) == 0 && ipc_tx_byte(s, 3) == 0 &&
               getenv("CIC_MOST_FBREPLY")) {
        /*
         * Experiment: answer a function-block registration {block,
         * instance} with a class-0 item of the given type.
         * CIC_MOST_FBREPLY=type[,third byte]
         */
        unsigned type = 16, third = 0x100;
        uint8_t f[2 + 5] = { 4, IOC_CH_MOST, 0, 0,
                             ipc_tx_byte(s, 4), ipc_tx_byte(s, 5), 0 };

        sscanf(getenv("CIC_MOST_FBREPLY"), "%u,%x", &type, &third);
        f[3] = type;
        if (third < 0x100) {
            f[0] = 5;
            f[6] = third;
        }
        ipc_ioc_send(s, f, 2 + f[0]);
    }
}

/*
 * Channel 4 carries the MOST control messages themselves.  A frame is a
 * sequence byte, a message count and that many messages:
 *
 *   length (header + data), then the 11-byte header
 *     address[2]  target (to the network) or source (from it)
 *     FBlockID, InstID, FktID[2], OpType, data length[2], 0, 0xff
 *   the data, and the trailer fa de.
 *
 * For each message it sends the application wants a transmit status: a
 * message with FktID 0xffff whose data is {status, FktID[2], OpType};
 * status 0x10 is success.
 *
 * The application is the network master and scans the other nodes with
 * NetBlock.FBlockIDs.Get to 0x0400 + position.  The stand-in answers for
 * the nodes it invents (see most_node_fblocks).
 */
#define IOC_CH_MOSTMSG      4
#define MOST_HDR_LEN        11
#define MOST_FKT_TXSTATUS   0xffff
#define MOST_XMIT_SUCCESS   0x10
#define MOST_FB_NETBLOCK    0x01
#define MOST_FKT_FBLOCKIDS  0x000
#define MOST_OP_GET         0x1
#define MOST_OP_STATUS      0xc
#define MOST_MAX_DATA       232     /* one IPC frame: length byte <= 255 */

static void most_send(CICFpgaState *s, uint16_t addr, uint8_t fb,
                      uint8_t inst, uint16_t fkt, uint8_t op,
                      const uint8_t *data, unsigned n)
{
    uint8_t f[2 + 3 + MOST_HDR_LEN + MOST_MAX_DATA + 2];
    uint8_t *h = f + 5;

    if (n > MOST_MAX_DATA) {
        fprintf(stderr, "[MOST] message of %u bytes dropped\n", n);
        return;
    }
    f[0] = 3 + MOST_HDR_LEN + n + 2;
    f[1] = IOC_CH_MOSTMSG;
    f[2] = s->most_rx_seq++;
    f[3] = 1;
    f[4] = MOST_HDR_LEN + n;
    h[0] = addr >> 8;
    h[1] = addr;
    h[2] = fb;
    h[3] = inst;
    h[4] = fkt >> 8;
    h[5] = fkt;
    h[6] = op;
    h[7] = n >> 8;
    h[8] = n;
    h[9] = 0;
    h[10] = 0xff;
    if (n) {
        memcpy(h + MOST_HDR_LEN, data, n);
    }
    h[MOST_HDR_LEN + n] = 0xfa;
    h[MOST_HDR_LEN + n + 1] = 0xde;
    ipc_ioc_send(s, f, 2 + f[0]);
}

#define MOST_FB_VEHICLE         0x05
#define MOST_FB_CONTROLLER      0xe5

/* Function blocks of the invented node at ring position @pos, as pairs. */
static unsigned most_node_fblocks(CICFpgaState *s, unsigned pos,
                                  uint8_t *list)
{
    if (pos == s->veh_pos) {
        /*
         * A vehicle gateway: FBlock 0x05 "Vehicle", instance 0 (terminal
         * state) and FBlock 0xE5, instance 1 (the iDrive controller).
         * CIC_MOST_NODE1="bb.ii,bb.ii" replaces the list (experiments).
         */
        const char *e = getenv("CIC_MOST_NODE1");
        unsigned n = 0, fb, inst;
        int used;

        if (!e) {
            list[0] = MOST_FB_VEHICLE;
            list[1] = 0;
            list[2] = MOST_FB_CONTROLLER;
            list[3] = 1;
            return 4;
        }
        while (n < 30 && sscanf(e, "%x.%x%n", &fb, &inst, &used) == 2) {
            list[n++] = fb;
            list[n++] = inst;
            e += used;
            if (*e == ',') {
                e++;
            }
        }
        return n;
    }
    return 0;
}

/*
 * The invented node 1 is the vehicle gateway.  Its FBlock 0x05 "Vehicle"
 * (instance 0) is where the application's power-state logic gets the
 * terminal state: it sets notifications (FktID 0x001) for ClampStatus
 * 0x220 and TerminalStatus 0x21f, among others, and falls back to
 * "unknown" and standby when no status arrives for 5 s.  The stand-in
 * sends both once a second after the first notification request.
 */
#define MOST_NODE_VEHICLE       0x0101  /* its address without a ring */
#define MOST_NODE_VEHICLE_RING  0x01f0  /* and next to the ring's nodes */
#define MOST_FKT_NOTIFICATION   0x001
#define MOST_FKT_TERMINAL       0x21f
#define MOST_FKT_CLAMP          0x220

static void veh_status(void *opaque)
{
    CICFpgaState *s = opaque;

    most_send(s, s->veh_addr, MOST_FB_VEHICLE, 0, MOST_FKT_CLAMP,
              MOST_OP_STATUS, s->veh_clamp, s->veh_clamp_len);
    most_send(s, s->veh_addr, MOST_FB_VEHICLE, 0, MOST_FKT_TERMINAL,
              MOST_OP_STATUS, s->veh_terminal, s->veh_terminal_len);
    timer_mod(&s->veh_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

/*
 * The iDrive controller.  In the car it is a K-CAN device; the application
 * sees it as FBlock 0xE5 instance 1 and asks for notification of three
 * functions.  Data layouts as documented by the IDEmu project (its
 * docs/CIC.md), all Status messages from the controller:
 *
 *   0xC10 rotary encoder   01 1d <count> <position, 2 bytes> 1e 00
 *   0xC20 push button      01 1d <count> <state> <direction> <field> <bits>
 *         field 0x1e: knob pressed (bits 1)
 *         field 0x1d: knob tilted, direction 1 up, 2 right, 4 down, 8 left
 *         field 0:    keys, bits 1 MENU, 2 BACK, 4 OPTION, 8 RADIO, 16 CD,
 *                     32 NAV, 64 TEL
 *         state 1 pressed, 0 released
 *   0xC30 encoder configuration: the application sets 1d 01 <n> ..., the
 *         answer 01 1d <n> 00 enables the encoder
 *
 * <count> numbers the controller's messages; the position is absolute.
 * Keys in the QEMU window stand in for the controller:
 *   Return press, arrows tilt, Page Up/Down or , . turn,
 *   M menu, Backspace/Esc back, O option, R radio, C CD, N nav, T telephone
 *   L next language (see ctl_send_language)
 */
#define MOST_FKT_CTL_ROTARY     0xc10
#define MOST_FKT_CTL_BUTTON     0xc20
#define MOST_FKT_CTL_CONFIG     0xc30
#define CTL_FIELD_KEYS          0x00
#define CTL_FIELD_TILT          0x1d
#define CTL_FIELD_PRESS         0x1e

/*
 * CIC_CTL_EVENTS=<file>: the controller events are also appended to this
 * file, one line each and flushed at once, for a host program that wants to
 * follow the controller (the general log is capped and far too busy).
 *
 * While a file "<file>.divert" exists the events go to that file only and
 * not to the CIC: the host program has the controller to itself (the BMW
 * menu under a projected picture does not move).  The CIC does not see the
 * turns made meanwhile, its knob position goes on where it was.
 */
static char *ctl_divert_path;

static bool ctl_diverted(void)
{
    return ctl_divert_path && access(ctl_divert_path, F_OK) == 0;
}

static void G_GNUC_PRINTF(1, 2) ctl_event(const char *fmt, ...)
{
    static FILE *f;
    static bool tried;
    va_list ap;

    if (!tried) {
        const char *path = getenv("CIC_CTL_EVENTS");

        tried = true;
        f = path && *path ? fopen(path, "a") : NULL;
        if (f) {
            ctl_divert_path = g_strdup_printf("%s.divert", path);
        }
        if (f) {
            setvbuf(f, NULL, _IOLBF, 0);
        }
    }
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    if (f) {
        va_start(ap, fmt);
        vfprintf(f, fmt, ap);
        va_end(ap);
    }
}

static void ctl_send_rotary(CICFpgaState *s)
{
    uint16_t pos = s->ctl_pos - s->ctl_hidden;
    uint8_t d[7] = { 0x01, 0x1d, s->ctl_count++, pos >> 8, pos, 0x1e, 0x00 };

    ctl_event("[CTL] rotary position %u\n", s->ctl_pos);
    most_send(s, s->veh_addr, MOST_FB_CONTROLLER, 1,
              MOST_FKT_CTL_ROTARY, MOST_OP_STATUS, d, sizeof(d));
}

static void ctl_send_button(CICFpgaState *s, bool down, uint8_t dir,
                            uint8_t field, uint8_t bits)
{
    uint8_t d[7] = { 0x01, 0x1d, s->ctl_count++, down, dir, field, bits };

    ctl_event("[CTL] button %s dir %u field 0x%02x bits 0x%02x\n",
              down ? "down" : "up", dir, field, bits);
    if (ctl_diverted()) {
        return;
    }
    most_send(s, s->veh_addr, MOST_FB_CONTROLLER, 1,
              MOST_FKT_CTL_BUTTON, MOST_OP_STATUS, d, sizeof(d));
}

/*
 * The user interface language comes from the vehicle: a Set of
 * HumanMachineInterface.CurrentLanguage (FBlock 0x10 instance 1, FktID
 * 0x200) with a language number; without it the HMI stays German.  Numbers
 * as measured by the IDEmu project: 1 German, 2 English (UK), 4 Spanish,
 * 5 Italian, 6 French, 8 Dutch.  CIC_HMI_LANG=<n> selects one; it is sent
 * once the HMI has configured the controller.
 */
#define MOST_FB_HMI             0x10
#define MOST_FKT_HMI_LANGUAGE   0x200

static void ctl_send_language(CICFpgaState *s)
{
    const char *e = getenv("CIC_HMI_LANG");

    if (!s->hmi_lang && e) {
        s->hmi_lang = strtoul(e, NULL, 0);
    }
    if (s->hmi_lang) {
        fprintf(stderr, "[CTL] language %u\n", s->hmi_lang);
        most_send(s, s->veh_addr, MOST_FB_HMI, 1,
                  MOST_FKT_HMI_LANGUAGE, 0, &s->hmi_lang, 1);
    }
}

static void ctl_key_event(DeviceState *dev, QemuConsole *src,
                          QemuInputEvent *evt)
{
    CICFpgaState *s = CIC_FPGA(dev);
    bool down = evt->key.down;
    int turn = 0;

    if (!s->ctl_notify) {
        return;
    }
    switch (evt->key.key) {
    case KEY_ENTER:
    case KEY_KPENTER:
        ctl_send_button(s, down, 0, CTL_FIELD_PRESS, 1);
        break;
    case KEY_UP:
        ctl_send_button(s, down, 1, CTL_FIELD_TILT, 0);
        break;
    case KEY_RIGHT:
        ctl_send_button(s, down, 2, CTL_FIELD_TILT, 0);
        break;
    case KEY_DOWN:
        ctl_send_button(s, down, 4, CTL_FIELD_TILT, 0);
        break;
    case KEY_LEFT:
        ctl_send_button(s, down, 8, CTL_FIELD_TILT, 0);
        break;
    case KEY_M:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 1);
        break;
    case KEY_BACKSPACE:
    case KEY_ESC:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 2);
        break;
    case KEY_O:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 4);
        break;
    case KEY_R:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 8);
        break;
    case KEY_C:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 16);
        break;
    case KEY_N:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 32);
        break;
    case KEY_T:
        ctl_send_button(s, down, 0, CTL_FIELD_KEYS, 64);
        break;
    case KEY_L:
        /* the vehicle's language setting: next language */
        if (down) {
            s->hmi_lang = s->hmi_lang % 24 + 1;
            ctl_send_language(s);
        }
        break;
    case KEY_PAGEDOWN:
    case KEY_DOT:
        turn = 1;
        break;
    case KEY_PAGEUP:
    case KEY_COMMA:
        turn = -1;
        break;
    default:
        break;
    }
    if (turn && down) {
        s->ctl_pos += turn;
        if (ctl_diverted()) {
            s->ctl_hidden += turn;
            ctl_event("[CTL] rotary position %u\n", s->ctl_pos);
        } else {
            ctl_send_rotary(s);
        }
    }
}

static const QemuInputHandler ctl_input_handler = {
    .name  = "BMW iDrive controller",
    .mask  = INPUT_EVENT_MASK_KEY,
    .event = ctl_key_event,
};

/*
 * The car's MOST ring.  With a chardev "cic-most" (a socket to e90emu's
 * most.sock or to most_broker) the I/O controller stand-in is a node of
 * that ring, its timing master: control messages the application sends go
 * out on it and messages for this node come in.  Records as in e90diag's
 * c166emu/most_common.h: length[2] (type + payload), type, payload;
 *   01 HELLO  flags (1 = timing master), name
 *   02 RING   number of nodes, this node's position
 *   10 MSG    source[2] target[2] FBlockID InstID FktID[2] OpType data
 * The invented vehicle node stays, after the ring's nodes: with n nodes on
 * the ring the application sees n + 1, the last one at MOST_NODE_VEHICLE_RING.
 */
#define RING_REC_HELLO      0x01
#define RING_REC_RING       0x02
#define RING_REC_MSG        0x10
#define MOST_NODE_CIC       0x0100

static void ring_send(CICFpgaState *s, uint16_t tgt, uint8_t fb, uint8_t inst,
                      uint16_t fkt, uint8_t op, const uint8_t *data,
                      unsigned n)
{
    uint8_t r[3 + 9 + MOST_MAX_DATA + 16] = {
        (1 + 9 + n) >> 8, 1 + 9 + n, RING_REC_MSG,
        MOST_NODE_CIC >> 8, MOST_NODE_CIC & 0xff, tgt >> 8, tgt,
        fb, inst, fkt >> 8, fkt, op,
    };

    memcpy(r + 12, data, n);
    qemu_chr_fe_write_all(&s->ring, r, 12 + n);
}

static void ring_layout(CICFpgaState *s, uint8_t mpr)
{
    uint8_t old = s->most_mpr;

    s->ring_mpr = mpr;
    s->veh_pos = mpr;
    s->veh_addr = MOST_NODE_VEHICLE_RING;
    s->most_mpr = mpr + 1;
    fprintf(stderr, "[MOST] ring of %u nodes; the application sees %u\n",
            mpr, s->most_mpr);
    if (s->most_net_on && s->most_mpr != old) {
        /* code 32: the node count changed; the application scans again */
        uint8_t m[2 + 5] = { 5, IOC_CH_MOST, IOC_MOST_EVENT, 0, 32,
                             s->most_mpr, old };

        ipc_ioc_send(s, m, sizeof(m));
    }
}

static void ring_record(CICFpgaState *s, uint8_t type, const uint8_t *p,
                        unsigned n)
{
    if (type == RING_REC_RING && n >= 2) {
        ring_layout(s, p[0]);
    } else if (type == RING_REC_MSG && n >= 9) {
        uint16_t src = p[0] << 8 | p[1], tgt = p[2] << 8 | p[3];
        uint16_t fkt = (p[6] << 8 | p[7]) & 0xfff;

        if (tgt != MOST_NODE_CIC && tgt != 0x0400 && tgt != 0x03c8 &&
            tgt != 0xffff && (tgt & 0xff00) != 0x0300) {
            return;
        }
        fprintf(stderr, "[MOST] ring %04x -> app  %02x.%02x  fkt %03x op %x  "
                "len %u\n", src, p[4], p[5], fkt, p[8], n - 9);
        most_send(s, src, p[4], p[5], fkt, p[8], p + 9, n - 9);
    }
}

static int ring_can_receive(void *opaque)
{
    CICFpgaState *s = opaque;

    return sizeof(s->ring_in) - s->ring_in_len;
}

static void ring_receive(void *opaque, const uint8_t *buf, int size)
{
    CICFpgaState *s = opaque;

    memcpy(s->ring_in + s->ring_in_len, buf, size);
    s->ring_in_len += size;
    while (s->ring_in_len >= 3) {
        unsigned len = (s->ring_in[0] << 8 | s->ring_in[1]) + 2;

        if (len < 3 || len > sizeof(s->ring_in)) {
            s->ring_in_len = 0;         /* out of step: drop */
            break;
        }
        if (s->ring_in_len < len) {
            break;
        }
        ring_record(s, s->ring_in[2], s->ring_in + 3, len - 3);
        memmove(s->ring_in, s->ring_in + len, s->ring_in_len - len);
        s->ring_in_len -= len;
    }
}

static void ring_event(void *opaque, QEMUChrEvent event)
{
    CICFpgaState *s = opaque;
    static const uint8_t hello[] = { 0, 5, RING_REC_HELLO, 1, 'c', 'i', 'c' };

    if (event == CHR_EVENT_OPENED) {
        s->ring_in_len = 0;
        qemu_chr_fe_write_all(&s->ring, hello, sizeof(hello));
    }
}

static void ipc_ioc_mostmsg(CICFpgaState *s, unsigned len)
{
    unsigned count = ipc_tx_byte(s, 3);
    unsigned o = 4;

    while (count-- && o + 1 + MOST_HDR_LEN <= len + 2) {
        unsigned plen = ipc_tx_byte(s, o);
        uint16_t addr = ipc_tx_byte(s, o + 1) << 8 | ipc_tx_byte(s, o + 2);
        uint8_t fb = ipc_tx_byte(s, o + 3);
        uint8_t inst = ipc_tx_byte(s, o + 4);
        uint16_t fkt = ipc_tx_byte(s, o + 5) << 8 | ipc_tx_byte(s, o + 6);
        uint8_t op = ipc_tx_byte(s, o + 7);
        uint8_t st[4] = { MOST_XMIT_SUCCESS, fkt >> 8, fkt, op };
        unsigned pos = addr - 0x0400;
        bool own = addr == s->veh_addr || pos == s->veh_pos;

        fprintf(stderr, "[MOST] app -> %04x  %02x.%02x  fkt %03x op %x  "
                "len %u:", addr, fb, inst, fkt, op, plen - MOST_HDR_LEN);
        for (unsigned k = 0; k < plen - MOST_HDR_LEN && k < 16; k++) {
            fprintf(stderr, " %02x", ipc_tx_byte(s, o + 1 + MOST_HDR_LEN + k));
        }
        fprintf(stderr, "\n");
        most_send(s, addr, fb, inst, MOST_FKT_TXSTATUS, op, st, sizeof(st));
        if (s->ring_attached && !own && plen >= MOST_HDR_LEN) {
            uint8_t d[MOST_MAX_DATA + 16];
            unsigned n = MIN(plen - MOST_HDR_LEN, sizeof(d));

            for (unsigned k = 0; k < n; k++) {
                d[k] = ipc_tx_byte(s, o + 1 + MOST_HDR_LEN + k);
            }
            ring_send(s, addr, fb, inst, fkt, op, d, n);
        }
        if (fb == MOST_FB_NETBLOCK && fkt == MOST_FKT_FBLOCKIDS &&
            op == MOST_OP_GET && pos >= 1 && pos < s->most_mpr &&
            (own || !s->ring_attached)) {
            uint8_t list[32];
            unsigned n = most_node_fblocks(s, pos, list);

            most_send(s, own ? s->veh_addr : 0x0100 + pos, MOST_FB_NETBLOCK,
                      pos, MOST_FKT_FBLOCKIDS, MOST_OP_STATUS, list, n);
        }
        if (addr == s->veh_addr && fb == MOST_FB_VEHICLE &&
            fkt == MOST_FKT_NOTIFICATION && !s->veh_notify) {
            s->veh_notify = true;
            timer_mod(&s->veh_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20);
        }
        if (addr == s->veh_addr && fb == MOST_FB_CONTROLLER) {
            if (fkt == MOST_FKT_NOTIFICATION && op == 0) {
                /*
                 * Set: control byte, device, then the functions.  A new
                 * notification is answered with the current status.
                 */
                unsigned k;

                s->ctl_notify = true;
                for (k = 3; k + 1 < plen - MOST_HDR_LEN; k += 2) {
                    unsigned b = o + 1 + MOST_HDR_LEN + k;
                    uint16_t f = ipc_tx_byte(s, b) << 8 | ipc_tx_byte(s, b + 1);

                    if (f == MOST_FKT_CTL_ROTARY) {
                        ctl_send_rotary(s);
                    } else if (f == MOST_FKT_CTL_BUTTON) {
                        ctl_send_button(s, false, 0, 0, 0);
                    } else if (f == MOST_FKT_CTL_CONFIG) {
                        static const uint8_t d[4] = { 0x01, 0x1d, 0, 0 };

                        most_send(s, addr, fb, inst, f, MOST_OP_STATUS, d,
                                  sizeof(d));
                    }
                }
            } else if (fkt == MOST_FKT_CTL_CONFIG && plen >= MOST_HDR_LEN + 3) {
                uint8_t d[4] = { 0x01, 0x1d,
                                 ipc_tx_byte(s, o + 1 + MOST_HDR_LEN + 2),
                                 0x00 };

                most_send(s, addr, fb, inst, fkt, MOST_OP_STATUS, d,
                          sizeof(d));
                ctl_send_language(s);
            }
        }
        o += 1 + plen + 2;
    }
}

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
        } else if (ch == IOC_CH_MOST) {
            ipc_ioc_most(s, s->ipc_tx[0] & 0xff);
        } else if (ch == IOC_CH_MOSTMSG) {
            ipc_ioc_mostmsg(s, s->ipc_tx[0] & 0xff);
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

/*
 * Audio DSP (TI DRA300) behind the EMIF block at 0x040000, as dev-dspipc
 * (dspipc-dra300.so) uses it.  Host and DSP share a memory window at
 * +0x8000 and exchange through two register pairs:
 *
 *   0x08  control: bit 0 interrupt enable, bit 1 DSP out of reset,
 *         bit 4 start the downloaded application
 *   0x20  interrupt status, 0x24 the same masked; writing ones clears
 *   0x28  interrupt enable, 0x2c interrupt mask
 *   0x30  write: mailbox to the DSP (type << 16 | length), the data is in
 *         the shared memory; read: mailbox from the DSP
 *   0x34  write: control value to the DSP; read: control value from it
 *   0x38  number of control values the DSP has sent
 *
 * Interrupt causes: bit 0 message from the DSP, bit 1 the DSP has taken
 * the host's mailbox, bit 2 control value from the DSP.
 *
 * There is no DSP: this stand-in gives the answers its boot loader and
 * firmware would.  Boot: loader started -> control value 0xabcd;
 * download command (mailbox type 4) -> 0xd00f; application started ->
 * 0x1234.
 */
#define FPGA_EMIF_BASE      0x040000
#define EMIF_CTRL           0x08
#define EMIF_INT_STAT       0x20
#define EMIF_INT_PEND       0x24
#define EMIF_INT_ENA        0x28
#define EMIF_INT_MASK       0x2c
#define EMIF_MAILBOX        0x30
#define EMIF_CONTROL        0x34
#define EMIF_CRX_COUNT      0x38
#define EMIF_DPRAM          0x8000
#define EMIF_CTRL_IEN       0x01
#define EMIF_CTRL_RUN       0x02
#define EMIF_CTRL_START     0x10
#define EMIF_INT_MRX        0x01
#define EMIF_INT_MTX        0x02
#define EMIF_INT_CRX        0x04
#define EMIF_MBOX_DOWNLOAD  4
#define DSP_ACK_LOADER      0xabcd
#define DSP_ACK_DOWNLOAD    0xd00f
#define DSP_ACK_APP         0x1234
#define CIC_FPGA_IRQ_DSP    13

/*
 * Messages.  The mailbox word is class << 30 | channel << 16 | length.
 * Class 1 are the link's internal messages: channel 1 administration,
 * 2 and 3 text the DSP prints or logs.  A message starts with a 16-byte
 * header {id, type, ...}; an administration message continues with a
 * command and its arguments.  Command 2 exchanges the protocol version
 * (major, minor, patch); the driver wants major 3.
 */
#define DSP_MBOX_INTERNAL   0x40000000
#define DSP_CH_ADMIN        1
#define DSP_ADMIN_VERSION   2
#define DSP_VERSION_MAJOR   3
/*
 * Command 3 announces up to four channels: a count, then {number, type,
 * priority} each.  Type 0x80000000 is a command channel, for which the
 * driver creates /dev/dspipc/dra300.0/command_<number>i and ...o.  The
 * application opens command channels 0x11 and 0x1e.
 */
#define DSP_ADMIN_ADDCHANNEL    3
#define DSP_CHTYPE_COMMAND      0x80000000
/*
 * Class 2 are messages on a command channel: the 16-byte header {0, id,
 * 0, 0} and the client's data.
 *
 * Channel 0x1e is the application's DSP heartbeat: it sends the 32-bit
 * value 1 ("version info") and wants the same back, then a one-byte
 * "alive" message at least once a second.
 * Channel 0x11 carries the internal amplifier's function-block messages
 * (volume, tone and fader tables ...); they are accepted and not answered.
 */
#define DSP_MBOX_COMMAND        0x80000000
#define DSP_CH_AMPLIFIER        0x11
#define DSP_CH_HEARTBEAT        0x1e
#define DSP_ALIVE_PERIOD_MS     500
#define DSP_CH_PRIORITY         2       /* 0..4 */

static void dsp_update_irq(CICFpgaState *s);

/* Hand the next queued message to the host if it is ready for one. */
static void dsp_out_next(void *opaque)
{
    CICFpgaState *s = opaque;
    uint32_t *m;

    if (s->dsp_out_busy || !s->dsp_q_count || (s->dsp_int & EMIF_INT_MRX)) {
        return;
    }
    m = s->dsp_q[s->dsp_q_head];
    s->dsp_q_head = (s->dsp_q_head + 1) % DSP_Q_LEN;
    s->dsp_q_count--;
    memcpy(s->dsp_out, m + 1, sizeof(s->dsp_out));
    s->dsp_mrx = m[0];
    s->dsp_out_busy = true;
    s->dsp_int |= EMIF_INT_MRX;
    if ((m[0] & 0xffff) != 17) {        /* not the alive message */
        fprintf(stderr, "[DSP] message to host 0x%08x:", m[0]);
        for (unsigned i = 0; i < MIN(((m[0] & 0xffff) + 3) / 4, 24); i++) {
            fprintf(stderr, " %08x", m[1 + i]);
        }
        fprintf(stderr, "\n");
    }
    dsp_update_irq(s);
}

static void dsp_send_raw(CICFpgaState *s, uint32_t mbox, const void *data,
                         unsigned len)
{
    uint32_t *m;

    if (s->dsp_q_count == DSP_Q_LEN || len > DSP_MSG_WORDS * 4) {
        fprintf(stderr, "[DSP] message to host dropped\n");
        return;
    }
    m = s->dsp_q[(s->dsp_q_head + s->dsp_q_count++) % DSP_Q_LEN];
    memset(m, 0, sizeof(s->dsp_q[0]));
    m[0] = mbox | len;
    memcpy(m + 1, data, len);
    timer_mod(&s->dsp_out_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 2);
}

static void dsp_send(CICFpgaState *s, unsigned chan, const uint32_t *words,
                     unsigned nwords)
{
    dsp_send_raw(s, DSP_MBOX_INTERNAL | chan << 16, words, nwords * 4);
}

/* A message on a command channel, as the DSP firmware would send it. */
static void dsp_send_command(CICFpgaState *s, unsigned chan,
                             const uint8_t *data, unsigned len)
{
    uint8_t buf[16 + 256] = { 0 };

    assert(len <= 256);
    stl_le_p(buf + 4, ++s->dsp_msg_id);
    memcpy(buf + 16, data, len);
    dsp_send_raw(s, DSP_MBOX_COMMAND | chan << 16, buf, 16 + len);
}

static void dsp_alive(void *opaque)
{
    CICFpgaState *s = opaque;
    static const uint8_t alive[1] = { 1 };

    if (s->dsp_q_count < 2) {
        dsp_send_command(s, DSP_CH_HEARTBEAT, alive, sizeof(alive));
    }
    timer_mod(&s->dsp_alive_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + DSP_ALIVE_PERIOD_MS);
}

/* A complete message from the host is in the shared memory. */
static void dsp_host_message(CICFpgaState *s)
{
    const uint32_t *w = &s->regs[(FPGA_EMIF_BASE + EMIF_DPRAM) >> 2];
    unsigned chan = (s->dsp_mtx >> 16) & 0x3fff;
    unsigned nwords = (s->dsp_mtx & 0xffff) / 4;

    if ((s->dsp_mtx & 0xc0000000) == DSP_MBOX_COMMAND) {
        if (chan == DSP_CH_HEARTBEAT && nwords == 5) {
            /* version info: echo it, then start the alive messages */
            dsp_send_command(s, chan, (const uint8_t *)&w[4], 4);
            timer_mod(&s->dsp_alive_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                      DSP_ALIVE_PERIOD_MS);
        }
        return;
    }
    if ((s->dsp_mtx & 0xc0000000) != DSP_MBOX_INTERNAL) {
        return;
    }
    if (chan == DSP_CH_ADMIN && nwords >= 5 && w[4] == DSP_ADMIN_VERSION) {
        uint32_t r[8] = { w[0], w[1], 0, 0,
                          DSP_ADMIN_VERSION, DSP_VERSION_MAJOR, 0, 0 };
        uint32_t ch[12] = { w[0] + 1, w[1], 0, 0,
                            DSP_ADMIN_ADDCHANNEL, 2,
                            0x11, DSP_CHTYPE_COMMAND, DSP_CH_PRIORITY,
                            0x1e, DSP_CHTYPE_COMMAND, DSP_CH_PRIORITY };

        dsp_send(s, DSP_CH_ADMIN, r, ARRAY_SIZE(r));
        dsp_send(s, DSP_CH_ADMIN, ch, ARRAY_SIZE(ch));
    }
}

static void dsp_update_irq(CICFpgaState *s)
{
    cic_fpga_irq_in(s, CIC_FPGA_IRQ_DSP,
                    (s->dsp_ctrl & EMIF_CTRL_IEN) &&
                    (s->dsp_int & s->dsp_ien & ~s->dsp_imask));
}

static void dsp_event(CICFpgaState *s, uint32_t ints, uint32_t crx)
{
    s->dsp_todo |= ints;
    if (ints & EMIF_INT_CRX) {
        s->dsp_todo_crx = crx;
    }
    timer_mod(&s->dsp_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 500);
}

static void dsp_timer_cb(void *opaque)
{
    CICFpgaState *s = opaque;

    if (s->dsp_todo & EMIF_INT_CRX) {
        s->dsp_crx = s->dsp_todo_crx;
        s->dsp_crx_count++;
        fprintf(stderr, "[DSP] control value 0x%04x to host\n", s->dsp_crx);
    }
    if ((s->dsp_todo & EMIF_INT_MTX) && (s->dsp_mtx >> 16) > 4) {
        /* a message, not a firmware download block: show it */
        unsigned len = MIN(s->dsp_mtx & 0xffff, 256);
        const uint8_t *d = (const uint8_t *)
                           &s->regs[(FPGA_EMIF_BASE + EMIF_DPRAM) >> 2];

        fprintf(stderr, "[DSP] host message 0x%08x:", s->dsp_mtx);
        for (unsigned i = 0; i < len; i++) {
            fprintf(stderr, "%s%02x", i % 4 ? "" : " ", d[i]);
        }
        fprintf(stderr, "\n");
        dsp_host_message(s);
    }
    s->dsp_int |= s->dsp_todo;
    s->dsp_todo = 0;
    dsp_update_irq(s);
}

static bool dsp_read(CICFpgaState *s, uint32_t reg, uint32_t *val)
{
    switch (reg) {
    case EMIF_CTRL:         *val = s->dsp_ctrl; break;
    case EMIF_INT_STAT:     *val = s->dsp_int; break;
    case EMIF_INT_PEND:     *val = s->dsp_int & s->dsp_ien & ~s->dsp_imask;
                            break;
    case EMIF_INT_ENA:      *val = s->dsp_ien; break;
    case EMIF_INT_MASK:     *val = s->dsp_imask; break;
    case EMIF_MAILBOX:
        *val = s->dsp_mrx;
        if (s->dsp_out_busy) {
            /* fetched; leave the host time to copy the data out */
            s->dsp_out_busy = false;
            timer_mod(&s->dsp_out_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 2);
        }
        break;
    case EMIF_CONTROL:      *val = s->dsp_crx; break;
    case EMIF_CRX_COUNT:    *val = s->dsp_crx_count; break;
    default:
        return false;
    }
    return true;
}

static bool dsp_write(CICFpgaState *s, uint32_t reg, uint32_t val)
{
    uint32_t rise;

    switch (reg) {
    case EMIF_CTRL:
        rise = val & ~s->dsp_ctrl;
        s->dsp_ctrl = val;
        if (rise & EMIF_CTRL_RUN) {
            dsp_event(s, EMIF_INT_CRX, DSP_ACK_LOADER);
        }
        if (rise & EMIF_CTRL_START) {
            dsp_event(s, EMIF_INT_CRX, DSP_ACK_APP);
        }
        break;
    case EMIF_INT_STAT:
    case EMIF_INT_PEND:
        s->dsp_int &= ~val;
        break;
    case EMIF_INT_ENA:      s->dsp_ien = val; break;
    case EMIF_INT_MASK:     s->dsp_imask = val; break;
    case EMIF_MAILBOX:
        s->dsp_mtx = val;
        if ((val >> 16) <= 4) {
            static unsigned n;
            if (n++ < 8 || (val >> 16) != 3) {
                fprintf(stderr, "[DSP] download block: type %u length %u\n",
                        val >> 16, val & 0xffff);
            }
        }
        if ((val >> 16) == EMIF_MBOX_DOWNLOAD) {
            dsp_event(s, EMIF_INT_MTX | EMIF_INT_CRX, DSP_ACK_DOWNLOAD);
        } else {
            dsp_event(s, EMIF_INT_MTX, 0);
        }
        return true;
    case EMIF_CONTROL:
        s->dsp_ctx = val;
        fprintf(stderr, "[DSP] control value 0x%04x from host\n", val);
        return true;
    default:
        return false;
    }
    dsp_update_irq(s);
    return true;
}

/*
 * MLB core at 0x080000 (dev-mlb): the link to the MOST network controller.
 * It is a set of "modules", each a one-way message pipe with a 32-byte
 * register block from 0x080020:
 *
 *   +0x00  data FIFO, 32-bit words
 *   +0x04  tag: bit 18 first chunk of a message, bit 17 chunk valid,
 *          bit 16 last chunk, bit 19 error, low 16 bits words in the chunk.
 *          Read on a receiver for the chunk waiting in the FIFO, written
 *          on a transmitter after its data.
 *   +0x08  channel
 *   +0x0c  configuration: type << 24 | buffers << 16 | FIFO words.  Type
 *          bits: 0 control / 1 asynchronous / 2 synchronous receiver,
 *          4..6 the same as transmitters.  Zero ends the module list.
 *   +0x18  interrupt source, bit 0: chunk received / chunk sent; write 1
 *          to clear
 *   +0x1c  interrupt enable
 *
 * The driver creates /dev/mlb/mod<n> per module; the application opens
 * mod2 and mod3.  The order and sizes here are assumptions.
 */
#define FPGA_MLB_BASE       0x080000
#define MLB_MOD_BASE        0x20
#define MLB_MOD_SIZE        0x20
#define MLB_MOD_DATA        0x00
#define MLB_MOD_TAG         0x04
#define MLB_MOD_CHANNEL     0x08
#define MLB_MOD_CONFIG      0x0c
#define MLB_MOD_INT_SOURCE  0x18
#define MLB_MOD_INT_ENABLE  0x1c
#define MLB_TAG_END         0x00010000
#define MLB_TYPE_CTRL_RX    0x01
#define MLB_TYPE_ASYNC_RX   0x02
#define MLB_TYPE_CTRL_TX    0x10
#define MLB_TYPE_ASYNC_TX   0x20
#define CIC_FPGA_IRQ_MLB    8

static const uint8_t mlb_types[MLB_NUM_MODULES] = {
    MLB_TYPE_ASYNC_RX, MLB_TYPE_ASYNC_TX, MLB_TYPE_CTRL_RX, MLB_TYPE_CTRL_TX,
};

static void mlb_update_irq(CICFpgaState *s)
{
    int level = 0;

    for (int i = 0; i < MLB_NUM_MODULES; i++) {
        level |= s->mlb[i].int_source & s->mlb[i].int_enable & 1;
    }
    cic_fpga_irq_in(s, CIC_FPGA_IRQ_MLB, level);
}

static bool mlb_read(CICFpgaState *s, uint32_t off, uint32_t *val)
{
    unsigned n = (off - MLB_MOD_BASE) / MLB_MOD_SIZE;

    if (off < MLB_MOD_BASE) {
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
        break;
    case MLB_MOD_TAG:           *val = s->mlb[n].rx_tag; break;
    case MLB_MOD_CHANNEL:       *val = s->mlb[n].chan; break;
    case MLB_MOD_CONFIG:
        *val = mlb_types[n] << 24 | 4 << 16 | MLB_FIFO_WORDS;
        break;
    case MLB_MOD_INT_SOURCE:    *val = s->mlb[n].int_source; break;
    case MLB_MOD_INT_ENABLE:    *val = s->mlb[n].int_enable; break;
    default:                    *val = 0; break;
    }
    return true;
}

static bool mlb_write(CICFpgaState *s, uint32_t off, uint32_t val)
{
    unsigned n = (off - MLB_MOD_BASE) / MLB_MOD_SIZE;

    if (off < MLB_MOD_BASE || n >= MLB_NUM_MODULES) {
        return false;
    }
    switch (off & (MLB_MOD_SIZE - 1)) {
    case MLB_MOD_DATA:
        if (s->mlb[n].tx_len < MLB_FIFO_WORDS) {
            s->mlb[n].tx[s->mlb[n].tx_len++] = val;
        }
        return true;
    case MLB_MOD_TAG:
        fprintf(stderr, "[MLB] mod%u tx tag 0x%08x:", n, val);
        for (unsigned i = 0; i < MIN(s->mlb[n].tx_len, 24); i++) {
            fprintf(stderr, " %08x", s->mlb[n].tx[i]);
        }
        fprintf(stderr, "\n");
        s->mlb[n].tx_len = 0;
        s->mlb[n].int_source |= 1;      /* sent */
        break;
    case MLB_MOD_CHANNEL:       s->mlb[n].chan = val; break;
    case MLB_MOD_INT_SOURCE:    s->mlb[n].int_source &= ~val; break;
    case MLB_MOD_INT_ENABLE:    s->mlb[n].int_enable = val; break;
    default:
        return false;
    }
    mlb_update_irq(s);
    return false;       /* also log and store */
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
    if (addr >= FPGA_EMIF_BASE + EMIF_DPRAM && addr < FPGA_EMIF_BASE + 0x10000) {
        return;     /* DSP shared memory */
    }
    if (addr >= FPGA_EMIF_BASE + EMIF_CTRL &&
        addr <= FPGA_EMIF_BASE + EMIF_CRX_COUNT) {
        return;     /* DSP link registers: see the [DSP] lines */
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
    } else if (cic_fpga_id_read(addr & ~3, val) >= 0) {
        val = cic_fpga_id_read(addr & ~3, val);
    } else if ((addr & ~0xff) == FPGA_EMIF_BASE &&
               dsp_read(s, addr & 0xfc, &val)) {
        /* val set */
    } else if ((addr & ~0xfff) == FPGA_MLB_BASE && size == 4 &&
               mlb_read(s, addr - FPGA_MLB_BASE, &val)) {
        /* val set */
    } else if (addr >= FPGA_EMIF_BASE + EMIF_DPRAM &&
               addr < FPGA_EMIF_BASE + EMIF_DPRAM + sizeof(s->dsp_out)) {
        /* the host reads what the DSP wrote, not its own data */
        val = s->dsp_out[(addr - FPGA_EMIF_BASE - EMIF_DPRAM) >> 2];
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
    if ((addr & ~0xff) == FPGA_EMIF_BASE && size == 4 &&
        dsp_write(s, addr & 0xfc, val)) {
        cic_fpga_log("W", addr, size, val);
        return;
    }
    if ((addr & ~0xfff) == FPGA_MLB_BASE && size == 4 &&
        mlb_write(s, addr - FPGA_MLB_BASE, val)) {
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
    timer_init_ms(&s->most_timer, QEMU_CLOCK_VIRTUAL, ipc_ioc_most_neton, s);
    timer_init_ms(&s->veh_timer, QEMU_CLOCK_VIRTUAL, veh_status, s);
    {
        /* status data, hex bytes: CIC_VEH_CLAMP, CIC_VEH_TERMINAL */
        const char *e[2] = { getenv("CIC_VEH_CLAMP"),
                             getenv("CIC_VEH_TERMINAL") };
        uint8_t *d[2] = { s->veh_clamp, s->veh_terminal };
        unsigned *n[2] = { &s->veh_clamp_len, &s->veh_terminal_len };

        for (int i = 0; i < 2; i++) {
            unsigned v;
            int used;
            /*
             * ClampStatus: 16-bit value, then terminal R and terminal 15
             * on; TerminalStatus: four bytes
             */
            const char *p = e[i] ? e[i] : i ? "00000000" : "0000010100000000";

            *n[i] = 0;
            while (*n[i] < 24 && sscanf(p, "%2x%n", &v, &used) == 1) {
                d[i][(*n[i])++] = v;
                p += used;
            }
        }
    }
    /*
     * The stand-in reports the network as on with two nodes: the CIC and
     * an invented vehicle gateway (see most_node_fblocks).
     * CIC_MOST_MPR=<nodes> changes the count, 0 keeps the network off.
     */
    s->most_mpr = getenv("CIC_MOST_MPR") ? atoi(getenv("CIC_MOST_MPR")) : 2;
    s->veh_pos = 1;
    s->veh_addr = MOST_NODE_VEHICLE;
    {
        Chardev *chr = qemu_chr_find("cic-most");

        if (chr && qemu_chr_fe_init(&s->ring, chr, errp)) {
            s->ring_attached = true;
            qemu_chr_fe_set_handlers(&s->ring, ring_can_receive, ring_receive,
                                     ring_event, NULL, s, NULL, true);
        }
    }
    qemu_input_handler_activate(
        qemu_input_handler_register(DEVICE(dev), &ctl_input_handler));
    s->most_sbc = getenv("CIC_MOST_SBC") ?
                  strtoul(getenv("CIC_MOST_SBC"), NULL, 0) : 0x0c;
    timer_init_us(&s->dsp_timer, QEMU_CLOCK_VIRTUAL, dsp_timer_cb, s);
    timer_init_ms(&s->dsp_out_timer, QEMU_CLOCK_VIRTUAL, dsp_out_next, s);
    timer_init_ms(&s->dsp_alive_timer, QEMU_CLOCK_VIRTUAL, dsp_alive, s);
    timer_init_ms(&s->ioc_status_timer, QEMU_CLOCK_VIRTUAL,
                  ipc_ioc_status_tick, s);
    s->ioc_status_period_ms = getenv("CIC_IOC_PERIOD_MS") ?
                              atoi(getenv("CIC_IOC_PERIOD_MS")) : 250;
    /* The capture has no EEPROM image: erased unless CIC_EEPROM names one */
    s->ioc_eeprom = g_malloc(IOC_E2P_SIZE);
    ioc_eeprom_load(s);
    {
        /* Bring-up knobs until the right values are known */
        const char *e;

        /* 13: woken by CAN (16, a disc being inserted, leads to standby) */
        s->ioc_wakeup_reason = (e = getenv("CIC_IOC_WUR")) ? atoi(e) : 13;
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
    for (int i = 0; i < ARRAY_SIZE(cic_fpga_audio_play); i++) {
        /* 8 KiB playback FIFO */
        s->regs[(cic_fpga_audio_play[i] + FPGA_AUDIO_PLAY_SIZE) >> 2] = 0x80;
    }
    /* 4 KiB capture buffer */
    s->regs[(FPGA_AUDIO_CAP_BASE + FPGA_AUDIO_CAP_FEATURE) >> 2] = 0x000b;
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
