/*
 * Micrel KSZ8841-PMQL: PCI Ethernet controller with one 10/100 PHY
 *
 * Register layout as in the public Micrel data sheet and the Linux
 * ksz884x driver:
 *
 *   0x000 MDTXC  transmit control        0x004 MDRXC  receive control
 *   0x008 MDTSC  transmit start demand   0x00c MDRSC  receive start demand
 *   0x010 TDLB   transmit descriptors    0x014 RDLB   receive descriptors
 *   0x020 MTR    multicast hash table (8 bytes)
 *   0x028 INTEN  interrupt enable        0x02c INTST  status, write 1 clears
 *   0x200 MARL   station address, last byte first
 *   0x216 GCR    bit 0 software reset
 *   0x400 SIDER  chip ID 0x881x, bit 0 start
 *   0x4d0 ...    PHY registers (control, status, IDs, advertisement, partner)
 *   0x514 P1SR   port status: link, speed, duplex
 *
 * A descriptor is four little-endian words: status (bit 31 = owned by the
 * chip), buffer control (size in bits 10:0, ring end, segment flags),
 * buffer address, next descriptor.  Received frames carry the four FCS
 * bytes in their length.
 *
 * The link is always up at 100 Mbit/s full duplex.  Not modelled: the
 * multicast hash (all multicast frames pass if any multicast reception is
 * on), checksum offload, wake-up frames, the serial EEPROM.
 *
 * On boards that do not route INTA# through the PCI host bridge the
 * interrupt is also available as the device's GPIO output 0.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "net/net.h"
#include "net/eth.h"
#include "qom/object.h"

#define TYPE_KSZ8841_PCI "ksz8841-pci"
OBJECT_DECLARE_SIMPLE_TYPE(KSZ8841State, KSZ8841_PCI)

#define KSZ_REG_SIZE        0x800

#define KS_DMA_TX_CTRL      0x000
#define KS_DMA_RX_CTRL      0x004
#define KS_DMA_TX_START     0x008
#define KS_DMA_RX_START     0x00c
#define KS_DMA_TX_ADDR      0x010
#define KS_DMA_RX_ADDR      0x014
#define KS_INT_ENABLE       0x028
#define KS_INT_STATUS       0x02c
#define KS_MAC_ADDR         0x200
#define KS_MEM_INFO         0x214
#define KS_GLOBAL_CTRL      0x216
#define KS_CHIP_ID          0x400
#define KS_P1MBCR           0x4d0
#define KS_P1MBSR           0x4d2
#define KS_PHY1ILR          0x4d4
#define KS_PHY1IHR          0x4d6
#define KS_P1ANAR           0x4d8
#define KS_P1ANLPR          0x4da
#define KS_SWITCH_IER       0x4a0
#define KS_SWITCH_ISR       0x4a2
#define KS_P1SR             0x514

/*
 * Port 2 (en1) register mirror for the 2-port KSZ8842 in dual-MAC mode.
 * The MII-register group is +0x10 from port 1; the port-control group is
 * +0x20.  There is still only ONE DMA engine, interrupt and station address.
 * The two host ports are demultiplexed by MAC address, not by a tail tag:
 * the driver leaves the switch's tail-tag mode off, so TX frames carry no
 * trailing port byte (verified on the wire).  TX is routed by source MAC
 * (en0 = station address, en1 = station + 1); RX carries the ingress port
 * in the receive-descriptor status (bits [21:20]).
 */
#define KS_P2MBCR           0x4e0
#define KS_P2MBSR           0x4e2
#define KS_P2ANAR           0x4e8
#define KS_P2ANLPR          0x4ea
#define KS_P2CR1            0x520
#define KS_P2SR             0x534

#define DMA_ENABLE          0x00000001
#define DMA_RX_MULTICAST    0x00000002
#define DMA_RX_PROMISCUOUS  0x00000004
#define DMA_RX_UNICAST      0x00000010
#define DMA_RX_ALL_MULTI    0x00000020
#define DMA_RX_BROADCAST    0x00000040

#define INT_RX_STOPPED      0x02000000
#define INT_TX_STOPPED      0x04000000
#define INT_TX_EMPTY        0x10000000
#define INT_RX              0x20000000
#define INT_TX              0x40000000
#define INT_PHY             0x80000000

#define DESC_OWN            0x80000000
#define DESC_RX_FIRST       0x40000000
#define DESC_RX_LAST        0x20000000
#define DESC_RX_MULTICAST   0x01000000
#define DESC_TX_INTR        0x80000000
#define DESC_TX_FIRST       0x40000000
#define DESC_TX_LAST        0x20000000
#define DESC_END_OF_RING    0x02000000
#define DESC_SIZE_MASK      0x000007ff

#define KSZ_MAX_FRAME       2048

struct KSZ8841State {
    PCIDevice dev;

    MemoryRegion mmio;
    NICState *nic;
    NICConf conf;
    qemu_irq irq;               /* optional board interrupt line */

    uint8_t reg[KSZ_REG_SIZE];
    uint32_t tx_cur, rx_cur;    /* current descriptor addresses */
    bool rx_stopped;
    uint8_t tx_frame[KSZ_MAX_FRAME];
    unsigned tx_len;
    bool link_notified;
    QEMUTimer *tx_poll_timer;
    unsigned tx_poll_count;
    QEMUTimer *phy_link_timer;   /* delayed INT_PHY after PHY negotiation */

    /*
     * Second host port (en1) for the 2-port KSZ8842 "dual MAC" mode.  One
     * shared DMA engine and interrupt feed both ports; a frame's port is
     * selected by source MAC on TX and reported in the RX descriptor status.
     */
    bool dual;
    NICState *nic2;
    NICConf conf2;
};

/* KSZ8841_DEBUG=1 in the environment logs register writes and frames */
static int ksz_debug = -1;
#define KSZ_DPRINTF(...) do { \
        if (ksz_debug < 0) { ksz_debug = getenv("KSZ8841_DEBUG") ? 1 : 0; } \
        if (ksz_debug) { fprintf(stderr, "[KSZ] " __VA_ARGS__); } \
    } while (0)

static uint32_t ksz_r32(KSZ8841State *s, unsigned off)
{
    return ldl_le_p(s->reg + off);
}

static void ksz_update_irq(KSZ8841State *s)
{
    int level = (ksz_r32(s, KS_INT_STATUS) & ksz_r32(s, KS_INT_ENABLE)) != 0;

    if (s->irq) {
        qemu_set_irq(s->irq, level);    /* the board routes it itself */
    } else {
        pci_set_irq(&s->dev, level);
    }
}

static void ksz_raise(KSZ8841State *s, uint32_t bits)
{
    stl_le_p(s->reg + KS_INT_STATUS, ksz_r32(s, KS_INT_STATUS) | bits);
    ksz_update_irq(s);
}

static void ksz_soft_reset(KSZ8841State *s)
{
    int i;

    memset(s->reg, 0, 0x200);
    memset(s->reg + 0x210, 0, KSZ_REG_SIZE - 0x210);
    for (i = 0; i < 6; i++) {
        s->reg[KS_MAC_ADDR + i] = s->conf.macaddr.a[5 - i];
    }
    stw_le_p(s->reg + KS_MEM_INFO, 0x1010);     /* memory self tests done */
    stw_le_p(s->reg + KS_CHIP_ID, 0x8813);      /* KSZ8841, rev 1, started */
    stw_le_p(s->reg + KS_P1MBCR, 0x3100);       /* autoneg, 100 Mbit, FD */
    stw_le_p(s->reg + KS_P1MBSR, 0x7809);       /* link DOWN, autoneg busy */
    stw_le_p(s->reg + KS_PHY1ILR, 0x1430);
    stw_le_p(s->reg + KS_PHY1IHR, 0x0022);
    stw_le_p(s->reg + KS_P1ANAR, 0x05e1);
    stw_le_p(s->reg + KS_P1ANLPR, 0x45e1);
    stw_le_p(s->reg + 0x500, 0x0006);            /* port TX + RX enable */
    stw_le_p(s->reg + KS_P1SR, 0x0000);         /* link DOWN initially */
    if (s->dual) {
        stw_le_p(s->reg + KS_P2MBCR, 0x3100);
        stw_le_p(s->reg + KS_P2MBSR, 0x7809);
        stw_le_p(s->reg + KS_P2ANAR, 0x05e1);
        stw_le_p(s->reg + KS_P2ANLPR, 0x45e1);
        stw_le_p(s->reg + KS_P2CR1, 0x0006);     /* port-2 TX + RX enable */
        stw_le_p(s->reg + KS_P2SR, 0x0000);      /* link DOWN initially */
    }
    s->tx_cur = s->rx_cur = 0;
    s->rx_stopped = false;
    s->tx_len = 0;
    if (s->tx_poll_timer) {
        timer_del(s->tx_poll_timer);
    }
    if (s->phy_link_timer) {
        timer_del(s->phy_link_timer);
    }
    ksz_update_irq(s);
}

/* Address of the descriptor after the one at @cur */
static uint32_t ksz_next_desc(uint32_t cur, uint32_t base, const uint32_t *d)
{
    if (d[1] & DESC_END_OF_RING) {
        return base;
    }
    return d[3] ? d[3] & ~3u : cur + 16;
}

static bool ksz_read_desc(KSZ8841State *s, uint32_t addr, uint32_t *d)
{
    uint32_t raw[4];
    int i;

    if (!addr || pci_dma_read(&s->dev, addr, raw, sizeof(raw)) != MEMTX_OK) {
        return false;
    }
    for (i = 0; i < 4; i++) {
        d[i] = le32_to_cpu(raw[i]);
    }
    return true;
}

static void ksz_write_status(KSZ8841State *s, uint32_t addr, uint32_t status)
{
    uint32_t v = cpu_to_le32(status);

    pci_dma_write(&s->dev, addr, &v, sizeof(v));
}

/*
 * Send the assembled TX frame.  In 2-port mode the driver does NOT use the
 * switch's tail-tag mode, so the frame carries no egress-port byte; steer it
 * to the matching host port by its source MAC instead (en0 = the station
 * address, en1 = the station address with its low byte incremented).
 */
static void ksz_tx_emit(KSZ8841State *s)
{
    NetClientState *q = qemu_get_queue(s->nic);

    if (s->dual && s->nic2 && s->tx_len >= 12) {
        const uint8_t *src = s->tx_frame + 6;
        bool is_en0 = true;
        int i;

        for (i = 0; i < 6; i++) {
            if (src[i] != s->reg[KS_MAC_ADDR + 5 - i]) {
                is_en0 = false;
                break;
            }
        }
        if (!is_en0) {
            q = qemu_get_queue(s->nic2);
        }
        KSZ_DPRINTF("tx_emit len=%u src=%02x:%02x:%02x:%02x:%02x:%02x -> %s\n",
                    s->tx_len, src[0], src[1], src[2], src[3], src[4], src[5],
                    is_en0 ? "en0" : "en1");
    }
    qemu_send_packet(q, s->tx_frame, s->tx_len);
}

static void ksz_transmit_inner(KSZ8841State *s, bool log)
{
    uint32_t base = ksz_r32(s, KS_DMA_TX_ADDR) & ~3u;
    uint32_t d[4];
    int limit = 4096;

    if (!(ksz_r32(s, KS_DMA_TX_CTRL) & DMA_ENABLE)) {
        return;
    }
    if (log) {
        KSZ_DPRINTF("tx start: cur %08x base %08x\n", s->tx_cur, base);
    }
    if (!log && (++s->tx_poll_count % 500) == 0 && s->tx_cur) {
        if (ksz_read_desc(s, s->tx_cur, d)) {
            KSZ_DPRINTF("tx poll #%u: desc @%08x = %08x %08x %08x %08x\n",
                        s->tx_poll_count, s->tx_cur,
                        d[0], d[1], d[2], d[3]);
        }
    }
    while (limit-- && ksz_read_desc(s, s->tx_cur, d) && (d[0] & DESC_OWN)) {
        unsigned n = d[1] & DESC_SIZE_MASK;

        KSZ_DPRINTF("tx desc %08x: %08x %08x %08x %08x\n", s->tx_cur,
                    d[0], d[1], d[2], d[3]);

        if (d[1] & DESC_TX_FIRST) {
            s->tx_len = 0;
        }
        if (s->tx_len + n <= sizeof(s->tx_frame)) {
            pci_dma_read(&s->dev, d[2], s->tx_frame + s->tx_len, n);
            s->tx_len += n;
        }
        if (d[1] & DESC_TX_LAST) {
            if (s->tx_len) {
                ksz_tx_emit(s);
            }
            s->tx_len = 0;
            ksz_raise(s, INT_TX);
        }
        ksz_write_status(s, s->tx_cur, d[0] & ~DESC_OWN);
        s->tx_cur = ksz_next_desc(s->tx_cur, base, d);
    }
}

#define TX_POLL_NS  (NANOSECONDS_PER_SECOND / 100)  /* 10 ms */
#define PHY_LINK_DELAY_NS  (200 * NANOSECONDS_PER_SECOND / 1000)  /* 200 ms */

static void ksz_transmit(KSZ8841State *s) { ksz_transmit_inner(s, true); }

static void ksz_phy_link_up(void *opaque)
{
    KSZ8841State *s = opaque;

    if (s->link_notified) {
        return;
    }
    s->link_notified = true;
    KSZ_DPRINTF("phy_link_timer: link UP, firing INT_PHY\n");
    stw_le_p(s->reg + KS_P1MBSR, 0x782d);     /* link up, autoneg done */
    stw_le_p(s->reg + KS_P1SR, 0x066f);        /* link good, 100 Mbit FD */
    if (s->dual) {
        stw_le_p(s->reg + KS_P2MBSR, 0x782d);
        stw_le_p(s->reg + KS_P2SR, 0x066f);
    }
    stw_le_p(s->reg + KS_SWITCH_ISR,
             lduw_le_p(s->reg + KS_SWITCH_ISR) | 0x8000);
    ksz_raise(s, INT_PHY);
}

static void ksz_tx_poll(void *opaque)
{
    KSZ8841State *s = opaque;

    if (ksz_r32(s, KS_DMA_TX_CTRL) & DMA_ENABLE) {
        ksz_transmit_inner(s, false);
        timer_mod(s->tx_poll_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TX_POLL_NS);
    }
}

static void ksz_tx_poll_arm(KSZ8841State *s)
{
    if (ksz_r32(s, KS_DMA_TX_CTRL) & DMA_ENABLE) {
        timer_mod(s->tx_poll_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TX_POLL_NS);
    } else {
        timer_del(s->tx_poll_timer);
    }
}

static bool ksz_can_receive(NetClientState *nc)
{
    KSZ8841State *s = qemu_get_nic_opaque(nc);
    uint32_t d[4];

    if (!(ksz_r32(s, KS_DMA_RX_CTRL) & DMA_ENABLE) || !s->rx_cur) {
        KSZ_DPRINTF("can_receive: NO (ctrl=%08x cur=%08x)\n",
                    ksz_r32(s, KS_DMA_RX_CTRL), s->rx_cur);
        return false;
    }
    /*
     * After the ring ran out we set rx_stopped and told the driver (the
     * INT_RX_STOPPED interrupt).  The driver recycles descriptors in place
     * rather than always rewriting the DMA registers, so resume as soon as
     * the descriptor at the current position is owned by the chip again,
     * without waiting for a register write.
     */
    if (s->rx_stopped) {
        if (ksz_read_desc(s, s->rx_cur, d) && (d[0] & DESC_OWN)) {
            s->rx_stopped = false;
            KSZ_DPRINTF("can_receive: resumed (desc %08x)\n", s->rx_cur);
        } else {
            KSZ_DPRINTF("can_receive: STOPPED (cur=%08x d0=%08x)\n",
                        s->rx_cur, d[0]);
            return false;
        }
    }
    return true;
}

static bool ksz_accept(KSZ8841State *s, int port, const uint8_t *buf)
{
    uint32_t ctrl = ksz_r32(s, KS_DMA_RX_CTRL);
    int i;

    if (ctrl & DMA_RX_PROMISCUOUS) {
        return true;
    }
    if (is_broadcast_ether_addr(buf)) {
        return ctrl & DMA_RX_BROADCAST;
    }
    if (is_multicast_ether_addr(buf)) {
        return ctrl & (DMA_RX_MULTICAST | DMA_RX_ALL_MULTI);
    }
    if (!(ctrl & DMA_RX_UNICAST)) {
        return false;
    }
    for (i = 0; i < 6; i++) {
        uint8_t mac = s->reg[KS_MAC_ADDR + 5 - i];

        if (port == 1 && i == 5) {
            mac++;      /* en1's MAC = en0's with the low byte incremented */
        }
        if (buf[i] != mac) {
            return false;
        }
    }
    return true;
}

static ssize_t ksz_receive_port(KSZ8841State *s, int port,
                                const uint8_t *buf, size_t size)
{
    NetClientState *q = (port == 1 && s->nic2) ? qemu_get_queue(s->nic2)
                                               : qemu_get_queue(s->nic);
    uint32_t base = ksz_r32(s, KS_DMA_RX_ADDR) & ~3u;
    uint32_t portbits = s->dual ? ((uint32_t)(port + 1) << 20) : 0;
    uint8_t frame[KSZ_MAX_FRAME];
    uint32_t d[4], first = DESC_RX_FIRST;
    size_t len, done = 0;

    KSZ_DPRINTF("rx[en%d] frame %zu bytes, ctrl %08x cur %08x stopped %d\n",
                port, size, ksz_r32(s, KS_DMA_RX_CTRL), s->rx_cur,
                s->rx_stopped);
    if (size >= 14) {
        uint16_t ethertype = (buf[12] << 8) | buf[13];

        if (ethertype == 0x0806 && size >= 42) {
            uint16_t arp_op = (buf[20] << 8) | buf[21];

            if (arp_op == 1) {
                uint8_t reply[42];
                uint8_t smac[6];

                memcpy(smac, s->conf.macaddr.a, 6);
                if (port == 1) {
                    smac[5]++;                         /* en1's MAC */
                }
                memcpy(reply, buf + 6, 6);             /* dst = sender's MAC */
                memcpy(reply + 6, smac, 6);            /* src = our MAC */
                reply[12] = 0x08; reply[13] = 0x06;       /* ARP */
                reply[14] = 0x00; reply[15] = 0x01;       /* hw = ethernet */
                reply[16] = 0x08; reply[17] = 0x00;       /* proto = IPv4 */
                reply[18] = 6; reply[19] = 4;             /* hw/proto len */
                reply[20] = 0x00; reply[21] = 0x02;       /* op = reply */
                memcpy(reply + 22, smac, 6);              /* sender MAC */
                memcpy(reply + 28, buf + 38, 4);          /* sender IP = tpa */
                memcpy(reply + 32, buf + 6, 6);           /* target MAC */
                memcpy(reply + 38, buf + 28, 4);          /* target IP = spa */
                KSZ_DPRINTF("  injecting ARP reply on en%d\n", port);
                qemu_send_packet(q, reply, 42);
            }
        }
    }
    if (!ksz_can_receive(qemu_get_queue(s->nic))) {
        return 0;
    }
    if (size < 6 || size > sizeof(frame) - 4 || !ksz_accept(s, port, buf)) {
        return size;
    }
    /* pad to the minimum frame and append room for the FCS */
    memset(frame, 0, sizeof(frame));
    memcpy(frame, buf, size);
    len = MAX(size, (size_t)60) + 4;

    while (done < len) {
        unsigned n;

        if (!ksz_read_desc(s, s->rx_cur, d) || !(d[0] & DESC_OWN)) {
            KSZ_DPRINTF("rx desc %08x not available: %08x %08x\n",
                        s->rx_cur, d[0], d[1]);
            /* out of descriptors: the driver restarts reception */
            s->rx_stopped = true;
            ksz_raise(s, INT_RX_STOPPED);
            return done ? size : 0;
        }
        n = MIN(len - done, (size_t)(d[1] & DESC_SIZE_MASK));
        pci_dma_write(&s->dev, d[2], frame + done, n);
        done += n;
        ksz_write_status(s, s->rx_cur,
                         portbits | first |
                         (done == len ? DESC_RX_LAST | len : 0) |
                         (is_multicast_ether_addr(buf) ? DESC_RX_MULTICAST
                                                       : 0));
        first = 0;
        s->rx_cur = ksz_next_desc(s->rx_cur, base, d);
        if (!n && done < len) {
            break;      /* a descriptor without a buffer */
        }
    }
    ksz_raise(s, INT_RX);
    return size;
}

static ssize_t ksz_receive(NetClientState *nc, const uint8_t *buf,
                           size_t size)
{
    KSZ8841State *s = qemu_get_nic_opaque(nc);
    int port = (s->nic2 && nc == qemu_get_queue(s->nic2)) ? 1 : 0;

    return ksz_receive_port(s, port, buf, size);
}

static uint64_t ksz_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    KSZ8841State *s = opaque;
    uint64_t val;

    if (addr + size > KSZ_REG_SIZE) {
        return 0;
    }
    switch (size) {
    case 1:  val = s->reg[addr]; break;
    case 2:  val = lduw_le_p(s->reg + addr); break;
    default: val = ldl_le_p(s->reg + addr); break;
    }
    if (addr >= 0x4a0 && addr < 0x520) {
        KSZ_DPRINTF("R%u %03x => %08x\n", size,
                    (unsigned)addr, (unsigned)val);
    }
    return val;
}

static void ksz_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    KSZ8841State *s = opaque;
    hwaddr reg = addr & ~3u;

    if (addr + size > KSZ_REG_SIZE) {
        return;
    }
    KSZ_DPRINTF("W%u %03x <= %08x\n", size, (unsigned)addr, (unsigned)val);
    if (reg == KS_INT_STATUS) {
        /* write 1 to clear */
        uint32_t clear = (uint32_t)val << ((addr & 3) * 8);

        stl_le_p(s->reg + reg, ksz_r32(s, reg) & ~clear);
        ksz_update_irq(s);
        return;
    }
    if (addr >= KS_P1MBSR && addr < KS_P1ANAR) {
        return;         /* PHY status and IDs are read-only */
    }
    if (addr >= KS_P1SR && addr < KS_P1SR + 2) {
        return;
    }
    if (s->dual && addr >= KS_P2MBSR && addr < KS_P2ANAR) {
        return;         /* port-2 PHY status and IDs are read-only */
    }
    if (s->dual && addr >= KS_P2SR && addr < KS_P2SR + 2) {
        return;
    }
    switch (size) {
    case 1:  s->reg[addr] = val; break;
    case 2:  stw_le_p(s->reg + addr, val); break;
    default: stl_le_p(s->reg + addr, val); break;
    }

    switch (reg) {
    case KS_DMA_TX_ADDR:
        s->tx_cur = ksz_r32(s, reg) & ~3u;
        break;
    case KS_DMA_RX_ADDR:
        s->rx_cur = ksz_r32(s, reg) & ~3u;
        s->rx_stopped = false;
        break;
    case KS_DMA_TX_START:
    case KS_DMA_TX_CTRL:
        ksz_transmit(s);
        ksz_tx_poll_arm(s);
        break;
    case KS_DMA_RX_START:
    case KS_DMA_RX_CTRL:
        s->rx_stopped = false;
        if (ksz_can_receive(qemu_get_queue(s->nic))) {
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        break;
    case KS_INT_ENABLE:
        ksz_update_irq(s);
        if (!s->link_notified &&
            (ksz_r32(s, KS_INT_ENABLE) & INT_PHY)) {
            KSZ_DPRINTF("arming phy_link_timer (200ms)\n");
            timer_mod(s->phy_link_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      PHY_LINK_DELAY_NS);
        }
        break;
    default:
        break;
    }
    if (addr == KS_GLOBAL_CTRL && (val & 1)) {
        ksz_soft_reset(s);
    } else if (addr == KS_P1MBCR) {
        /* restart autoneg, power-down: clear at once (emulated PHY is
           always on and always completes negotiation instantly). */
        uint16_t v = lduw_le_p(s->reg + KS_P1MBCR) & ~0x8a00;
        stw_le_p(s->reg + KS_P1MBCR, v);
        if (val & 0x0800) {
            KSZ_DPRINTF("ignoring PHY power-down (emulated PHY always on)\n");
        }
    } else if (s->dual && addr == KS_P2MBCR) {
        uint16_t v = lduw_le_p(s->reg + KS_P2MBCR) & ~0x8a00;
        stw_le_p(s->reg + KS_P2MBCR, v);
    }
}

static const MemoryRegionOps ksz_mmio_ops = {
    .read = ksz_mmio_read,
    .write = ksz_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

static NetClientInfo ksz_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = ksz_can_receive,
    .receive = ksz_receive,
};

static void ksz_realize(PCIDevice *dev, Error **errp)
{
    KSZ8841State *s = KSZ8841_PCI(dev);

    pci_set_byte(&dev->config[PCI_INTERRUPT_PIN], 1);   /* INTA# */
    memory_region_init_io(&s->mmio, OBJECT(dev), &ksz_mmio_ops, s,
                          "ksz8841", KSZ_REG_SIZE);
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);
    qdev_init_gpio_out(DEVICE(dev), &s->irq, 1);

    s->tx_poll_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ksz_tx_poll, s);
    s->phy_link_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ksz_phy_link_up, s);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&ksz_net_info, &s->conf,
                          object_get_typename(OBJECT(dev)), DEVICE(dev)->id,
                          &DEVICE(dev)->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    if (s->dual) {
        /* Advertise the 2-port part so the driver creates en1 as well. */
        pci_set_word(dev->config + PCI_DEVICE_ID, 0x8842);
        pci_set_word(dev->config + PCI_SUBSYSTEM_ID, 0x8842);
        /*
         * en1's MAC is en0's with the low byte incremented (the driver
         * derives it the same way); keep the host side consistent so RX
         * filtering and the ARP helper use the right address.
         */
        s->conf2.macaddr = s->conf.macaddr;
        s->conf2.macaddr.a[5]++;
        s->nic2 = qemu_new_nic(&ksz_net_info, &s->conf2,
                               object_get_typename(OBJECT(dev)),
                               DEVICE(dev)->id,
                               &DEVICE(dev)->mem_reentrancy_guard, s);
        qemu_format_nic_info_str(qemu_get_queue(s->nic2),
                                 s->conf2.macaddr.a);
    }

    ksz_soft_reset(s);
}

static void ksz_exit(PCIDevice *dev)
{
    KSZ8841State *s = KSZ8841_PCI(dev);

    timer_free(s->tx_poll_timer);
    timer_free(s->phy_link_timer);
    qemu_del_nic(s->nic);
    if (s->nic2) {
        qemu_del_nic(s->nic2);
    }
}

static void ksz_reset(DeviceState *dev)
{
    ksz_soft_reset(KSZ8841_PCI(dev));
}

static const Property ksz_properties[] = {
    DEFINE_NIC_PROPERTIES(KSZ8841State, conf),
    DEFINE_PROP_NETDEV("netdev2", KSZ8841State, conf2.peers),
    DEFINE_PROP_MACADDR("mac2", KSZ8841State, conf2.macaddr),
    DEFINE_PROP_BOOL("dual", KSZ8841State, dual, false),
};

static void ksz_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = ksz_realize;
    k->exit = ksz_exit;
    k->vendor_id = 0x16c6;      /* Micrel */
    k->device_id = 0x8841;
    k->revision = 0x10;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    k->subsystem_vendor_id = 0x16c6;
    k->subsystem_id = 0x8841;
    device_class_set_legacy_reset(dc, ksz_reset);
    device_class_set_props(dc, ksz_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    dc->desc = "Micrel KSZ8841 PCI Ethernet";
}

static const TypeInfo ksz_info = {
    .name = TYPE_KSZ8841_PCI,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(KSZ8841State),
    .class_init = ksz_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void ksz_register_types(void)
{
    type_register_static(&ksz_info);
}

type_init(ksz_register_types)
