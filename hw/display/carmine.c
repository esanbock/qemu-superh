/*
 * Fujitsu MB86297 "Carmine" GPU — stub for BMW CIC emulation
 *
 * Provides enough register emulation for QNX's devg-carmine.so to
 * initialise and render to the framebuffer.  The display surface is
 * served to the host via QEMU's graphic console (VNC / GTK / …).
 *
 * Register map derived from the Linux fb_carmine driver and the
 * CIC's own devg-carmine config files.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "hw/core/irq.h"
#include "ui/console.h"
#include "ui/qemu-pixman.h"
#include "qapi/error.h"
#include "qom/object.h"
#include "hw/core/resettable.h"
#include "hw/core/cpu.h"
#include "target/sh4/cpu.h"
#include "carmine_draw.h"

#define CARMINE_VENDOR_ID       0x10cf  /* Fujitsu */
#define CARMINE_DEVICE_ID       0x202b  /* MB86297 Carmine */

#define CARMINE_VRAM_SIZE       (128 * MiB)
#define CARMINE_REG_SIZE        (8 * MiB)

/* Picture size until the display timing registers are programmed */
#define CARMINE_WIDTH           800
#define CARMINE_HEIGHT          480

/*
 * PCI resources of the real chip (Linux carminefb, QNX devg-carmine):
 * BAR2 is the video memory, BAR3 the register block.  Register blocks
 * inside BAR3:
 */
#define CARMINE_MEMORY_BAR      2
#define CARMINE_CONFIG_BAR      3

#define CARMINE_GRAPH_REG       0x000000
#define CARMINE_DISP0_REG       0x100000
#define CARMINE_DISP1_REG       0x140000
#define CARMINE_WB_REG          0x180000
#define CARMINE_DCTL_REG        0x300000
#define CARMINE_CTL_REG         0x400000

#define TYPE_CARMINE "carmine"

/*
 * A video signal on one of the capture inputs: the current picture, two
 * bytes a pixel in the order Cb Y Cr Y; false while there is no signal.
 */
typedef bool (*CarmineVideoSource)(void *opaque, const uint8_t **frame,
                                   int *width, int *height);
void carmine_set_video_source(PCIDevice *dev, int input,
                              CarmineVideoSource fn, void *opaque);
OBJECT_DECLARE_SIMPLE_TYPE(CarmineState, CARMINE)

struct CarmineState {
    PCIDevice   pci;

    QemuConsole *con;
    MemoryRegion vram;
    MemoryRegion regs;

    uint32_t    *reg_store;
    /* I2C master and the video decoder behind it */
    bool        i2c_busy, i2c_read, i2c_first;
    uint8_t     i2c_bsr, i2c_bcr, i2c_dar;
    uint8_t     vdec_reg[256], vdec_sub;

    uint32_t    *shadow;        /* composed XRGB picture, width x height */
    int         width, height;
    bool        surface_set;
    CarmineDraw *draw;          /* drawing engine */

    uint32_t    bar2_preset;
    uint32_t    bar3_preset;

    qemu_irq    irq;            /* board interrupt line (INTA#) */

    /* video capture: what is wired to the two input ports */
    struct {
        CarmineVideoSource fn;
        void *opaque;
    } video_src[2];
    /* the picture capture controller 0 holds in its buffer */
    uint32_t    cap_addr;
    int         cap_w, cap_h;
    QEMUTimer   vsync_timer;
    int         fifo_need;      /* parameter words still expected */
    uint32_t    fifo_arg[2];
};

/* CTL block: interrupt status (write 1 to clear) and enable */
#define CARMINE_CTL_INT_STATUS  (CARMINE_CTL_REG + 0x00)
#define CARMINE_CTL_INT_ENABLE  (CARMINE_CTL_REG + 0x04)
#define CARMINE_INT_DL_DONE     0x800

/* Draw engine FIFO */
#define CARMINE_FIFO_STATUS     (CARMINE_GRAPH_REG + 0x28000)
#define CARMINE_FIFO_DATA       (CARMINE_GRAPH_REG + 0x28400)
#define CARMINE_CMD_RUN_DL      0x34000000  /* + VRAM offset, word count */
#define CARMINE_RENDER_REG      (CARMINE_GRAPH_REG + 0x20000)

static void carmine_update_irq(CarmineState *s)
{
    uint32_t pend = s->reg_store[CARMINE_CTL_INT_STATUS >> 2] &
                    s->reg_store[CARMINE_CTL_INT_ENABLE >> 2];
    static int last = -1;

    if (!!pend != last) {
        static int n;
        last = !!pend;
        if (++n <= 60) {
            fprintf(stderr, "[Carmine] IRQ %s (status=0x%08x enable=0x%08x)\n",
                    pend ? "raise" : "lower",
                    s->reg_store[CARMINE_CTL_INT_STATUS >> 2],
                    s->reg_store[CARMINE_CTL_INT_ENABLE >> 2]);
        }
    }
    if (s->irq) {
        qemu_set_irq(s->irq, !!pend);
    }
}

/* Display 0 vertical sync: interrupt status bit 2, 60 Hz */
#define CARMINE_INT_VSYNC0      0x004

static void carmine_vsync(void *opaque)
{
    CarmineState *s = opaque;

    s->reg_store[CARMINE_CTL_INT_STATUS >> 2] |= CARMINE_INT_VSYNC0;
    carmine_update_irq(s);
    timer_mod(&s->vsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / 60);
}

/* Run a display list held in VRAM (G_IndirectDL written to the FIFO) */
static void carmine_run_dl(CarmineState *s, uint32_t addr, uint32_t count)
{
    static int n;

    if (++n <= 5) {
        fprintf(stderr, "[Carmine] display list #%d at vram+0x%08x, %u words\n",
                n, addr, count);
    }
    if (addr < CARMINE_VRAM_SIZE &&
        (uint64_t)addr + (uint64_t)count * 4 <= CARMINE_VRAM_SIZE) {
        /* a copy: a list may draw over the memory it lives in */
        uint8_t *v = memory_region_get_ram_ptr(&s->vram);
        uint32_t *w = g_new(uint32_t, count ? count : 1);
        uint32_t i;

        for (i = 0; i < count; i++) {
            w[i] = ldl_le_p(v + addr + i * 4);
        }
        carmine_draw_list(s->draw, w, count);
        g_free(w);
    }
    {
        /* CARMINE_DL_TRACE=<file>: every list as "DL01", address, count, words */
        static FILE *tf;
        static bool tried;

        if (!tried) {
            tried = true;
            if (getenv("CARMINE_DL_TRACE")) {
                tf = fopen(getenv("CARMINE_DL_TRACE"), "wb");
            }
        }
        if (tf && addr < CARMINE_VRAM_SIZE &&
            (uint64_t)addr + (uint64_t)count * 4 <= CARMINE_VRAM_SIZE) {
            uint8_t *v = memory_region_get_ram_ptr(&s->vram);
            uint32_t hdr[3] = { 0x31304c44, addr, count };

            fwrite(hdr, 4, 3, tf);
            fwrite(v + addr, 4, count, tf);
            fflush(tf);
        }
    }
    s->reg_store[CARMINE_CTL_INT_STATUS >> 2] |= CARMINE_INT_DL_DONE;
    carmine_update_irq(s);
}

static void carmine_fifo_write(CarmineState *s, uint32_t val)
{
    if (s->fifo_need) {
        s->fifo_arg[2 - s->fifo_need] = val;
        if (--s->fifo_need == 0) {
            carmine_run_dl(s, s->fifo_arg[0], s->fifo_arg[1]);
        }
    } else if (val == CARMINE_CMD_RUN_DL) {
        s->fifo_need = 2;
    }
}

/* ------------------------------------------------------------------ */
/*  Register access                                                    */
/* ------------------------------------------------------------------ */

/*
 * I2C master at register offset 0x500000 (byte registers, as devg-carmine's
 * carmine_i2c_* routines use them):
 *
 *   +0x00 BSR  status: bit 4 no acknowledge, bit 5 arbitration lost
 *   +0x04 BCR  control: bit 4 master (start, or continue with the next
 *              byte), bit 5 repeated start, bit 0 byte done, bit 7 bus
 *              error; writing 0 sends the stop
 *   +0x08 CCR  clock
 *   +0x10 DAR  data: address or data byte to send, received byte
 *
 * The CIC has an ADV7180 video decoder on this bus at address 0x40
 * (dev-videoctrl, /etc/videoctrl-L6.cfg).  It is modelled as a register
 * file with the ident register set and no video signal locked.
 */
#define CARMINE_I2C_REG         0x500000
#define CARMINE_I2C_BSR         0x00
#define CARMINE_I2C_BCR         0x04
#define CARMINE_I2C_DAR         0x10
#define I2C_BSR_NACK            0x10
#define I2C_BCR_INT             0x01
#define I2C_BCR_MSS             0x10
#define I2C_BCR_SCC             0x20
#define ADV7180_I2C_ADDR        0x40
#define ADV7180_REG_IDENT       0x11
#define ADV7180_IDENT           0x1c

static void carmine_i2c_bcr_write(CarmineState *s, uint8_t val)
{
    bool ack = true;

    if (!(val & I2C_BCR_MSS)) {
        s->i2c_busy = false;                    /* stop */
        s->i2c_bcr = 0;
        return;
    }
    if (!s->i2c_busy || (val & I2C_BCR_SCC)) {
        /* (repeated) start: the data register holds address and R/W */
        s->i2c_busy = true;
        s->i2c_read = s->i2c_dar & 1;
        s->i2c_first = true;
        ack = (s->i2c_dar & ~1) == ADV7180_I2C_ADDR;
        fprintf(stderr, "[Carmine-I2C] start 0x%02x %s%s\n", s->i2c_dar & ~1,
                s->i2c_read ? "read" : "write", ack ? "" : " (no device)");
    } else if (s->i2c_read) {
        s->i2c_dar = s->vdec_reg[s->vdec_sub];
        fprintf(stderr, "[Carmine-I2C] read reg 0x%02x => 0x%02x\n",
                s->vdec_sub, s->i2c_dar);
        s->vdec_sub++;
    } else if (s->i2c_first) {
        s->vdec_sub = s->i2c_dar;               /* register address */
        s->i2c_first = false;
    } else {
        fprintf(stderr, "[Carmine-I2C] write reg 0x%02x <= 0x%02x\n",
                s->vdec_sub, s->i2c_dar);
        if (s->vdec_sub != ADV7180_REG_IDENT) {
            s->vdec_reg[s->vdec_sub] = s->i2c_dar;
        }
        s->vdec_sub++;
    }
    s->i2c_bsr = ack ? 0 : I2C_BSR_NACK;
    s->i2c_bcr = I2C_BCR_MSS | I2C_BCR_INT;
}

static uint64_t carmine_reg_read(void *opaque, hwaddr addr, unsigned size)
{
    CarmineState *s = opaque;
    uint32_t off = addr & (CARMINE_REG_SIZE - 1) & ~3u;
    uint32_t val = s->reg_store[off >> 2];
    static int rd_count;

    if ((off & ~0xff) == CARMINE_I2C_REG) {
        switch (off - CARMINE_I2C_REG) {
        case CARMINE_I2C_BSR:   return s->i2c_bsr;
        case CARMINE_I2C_BCR:   return s->i2c_bcr;
        case CARMINE_I2C_DAR:   return s->i2c_dar;
        }
    }

    if (off == CARMINE_GRAPH_REG + 0x28000) {
        /*
         * Draw engine FIFO status as devg-carmine uses it: bits 21:15 are
         * the free entries (it waits for more than 37), bit 14 is "busy".
         */
        val = 0x7f << 15;
    }

    if (++rd_count <= 3000) {
        fprintf(stderr, "[Carmine] R%u 0x%06x => 0x%08x\n", size,
                (uint32_t)addr, val >> ((addr & 3) * 8));
    }
    if (current_cpu) {
        /* one line per distinct (register, caller) to locate polling loops */
        static uint32_t seen[64][2];
        static int nseen;
        CPUSH4State *env = cpu_env(current_cpu);
        int i;
        for (i = 0; i < nseen; i++) {
            if (seen[i][0] == addr && seen[i][1] == env->pr) {
                break;
            }
        }
        if (i == nseen && nseen < 64) {
            seen[nseen][0] = addr;
            seen[nseen++][1] = env->pr;
            fprintf(stderr, "[Carmine] R-site reg=0x%06x pr=%08x r0=%08x "
                    "r1=%08x r2=%08x r3=%08x r4=%08x r5=%08x r8=%08x\n",
                    (uint32_t)addr, (uint32_t)env->pr, (uint32_t)env->gregs[0],
                    (uint32_t)env->gregs[1], (uint32_t)env->gregs[2],
                    (uint32_t)env->gregs[3], (uint32_t)env->gregs[4],
                    (uint32_t)env->gregs[5], (uint32_t)env->gregs[8]);
        }
    }
    return val >> ((addr & 3) * 8);
}

static void carmine_reg_write(void *opaque, hwaddr addr,
                              uint64_t val, unsigned size)
{
    CarmineState *s = opaque;
    uint32_t off = addr & (CARMINE_REG_SIZE - 1) & ~3u;
    uint32_t shift = (addr & 3) * 8;
    uint32_t mask = (size >= 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;
    static int wr_count;

    if (++wr_count <= 6000) {
        fprintf(stderr, "[Carmine] W%u 0x%06x <= 0x%08x\n", size,
                (uint32_t)addr, (uint32_t)val);
    }
    /* CARMINE_REG_TRACE=<file>: every graphics/display register write as
     * "off val size" (hex). Excludes CTL/DCTL/I2C status polls (off >= 0x200000).
     * Drawing is normally driven through the FIFO + VRAM display lists, so MMIO
     * writes to the render/display registers are sparse -- a register-programmed
     * blit (set src/dst/size/format, then a start/command register) stands out. */
    if (off < 0x200000) {
        static FILE *rf;
        static bool rtried;

        if (!rtried) {
            rtried = true;
            if (getenv("CARMINE_REG_TRACE")) {
                rf = fopen(getenv("CARMINE_REG_TRACE"), "w");
            }
        }
        if (rf) {
            fprintf(rf, "%06x %08x %u\n", off, (uint32_t)val, size);
            fflush(rf);
        }
    }
    if (off == CARMINE_I2C_REG + CARMINE_I2C_DAR) {
        s->i2c_dar = val;
        return;
    } else if (off == CARMINE_I2C_REG + CARMINE_I2C_BCR) {
        carmine_i2c_bcr_write(s, val);
        return;
    }
    if (off == CARMINE_CTL_INT_STATUS) {
        s->reg_store[off >> 2] &= ~(((uint32_t)val << shift) & mask);
        carmine_update_irq(s);
        return;
    }
    s->reg_store[off >> 2] = (s->reg_store[off >> 2] & ~mask) |
                             (((uint32_t)val << shift) & mask);
    if (off == CARMINE_CTL_INT_ENABLE) {
        carmine_update_irq(s);
    } else if (off == CARMINE_FIFO_DATA && size == 4) {
        carmine_fifo_write(s, val);
    } else if (off >= CARMINE_RENDER_REG && off < CARMINE_RENDER_REG + 0x1000) {
        /* rendering engine registers, the ones SetRegister also writes */
        carmine_draw_set_reg(s->draw, (off - CARMINE_RENDER_REG) >> 2,
                             s->reg_store[off >> 2]);
    }

    if (off == CARMINE_DCTL_REG + 0x0c) {
        /* RSV0_STATES: the DDR init command completes at once */
        s->reg_store[off >> 2] &= ~0xfu;
    }
}

static const MemoryRegionOps carmine_reg_ops = {
    .read  = carmine_reg_read,
    .write = carmine_reg_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ------------------------------------------------------------------ */
/*  Display update — compose the enabled layers of display 0           */
/* ------------------------------------------------------------------ */

/*
 * Display 0 layer registers (offsets from CARMINE_DISP0_REG), following
 * the Fujitsu MB8629x layout the Linux carminefb driver also uses:
 *   mode   bit 31 direct colour, bits 23:16 stride in 64-byte units,
 *          bits 11:0 height - 1
 *   da     display start address in VRAM
 *   em     extended mode: bits 31:30 colour (1: 24 bit, 2: 16 bit RGBA,
 *          3: 32 bit RGBA, 0: as the mode register says), bit 0 window mode;
 *          em + 4 window position (y << 16 | x), em + 8 size
 *          ((h - 1) << 16 | w)
 * DCM1 (0x100): bit 31 display enable, bit 16 + n layer n enable.
 * 0x180: stacking order, one nibble per layer, lowest nibble on top.
 */
#define CARMINE_DISP_DCM1       0x100
#define CARMINE_DISP_ORDER      0x180

typedef struct {
    uint16_t mode, da, em;
} CarmineLayerRegs;

static const CarmineLayerRegs carmine_layer_regs[8] = {
    { 0x0020, 0x0028, 0x0110 }, { 0x0030, 0x0038, 0x0120 },
    { 0x0040, 0x0048, 0x0130 }, { 0x0058, 0x0060, 0x0140 },
    { 0x0070, 0x0078, 0x0150 }, { 0x0088, 0x0090, 0x0160 },
    { 0x1900, 0x1908, 0x1918 }, { 0x1940, 0x1948, 0x1958 },
};

static uint32_t carmine_disp0(CarmineState *s, uint32_t off)
{
    return s->reg_store[(CARMINE_DISP0_REG + off) >> 2];
}

/*
 * Video capture (MB86297 manual, chapter 8), as far as devg-carmine uses
 * it.  A capture controller takes the picture from one of two input
 * ports, reduces it and writes it to a buffer in video memory; layer L1
 * in capture mode shows that buffer, enlarged if asked for.
 *
 *   VCCC (write-back block + 0x1ff8)  bit 12 + n: controller n takes the
 *        shared RGB/656 port instead of the 656-only one
 *   capture block n (0x200000, 0x280000):
 *     0x00 VCM   bit 31 enable, bit 30 RGB input, bits 25:24 = 3 capture
 *     0x04 CSC   reduction, input/output in 5.11 fixed point: vertical in
 *                the high half, horizontal in the low half
 *     0x10 CBM   bits 23:16 buffer stride in 64-byte units, bit 29 write
 *                RGB instead of YCbCr, bit 14 with 24 bits (not modelled),
 *                bit 13 RGBA order, bit 0x8000000 the blend bit to write
 *     0x14 CBOA  buffer start, 0x18 CBLA its last raster
 *     0x1c/0x20  the part of the reduced picture to write: start and end,
 *                y << 16 | x
 *     0x48/0x4c  enlargement in L1: source and displayed size,
 *                (width / 2) << 16 | height
 *   L1 mode (display block + 0x30): bit 29 capture mode, bit 30 YCbCr;
 *   L1 extended mode (0x120) bits 25:24 = 2: enlarge.
 *
 * The model captures whole pictures, one per display update, always to
 * the start of the buffer (the chip cycles through the buffer and shows
 * the newest complete one), and ignores interlace.
 */
#define CARMINE_CAP0_REG        0x200000
#define CARMINE_VCCC            (CARMINE_WB_REG + 0x1ff8)
#define CAP_VCM                 0x00
#define CAP_CSC                 0x04
#define CAP_CBM                 0x10
#define CAP_CBOA                0x14
#define CAP_CISTR               0x1c
#define CAP_CIEND               0x20
#define CAP_CMSS                0x48
#define CAP_CMDS                0x4c
#define VCM_VIE                 0x80000000u
#define VCM_VIS                 0x40000000u
#define VCM_CM                  0x03000000u
#define CBM_CRGB                0x20000000u
#define CBM_BLEN                0x08000000u
#define CBM_RGBA                0x00002000u
#define L1M_CS                  0x20000000u
#define L1M_YC                  0x40000000u
#define L1EM_VMAG               0x03000000u
#define L1EM_VMAG_ON            0x02000000u

void carmine_set_video_source(PCIDevice *dev, int input,
                              CarmineVideoSource fn, void *opaque)
{
    CarmineState *s = CARMINE(dev);

    s->video_src[input & 1].fn = fn;
    s->video_src[input & 1].opaque = opaque;
}

static uint32_t carmine_ycc_to_rgb(int y, int cb, int cr)
{
    int c = (y - 16) * 298, d = cb - 128, e = cr - 128;
    int r = (c + 409 * e + 128) >> 8;
    int g = (c - 100 * d - 208 * e + 128) >> 8;
    int b = (c + 516 * d + 128) >> 8;

    r = r < 0 ? 0 : r > 255 ? 255 : r;
    g = g < 0 ? 0 : g > 255 ? 255 : g;
    b = b < 0 ? 0 : b > 255 ? 255 : b;
    return r << 16 | g << 8 | b;
}

/* Capture controller 0: one picture from its input into its buffer. */
static void carmine_capture(CarmineState *s)
{
    const uint32_t *cap = &s->reg_store[CARMINE_CAP0_REG >> 2];
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);
    uint32_t vcm = cap[CAP_VCM >> 2], cbm = cap[CAP_CBM >> 2];
    uint32_t hs = cap[CAP_CSC >> 2] & 0xffff, vs = cap[CAP_CSC >> 2] >> 16;
    uint32_t start = cap[CAP_CISTR >> 2], end = cap[CAP_CIEND >> 2];
    uint32_t base = cap[CAP_CBOA >> 2];
    uint32_t stride = ((cbm >> 16) & 0xff) * 64;
    int input = (s->reg_store[CARMINE_VCCC >> 2] >> 12) & 1;
    int x0 = start & 0xfff, y0 = (start >> 16) & 0xfff;
    int x1 = end & 0xfff, y1 = (end >> 16) & 0xfff;
    const uint8_t *frame;
    int fw, fh, rw, rh;

    if (!(vcm & VCM_VIE) || (vcm & VCM_CM) != VCM_CM || !stride) {
        return;
    }
    s->cap_addr = base;
    if ((vcm & VCM_VIS) || !s->video_src[input].fn ||
        !s->video_src[input].fn(s->video_src[input].opaque, &frame, &fw,
                                &fh)) {
        return;         /* no signal: the buffer keeps what it has */
    }
    hs = MAX(hs, 0x800);
    vs = MAX(vs, 0x800);
    rw = (uint64_t)fw * 2048 / hs;
    rh = (uint64_t)fh * 2048 / vs;
    x0 &= ~1;
    x1 = MIN(x1 | 1, rw - 1);
    y1 = MIN(y1, rh - 1);
    if (x1 <= x0 || y1 < y0 || (x1 - x0 + 1) * 2 > stride) {
        return;
    }
    s->cap_w = x1 - x0 + 1;
    s->cap_h = y1 - y0 + 1;
    if ((uint64_t)base + (uint64_t)s->cap_h * stride > CARMINE_VRAM_SIZE) {
        return;
    }
    for (int y = y0; y <= y1; y++) {
        const uint8_t *row = frame + (size_t)((uint64_t)y * vs / 2048) *
                             fw * 2;
        uint8_t *dst = vram + base + (size_t)(y - y0) * stride;

        for (int x = x0; x < x1; x += 2, dst += 4) {
            int sa = (uint64_t)x * hs / 2048;
            int sb = (uint64_t)(x + 1) * hs / 2048;
            int ya = row[sa * 2 + 1], yb = row[sb * 2 + 1];
            int cb = row[(sa & ~1) * 2], cr = row[(sa & ~1) * 2 + 2];

            if (!(cbm & CBM_CRGB)) {
                dst[0] = cb;
                dst[1] = ya;
                dst[2] = cr;
                dst[3] = yb;
                continue;
            }
            for (int i = 0; i < 2; i++) {
                uint32_t p = carmine_ycc_to_rgb(i ? yb : ya, cb, cr);
                uint32_t r = (p >> 19) & 0x1f, g = (p >> 11) & 0x1f;
                uint32_t b = (p >> 3) & 0x1f, a = !!(cbm & CBM_BLEN);

                stw_le_p(dst + i * 2, cbm & CBM_RGBA ?
                         r << 11 | g << 6 | b << 1 | a :
                         a << 15 | r << 10 | g << 5 | b);
            }
        }
    }
}

/* Layer L1 in capture mode: the capture buffer in the layer's window. */
static void carmine_draw_capture_layer(CarmineState *s)
{
    const CarmineLayerRegs *lr = &carmine_layer_regs[1];
    const uint32_t *cap = &s->reg_store[CARMINE_CAP0_REG >> 2];
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);
    uint32_t mode = carmine_disp0(s, lr->mode);
    uint32_t em = carmine_disp0(s, lr->em);
    uint32_t wp = carmine_disp0(s, lr->em + 4);
    uint32_t ws = carmine_disp0(s, lr->em + 8);
    uint32_t stride = ((mode >> 16) & 0xff) * 64;
    int wx = wp & 0xffff, wy = wp >> 16;
    int ww = ws & 0xffff, wh = (ws >> 16) + 1;
    int sw = s->cap_w, sh = s->cap_h, dw = sw, dh = sh;

    if ((em & L1EM_VMAG) == L1EM_VMAG_ON) {
        sw = (cap[CAP_CMSS >> 2] >> 16) * 2;
        sh = cap[CAP_CMSS >> 2] & 0xffff;
        dw = (cap[CAP_CMDS >> 2] >> 16) * 2;
        dh = cap[CAP_CMDS >> 2] & 0xffff;
    }
    if (!ww) {
        ww = s->width;
        wh = s->height;
    }
    if (!stride || sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 ||
        !(mode & L1M_YC) ||
        (uint64_t)s->cap_addr + (uint64_t)sh * stride > CARMINE_VRAM_SIZE) {
        return;
    }
    for (int y = 0; y < wh && y < dh && wy + y < s->height; y++) {
        const uint8_t *row = vram + s->cap_addr +
                             (size_t)(y * sh / dh) * stride;
        uint32_t *dst = s->shadow + (wy + y) * s->width;

        for (int x = 0; x < ww && x < dw && wx + x < s->width; x++) {
            int sx = x * sw / dw;
            const uint8_t *p = row + (sx & ~1) * 2;

            dst[wx + x] = 0xff000000 |
                          carmine_ycc_to_rgb(p[sx & 1 ? 3 : 1], p[0], p[2]);
        }
    }
}

static void carmine_draw_layer(CarmineState *s, int n)
{
    const CarmineLayerRegs *lr = &carmine_layer_regs[n];
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);
    uint32_t mode = carmine_disp0(s, lr->mode);
    uint32_t em = carmine_disp0(s, lr->em);
    uint32_t wp = carmine_disp0(s, lr->em + 4);
    uint32_t ws = carmine_disp0(s, lr->em + 8);
    uint32_t base = carmine_disp0(s, lr->da);
    uint32_t stride = ((mode >> 16) & 0xff) * 64;
    unsigned ec = em >> 30;
    unsigned bpp = (ec == 1 || ec == 3) ? 4 : (ec == 2 || (mode >> 31)) ? 2 : 1;
    int wx = 0, wy = 0, ww = s->width, wh = (mode & 0xfff) + 1;
    int x, y;

    if (n == 1 && (mode & L1M_CS)) {
        carmine_draw_capture_layer(s);
        return;
    }
    if (em & 1) {
        wx = wp & 0xffff;
        wy = wp >> 16;
        ww = ws & 0xffff;
        wh = (ws >> 16) + 1;
    }
    if (!stride) {
        stride = ww * bpp;
    }
    if (bpp == 1 || ww <= 0) {
        return;     /* indexed colour is not modelled */
    }
    for (y = 0; y < wh && wy + y < s->height; y++) {
        uint64_t off = (uint64_t)base + (uint64_t)y * stride;
        uint32_t *dst = s->shadow + (wy + y) * s->width;

        if (off + (uint64_t)ww * bpp > CARMINE_VRAM_SIZE) {
            break;
        }
        for (x = 0; x < ww && wx + x < s->width; x++) {
            uint32_t p;

            if (bpp == 4) {
                /* 32-bit pixels are R:G:B:A from the top byte down */
                uint32_t v = ldl_le_p(vram + off + x * 4);

                p = v >> 8;
                /* ec==3 is a 32-bit RGBA layer, but per-pixel alpha blending
                 * only applies when the layer's blend bit (mode bit 31) is set.
                 * With it clear the layer is opaque and the alpha byte is ignored
                 * -- e.g. the navigation map layer (L0) fills every pixel with
                 * land colour 0xAARRGGBB where the low (alpha) byte is 0; treating
                 * that as transparent drops the whole map to the black plane below.
                 * The UI layer (L5) sets the bit so its transparent regions still
                 * let the map show through. */
                if (ec == 3 && (mode & 0x80000000)) {
                    uint32_t a = v & 0xff;
                    uint32_t d = dst[wx + x];

                    if (a == 0) {
                        continue;
                    }
                    if (a != 0xff) {
                        uint32_t r = (((p >> 16) & 0xff) * a +
                                      ((d >> 16) & 0xff) * (255 - a)) / 255;
                        uint32_t g = (((p >> 8) & 0xff) * a +
                                      ((d >> 8) & 0xff) * (255 - a)) / 255;
                        uint32_t b = ((p & 0xff) * a +
                                      (d & 0xff) * (255 - a)) / 255;
                        p = (r << 16) | (g << 8) | b;
                    }
                }
            } else {
                uint32_t v = lduw_le_p(vram + off + x * 2);

                if (ec == 2) {      /* R5 G5 B5 A1; A = 0 is transparent */
                    if (!(v & 1)) {
                        continue;
                    }
                    p = ((v & 0xf800) << 8) | ((v & 0x07c0) << 5) |
                        ((v & 0x003e) << 2);
                } else {            /* ARGB1555 */
                    p = ((v & 0x7c00) << 9) | ((v & 0x03e0) << 6) |
                        ((v & 0x001f) << 3);
                }
            }
            dst[wx + x] = 0xff000000 | p;
        }
    }
}

static void carmine_test_card(CarmineState *s)
{
    static const uint32_t bars[8] = {
        0xFFFFFFFF, 0xFFFFFF00, 0xFF00FFFF, 0xFF00FF00,
        0xFFFF00FF, 0xFFFF0000, 0xFF0000FF, 0xFF000000,
    };

    for (int y = 0; y < s->height; y++) {
        for (int x = 0; x < s->width; x++) {
            s->shadow[y * s->width + x] =
                y < 40 ? 0xFF1C69D4 :
                y >= s->height - 40 ? 0xFF333333 :
                bars[x * 8 / s->width];
        }
    }
}

static bool carmine_display_update(void *opaque)
{
    CarmineState *s = opaque;
    uint32_t dcm1 = carmine_disp0(s, CARMINE_DISP_DCM1);
    uint32_t order = carmine_disp0(s, CARMINE_DISP_ORDER);

    /*
     * Picture size from the display timing: horizontal display period in
     * the low half of the register at 0x08, vertical in the high half of
     * the one at 0x14, both minus one.
     */
    int w = (carmine_disp0(s, 0x08) & 0xfff) + 1;
    int h = ((carmine_disp0(s, 0x14) >> 16) & 0xfff) + 1;

    if (w >= 320 && w <= 2048 && h >= 200 && h <= 1200 &&
        (w != s->width || h != s->height)) {
        fprintf(stderr, "[Carmine] display %dx%d\n", w, h);
        s->width = w;
        s->height = h;
        s->surface_set = false;
    }
    if (!s->surface_set) {
        DisplaySurface *ds;

        s->shadow = g_realloc(s->shadow, (size_t)s->width * s->height * 4);
        ds = qemu_create_displaysurface_from(s->width, s->height,
                                             PIXMAN_x8r8g8b8, s->width * 4,
                                             (uint8_t *)s->shadow);
        qemu_console_set_surface(s->con, ds);
        s->surface_set = true;
    }

    carmine_capture(s);
    if (!(dcm1 & 0x80000000) || !(dcm1 & 0x00ff0000)) {
        carmine_test_card(s);       /* display or all layers off */
    } else {
        int k;

        if (!order) {
            order = 0x76543210;
        }
        memset(s->shadow, 0, (size_t)s->width * s->height * 4);
        for (k = 7; k >= 0; k--) {
            int n = (order >> (k * 4)) & 7;

            if (dcm1 & (0x10000u << n)) {
                carmine_draw_layer(s, n);
            }
        }
    }
    /*
     * CARMINE_FRAMECAP=1: one line per displayed frame giving the two map-
     * capable layers' display addresses and a distinct-colour count sampled
     * over the composited map area.  Lets the map's detail be watched as it
     * appears/vanishes with correct frame timing (slow pmemsave cannot).
     */
    {
        static int framecap = -1;
        if (framecap < 0) {
            framecap = getenv("CARMINE_FRAMECAP") != NULL;
        }
        if (framecap) {
            uint32_t seen[600];
            int ns = 0, xx, yy, j;
            for (yy = 60; yy < 440 && yy < s->height; yy += 6) {
                for (xx = 80; xx < 760 && xx < s->width; xx += 6) {
                    uint32_t c = s->shadow[yy * s->width + xx];
                    int found = 0;
                    for (j = 0; j < ns; j++) {
                        if (seen[j] == c) { found = 1; break; }
                    }
                    if (!found && ns < 600) {
                        seen[ns++] = c;
                    }
                }
            }
            fprintf(stderr, "[FRAME] L0da=0x%08x L5da=0x%08x mapcolors=%d\n",
                    carmine_disp0(s, carmine_layer_regs[0].da),
                    carmine_disp0(s, carmine_layer_regs[5].da), ns);
        }
    }
    qemu_console_update(s->con, 0, 0, s->width, s->height);
    return true;
}

static const GraphicHwOps carmine_gfx_ops = {
    .gfx_update = carmine_display_update,
};

/* ------------------------------------------------------------------ */
/*  PCI device lifecycle                                               */
/* ------------------------------------------------------------------ */

static void carmine_realize(PCIDevice *dev, Error **errp)
{
    CarmineState *s = CARMINE(dev);
    Object *obj = OBJECT(dev);

    s->con = qemu_graphic_console_create(DEVICE(dev), 0,
                                          &carmine_gfx_ops, s);

    memory_region_init_io(&s->regs, obj, &carmine_reg_ops, s,
                          "carmine-regs", CARMINE_REG_SIZE);
    memory_region_init_ram(&s->vram, obj, "carmine-vram",
                           CARMINE_VRAM_SIZE, &error_fatal);

    pci_set_byte(&dev->config[PCI_REVISION_ID], 0x01);
    pci_set_byte(&dev->config[PCI_INTERRUPT_PIN], 1);  /* INTA# */
    s->reg_store = g_malloc0(CARMINE_REG_SIZE);
    s->vdec_reg[ADV7180_REG_IDENT] = ADV7180_IDENT;
    s->width = CARMINE_WIDTH;
    s->height = CARMINE_HEIGHT;
    s->shadow = g_malloc0((size_t)s->width * s->height * 4);
    s->draw = carmine_draw_new(memory_region_get_ram_ptr(&s->vram),
                               CARMINE_VRAM_SIZE);
    pci_register_bar(dev, CARMINE_MEMORY_BAR, PCI_BASE_ADDRESS_SPACE_MEMORY,
                     &s->vram);
    pci_register_bar(dev, CARMINE_CONFIG_BAR, PCI_BASE_ADDRESS_SPACE_MEMORY,
                     &s->regs);

    memory_region_set_log(&s->vram, true, DIRTY_MEMORY_VGA);

    timer_init_ns(&s->vsync_timer, QEMU_CLOCK_VIRTUAL, carmine_vsync, s);
    timer_mod(&s->vsync_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              NANOSECONDS_PER_SECOND / 60);
}

static void carmine_exit(PCIDevice *dev)
{
    CarmineState *s = CARMINE(dev);
    qemu_graphic_console_close(s->con);
}

static void carmine_reset_exit(Object *obj, ResetType type)
{
    CarmineState *s = CARMINE(obj);
    PCIDevice *d = &s->pci;

    if (s->bar2_preset)
        pci_default_write_config(d, PCI_BASE_ADDRESS_2, s->bar2_preset, 4);
    if (s->bar3_preset)
        pci_default_write_config(d, PCI_BASE_ADDRESS_3, s->bar3_preset, 4);
    if (s->bar2_preset || s->bar3_preset)
        pci_default_write_config(d, PCI_COMMAND,
                                 PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER, 2);
}

static uint32_t carmine_config_read(PCIDevice *dev, uint32_t addr, int len)
{
    uint32_t val = pci_default_read_config(dev, addr, len);
    static int cfg_rd_count;
    if (++cfg_rd_count <= 200) {
        fprintf(stderr, "[Carmine] cfg_rd: addr=0x%02x len=%d => 0x%08x\n",
                addr, len, val);
    }
    return val;
}

static void carmine_config_write(PCIDevice *dev, uint32_t addr,
                                  uint32_t val, int len)
{
    CarmineState *s = CARMINE(dev);

    if (addr == PCI_BASE_ADDRESS_2 || addr == PCI_BASE_ADDRESS_3) {
        uint32_t old_bar = pci_default_read_config(dev, addr, 4);
        fprintf(stderr, "[Carmine] cfg_wr: addr=0x%02x val=0x%08x len=%d "
                "old=0x%08x cmd=0x%04x\n",
                addr, val, len, old_bar,
                pci_default_read_config(dev, PCI_COMMAND, 2));
    }

    /* CIC firmware expects memory space always enabled */
    if (addr == PCI_COMMAND) {
        val |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
    }

    if (len == 4 && val != 0xFFFFFFFF) {
        if (s->bar2_preset && addr == PCI_BASE_ADDRESS_2) {
            val = s->bar2_preset;
        }
        if (s->bar3_preset && addr == PCI_BASE_ADDRESS_3) {
            val = s->bar3_preset;
        }
    }

    pci_default_write_config(dev, addr, val, len);

    if (addr == PCI_BASE_ADDRESS_2 || addr == PCI_BASE_ADDRESS_3) {
        uint32_t new_bar = pci_default_read_config(dev, addr, 4);
        fprintf(stderr, "[Carmine] cfg_wr done: addr=0x%02x => 0x%08x\n",
                addr, new_bar);
    }
}

static void carmine_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc  = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->vendor_id = CARMINE_VENDOR_ID;
    k->device_id = CARMINE_DEVICE_ID;
    k->class_id  = PCI_CLASS_DISPLAY_OTHER;
    k->subsystem_vendor_id = CARMINE_VENDOR_ID;  /* Fujitsu */
    k->subsystem_id        = CARMINE_DEVICE_ID;  /* MB86297 */
    k->realize   = carmine_realize;
    k->exit      = carmine_exit;
    k->config_read  = carmine_config_read;
    k->config_write = carmine_config_write;

    ResettableClass *rc = RESETTABLE_CLASS(klass);
    rc->phases.exit = carmine_reset_exit;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

/* The board wires INTA# itself (on the CIC it is not a PCIC INTx input) */
void carmine_set_irq(PCIDevice *dev, qemu_irq irq)
{
    CARMINE(dev)->irq = irq;
}

/* Optional firmware-style BAR assignment (0 = leave to the PCI server) */
void carmine_preset_bars(PCIDevice *dev, uint32_t bar2, uint32_t bar3)
{
    CarmineState *s = CARMINE(dev);
    s->bar2_preset = bar2;
    s->bar3_preset = bar3;
}

static const TypeInfo carmine_type_info = {
    .name          = TYPE_CARMINE,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(CarmineState),
    .class_init    = carmine_class_init,
    .interfaces    = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void carmine_register_types(void)
{
    type_register_static(&carmine_type_info);
}

type_init(carmine_register_types)
