/*
 * Fujitsu MB86297 "Carmine" GPU — minimal stub for BMW CIC emulation
 *
 * The real Carmine is a 2D/3D GPU with display controller, geometry
 * engine, and video capture.  This stub provides:
 *   - Correct PCI vendor/device IDs so QNX's devg-carmine finds the device
 *   - BAR0: register space (returns safe defaults for probed registers)
 *   - BAR2: 32 MiB VRAM backed by a QEMU graphic console for VNC/display
 *
 * The display surface is fixed at 800×480 ARGB8888 (the BMW CIC's native
 * resolution).  Whatever the guest writes into the VRAM framebuffer at
 * offset 0 is rendered to the QEMU display, viewable via -vnc :0.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "hw/pci/pci_device.h"
#include "ui/console.h"
#include "ui/qemu-pixman.h"
#include "qapi/error.h"
#include "qom/object.h"

#define CARMINE_VENDOR_ID       0x10cf  /* Fujitsu */
#define CARMINE_DEVICE_ID       0x202b  /* MB86297 Carmine */

#define CARMINE_VRAM_SIZE       (32 * MiB)
#define CARMINE_REG_SIZE        (2 * MiB)

#define CARMINE_WIDTH           800
#define CARMINE_HEIGHT          480
#define CARMINE_BPP             4       /* ARGB8888 */
#define CARMINE_STRIDE          (CARMINE_WIDTH * CARMINE_BPP)

/*
 * Register map (offsets within BAR0).  Only the handful that
 * devg-carmine probes during init are listed; everything else is
 * accepted silently and returns the last written value.
 */
#define CARMINE_REG_DISP_REV        0x00000     /* display block revision */
#define CARMINE_REG_DISP_STATUS     0x00004
#define CARMINE_REG_VRAM_STATUS     0x00010     /* VRAM ready */
#define CARMINE_REG_INT_STATUS      0x00020
#define CARMINE_REG_INT_MASK        0x00024

/* Display controller (DC) registers — in a sub-block at 0x1_0000 */
#define CARMINE_DC_BASE             0x10000
#define CARMINE_DC_STATUS           (CARMINE_DC_BASE + 0x00)
#define CARMINE_DC_LCONFIG(n)       (CARMINE_DC_BASE + 0x100 + (n) * 0x100)
#define CARMINE_DC_LWIDTH(n)        (CARMINE_DC_BASE + 0x104 + (n) * 0x100)
#define CARMINE_DC_LHEIGHT(n)       (CARMINE_DC_BASE + 0x108 + (n) * 0x100)
#define CARMINE_DC_LADDR(n)         (CARMINE_DC_BASE + 0x10C + (n) * 0x100)
#define CARMINE_DC_LSTRIDE(n)       (CARMINE_DC_BASE + 0x110 + (n) * 0x100)

/* Drawing engine ID at 0x2_0000 */
#define CARMINE_DE_BASE             0x20000
#define CARMINE_DE_STATUS           (CARMINE_DE_BASE + 0x00)

#define TYPE_CARMINE "carmine"
OBJECT_DECLARE_SIMPLE_TYPE(CarmineState, CARMINE)

struct CarmineState {
    PCIDevice   pci;

    QemuConsole *con;
    MemoryRegion vram;
    MemoryRegion regs;

    uint32_t    reg_store[CARMINE_REG_SIZE / 4];
};

/* ------------------------------------------------------------------ */
/*  Register access                                                    */
/* ------------------------------------------------------------------ */

static uint64_t carmine_reg_read(void *opaque, hwaddr addr, unsigned size)
{
    CarmineState *s = opaque;
    uint32_t idx = (addr & (CARMINE_REG_SIZE - 1)) >> 2;

    switch (addr & (CARMINE_REG_SIZE - 1)) {
    case CARMINE_REG_DISP_REV:
        return 0x02970001;              /* "Carmine rev 1" */
    case CARMINE_REG_VRAM_STATUS:
        return 0x1;                     /* VRAM ready */
    case CARMINE_REG_INT_STATUS:
        return 0;                       /* no pending interrupts */
    case CARMINE_DC_STATUS:
        return 0x1;                     /* display controller ready */
    case CARMINE_DE_STATUS:
        return 0x1;                     /* drawing engine idle */
    default:
        if (idx < ARRAY_SIZE(s->reg_store)) {
            return s->reg_store[idx];
        }
        return 0;
    }
}

static void carmine_reg_write(void *opaque, hwaddr addr,
                              uint64_t val, unsigned size)
{
    CarmineState *s = opaque;
    uint32_t idx = (addr & (CARMINE_REG_SIZE - 1)) >> 2;

    if (idx < ARRAY_SIZE(s->reg_store)) {
        s->reg_store[idx] = val;
    }
}

static const MemoryRegionOps carmine_reg_ops = {
    .read  = carmine_reg_read,
    .write = carmine_reg_write,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ------------------------------------------------------------------ */
/*  Display update — push VRAM to the QEMU graphic console            */
/* ------------------------------------------------------------------ */

static bool carmine_display_update(void *opaque)
{
    CarmineState *s = opaque;
    static bool surface_set;

    if (!surface_set) {
        uint8_t *ptr = memory_region_get_ram_ptr(&s->vram);
        DisplaySurface *ds = qemu_create_displaysurface_from(
            CARMINE_WIDTH, CARMINE_HEIGHT,
            PIXMAN_a8r8g8b8,
            CARMINE_STRIDE,
            ptr);
        qemu_console_set_surface(s->con, ds);
        surface_set = true;
    }

    /* Scan the dirty bitmap and push changed regions */
    DirtyBitmapSnapshot *snap = memory_region_snapshot_and_clear_dirty(
        &s->vram, 0, CARMINE_STRIDE * CARMINE_HEIGHT, DIRTY_MEMORY_VGA);

    int ys = -1, y;
    for (y = 0; y < CARMINE_HEIGHT; y++) {
        bool dirty = memory_region_snapshot_get_dirty(
            &s->vram, snap, (uint64_t)y * CARMINE_STRIDE, CARMINE_STRIDE);
        if (dirty && ys < 0) {
            ys = y;
        }
        if (!dirty && ys >= 0) {
            qemu_console_update(s->con, 0, ys, CARMINE_WIDTH, y - ys);
            ys = -1;
        }
    }
    if (ys >= 0) {
        qemu_console_update(s->con, 0, ys, CARMINE_WIDTH, y - ys);
    }

    g_free(snap);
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
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->regs);
    pci_register_bar(dev, 2, PCI_BASE_ADDRESS_MEM_PREFETCH, &s->vram);

    memory_region_set_log(&s->vram, true, DIRTY_MEMORY_VGA);

    /* Paint a test card so the VNC display isn't just black */
    uint32_t *fb = memory_region_get_ram_ptr(&s->vram);
    for (int y = 0; y < CARMINE_HEIGHT; y++) {
        for (int x = 0; x < CARMINE_WIDTH; x++) {
            uint32_t pixel;
            if (y < 40) {
                /* Top bar: BMW blue */
                pixel = 0xFF1C69D4;
            } else if (y >= CARMINE_HEIGHT - 40) {
                /* Bottom bar: dark grey */
                pixel = 0xFF333333;
            } else {
                /* 8 vertical colour bars */
                int bar = x * 8 / CARMINE_WIDTH;
                static const uint32_t bars[8] = {
                    0xFFFFFFFF, 0xFFFFFF00, 0xFF00FFFF, 0xFF00FF00,
                    0xFFFF00FF, 0xFFFF0000, 0xFF0000FF, 0xFF000000,
                };
                pixel = bars[bar];
            }
            fb[y * CARMINE_WIDTH + x] = pixel;
        }
    }
}

static void carmine_exit(PCIDevice *dev)
{
    CarmineState *s = CARMINE(dev);
    qemu_graphic_console_close(s->con);
}

static void carmine_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc  = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->vendor_id = CARMINE_VENDOR_ID;
    k->device_id = CARMINE_DEVICE_ID;
    k->class_id  = PCI_CLASS_DISPLAY_OTHER;
    k->realize   = carmine_realize;
    k->exit      = carmine_exit;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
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
