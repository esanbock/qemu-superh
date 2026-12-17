/*
 * Fujitsu MB86297 "Carmine" drawing engine: display list interpreter
 *
 * Follows the "Carmine Product Specification" (MB86297A hardware manual,
 * chapter 6, the 2D/3D graphics core).  A display list is a sequence of
 * 32-bit words; each command starts with a header
 *
 *     bits 31:24 type, 23:16 command, 15:0 parameter
 *
 * followed by a number of data words that depends on the type.  There are
 * two families: rendering commands (register writes, rectangle fills and
 * copies, textures) and geometry commands (matrices, vertices), which the
 * chip mixes freely.
 *
 * What is implemented is what the BMW CIC user interface uses: rectangle
 * fill, copy between frames, copy through an 8-bit alpha map (text), and
 * triangles with one texture unit, alpha blending with blend functions and
 * the colour write mask, on 32 bit per pixel frames.  Depth, stencil, fog,
 * lighting and view volume clipping are not; such state is accepted and
 * ignored.
 *
 * Pixels are R, G, B, A from the top byte of a 32-bit word down, which is
 * also how colours are held here.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include <math.h>
#include "carmine_draw.h"

/* Rendering engine registers, by SetRegister address (offset / 4) */
enum {
    R_TCOLOR    = 0x0a0,    /* transparent colour for copies */
    R_BLDTU00   = 0x0a8,    /* texture unit 0 blender: function, sources */
    R_BLDTU01   = 0x0a9,    /* texture unit 0 blender: operands */
    R_MDR0      = 0x108,    /* frame colour format, clip enables */
    R_MDR1      = 0x109,    /* points and lines */
    R_MDR2      = 0x10a,    /* triangles */
    R_MDR4      = 0x10c,    /* fills and copies */
    R_MDR5      = 0x10d,    /* blend functions, alpha test */
    R_FBR       = 0x110,    /* frame base address */
    R_XRES      = 0x111,    /* frame width in pixels */
    R_CXMIN     = 0x115,
    R_CXMAX     = 0x116,
    R_CYMIN     = 0x117,
    R_CYMAX     = 0x118,
    R_ABR       = 0x11d,    /* alpha map base address */
    R_COLMASK   = 0x11f,
    R_FC        = 0x120,    /* foreground colour */
    R_BC        = 0x121,
    R_ALF       = 0x122,    /* constant alpha */
    R_ATR       = 0x124,    /* alpha test reference */
    R_COUNT     = 0x400,
};

#define MDR0_CX         (1u << 8)
#define MDR0_CY         (1u << 9)
#define MDR0_CF(v)      (((v) >> 15) & 3)   /* 0: 8, 1: 16, 2: 32 bit */
#define MDR0_CO         (1u << 24)          /* colours given as RGBA */

#define MDRx_BM(v)      (((v) >> 7) & 3)    /* 0 none, 1 alpha, 2 logic op */
#define MDR2_TU0        (1u << 29)
#define MDR4_AS         (1u << 0)           /* blend with the pixel's alpha */
#define MDR4_TE         (1u << 1)           /* skip the transparent colour */

#define MDR5_BFE        (1u << 0)
#define MDR5_ATE        (1u << 1)
#define MDR5_SRC(v)     (((v) >> 8) & 15)
#define MDR5_DST(v)     (((v) >> 12) & 15)
#define MDR5_ATFUNC(v)  (((v) >> 16) & 7)

/* IVAOGL: what a vertex carries (OpenGL input mode) */
#define VA_Z        (1u << 0)
#define VA_W        (1u << 1)
#define VA_FC       (1u << 2)
#define VA_FA       (1u << 3)
#define VA_ST0      (1u << 4)
#define VA_Q0       (1u << 5)
#define VA_ST1      (1u << 6)
#define VA_Q1       (1u << 7)
#define VA_N        (1u << 8)
#define VA_FOG      (1u << 9)
#define VA_BC       (1u << 10)
#define VA_BA       (1u << 11)

#define MATRIXSET_PROJ  (1u << 4)

typedef struct {
    float x, y, w;          /* window coordinates, clip w */
    float s, t;
    float c[4];             /* R, G, B, A in 0..255 */
} CarmineVertex;

typedef struct {
    uint32_t addr;
    uint32_t size_s, size_t;
    uint32_t format;
    uint32_t state;
} CarmineTexture;

struct CarmineDraw {
    uint8_t *vram;
    uint32_t vram_size;

    uint32_t reg[R_COUNT];
    uint32_t fc, bc;                /* as RGBA, whatever MDR0.CO was */

    /* geometry state */
    uint32_t gmdr0, idfogl, ivaogl;
    uint32_t vertexset, polyset, lineset, matrixset;
    float mvp[4][4];                /* [row][column] */
    float vp_xs, vp_xo, vp_ys, vp_yo;
    CarmineTexture tex[8];
    unsigned bound[2];

    unsigned prim;                  /* G_Begin command, 0 outside a primitive */
    unsigned nv;                    /* vertices seen in this primitive */
    CarmineVertex v[3];

    unsigned unknown_logged;
};

static void carmine_draw_log(CarmineDraw *d, const char *what, uint32_t val)
{
    if (d->unknown_logged < 40) {
        d->unknown_logged++;
        fprintf(stderr, "[Carmine-DL] %s 0x%08x\n", what, val);
    }
}

/* ------------------------------------------------------------------ */
/*  Frames and pixels                                                  */
/* ------------------------------------------------------------------ */

typedef struct {
    uint8_t *base;
    uint64_t limit;         /* bytes available from base */
    uint32_t stride;        /* pixels */
    unsigned bpp;           /* bytes per pixel */
    int x0, x1, y0, y1;     /* inclusive clip rectangle */
    uint32_t wmask;         /* bits the colour mask lets through */
} CarmineFrame;

static unsigned carmine_frame_bpp(CarmineDraw *d)
{
    switch (MDR0_CF(d->reg[R_MDR0])) {
    case 1:  return 2;
    case 2:  return 4;
    default: return 1;
    }
}

static void carmine_frame(CarmineDraw *d, CarmineFrame *f,
                          uint32_t addr, uint32_t stride)
{
    uint32_t mdr0 = d->reg[R_MDR0];
    uint32_t cm = d->reg[R_COLMASK];

    addr &= d->vram_size - 1;
    f->base = d->vram + addr;
    f->limit = d->vram_size - addr;
    f->stride = stride;
    f->bpp = carmine_frame_bpp(d);
    f->x0 = (mdr0 & MDR0_CX) ? (int)(d->reg[R_CXMIN] & 0xfff) : 0;
    f->x1 = (mdr0 & MDR0_CX) ? (int)(d->reg[R_CXMAX] & 0xfff) : 4095;
    f->y0 = (mdr0 & MDR0_CY) ? (int)(d->reg[R_CYMIN] & 0xfff) : 0;
    f->y1 = (mdr0 & MDR0_CY) ? (int)(d->reg[R_CYMAX] & 0xfff) : 4095;
    if (stride && f->x1 >= (int)stride) {
        f->x1 = stride - 1;
    }
    f->wmask = ((cm & 8) ? 0xff000000u : 0) | ((cm & 4) ? 0x00ff0000u : 0) |
               ((cm & 2) ? 0x0000ff00u : 0) | ((cm & 1) ? 0x000000ffu : 0);
}

static inline uint8_t *carmine_px(CarmineFrame *f, int x, int y)
{
    uint64_t off = ((uint64_t)y * f->stride + x) * f->bpp;

    return off + f->bpp <= f->limit ? f->base + off : NULL;
}

/* Raw pixel value <-> RGBA */
static inline uint32_t carmine_to_rgba(unsigned bpp, uint32_t v)
{
    if (bpp == 4) {
        return v;
    } else if (bpp == 2) {      /* R5 G5 B5 A1 */
        uint32_t r = (v >> 11) & 31, g = (v >> 6) & 31, b = (v >> 1) & 31;

        return (r << 27) | ((r >> 2) << 24) | (g << 19) | ((g >> 2) << 16) |
               (b << 11) | ((b >> 2) << 8) | ((v & 1) ? 0xff : 0);
    }
    return (v << 24) | (v << 16) | (v << 8) | 0xff;
}

static inline uint32_t carmine_from_rgba(unsigned bpp, uint32_t c)
{
    if (bpp == 4) {
        return c;
    } else if (bpp == 2) {
        return ((c >> 27) << 11) | (((c >> 19) & 31) << 6) |
               (((c >> 11) & 31) << 1) | ((c & 0xff) ? 1 : 0);
    }
    return c >> 24;
}

static inline uint32_t carmine_load(unsigned bpp, const uint8_t *p)
{
    return bpp == 4 ? ldl_le_p(p) : bpp == 2 ? lduw_le_p(p) : *p;
}

static inline void carmine_store(unsigned bpp, uint8_t *p, uint32_t v)
{
    if (bpp == 4) {
        stl_le_p(p, v);
    } else if (bpp == 2) {
        stw_le_p(p, v);
    } else {
        *p = v;
    }
}

static inline unsigned carmine_ch(uint32_t c, int i)
{
    return (c >> (24 - 8 * i)) & 0xff;
}

/* Blend factor for channel i (0..2 colour, 3 alpha), 0..255 */
static unsigned carmine_blend_factor(unsigned func, uint32_t src,
                                     uint32_t dst, int i)
{
    unsigned sa = src & 0xff, da = dst & 0xff;

    switch (func) {
    case 0:  return 0;
    case 1:  return 255;
    case 2:  return carmine_ch(dst, i);
    case 3:  return carmine_ch(src, i);
    case 4:  return 255 - carmine_ch(dst, i);
    case 5:  return 255 - carmine_ch(src, i);
    case 6:  return sa;
    case 7:  return 255 - sa;
    case 8:  return da;
    case 9:  return 255 - da;
    case 10: return i == 3 ? 255 : MIN(sa, 255 - da);
    default: return 255;
    }
}

/*
 * Combine a source colour with the pixel already in the frame.
 *   bm     0 overwrite, 1 alpha blend, 2 logical operation (as overwrite)
 *   alpha  the blend ratio where no blend function is enabled
 */
static uint32_t carmine_blend(CarmineDraw *d, unsigned bm, uint32_t src,
                              uint32_t dst, unsigned alpha)
{
    uint32_t mdr5 = d->reg[R_MDR5];
    uint32_t out = 0;
    int i;

    if (bm != 1) {
        return src;
    }
    if (!(mdr5 & MDR5_BFE)) {
        /* C = Cs * A + Cd * (1 - A); the ratio goes to the A component */
        for (i = 0; i < 3; i++) {
            unsigned v = (carmine_ch(src, i) * alpha +
                          carmine_ch(dst, i) * (255 - alpha) + 127) / 255;
            out |= v << (24 - 8 * i);
        }
        return out | alpha;
    }
    for (i = 0; i < 4; i++) {
        unsigned fs = carmine_blend_factor(MDR5_SRC(mdr5), src, dst, i);
        unsigned fd = carmine_blend_factor(MDR5_DST(mdr5), src, dst, i);
        unsigned v = (carmine_ch(src, i) * fs + carmine_ch(dst, i) * fd +
                      127) / 255;

        out |= MIN(v, 255u) << (24 - 8 * i);
    }
    return out;
}

static bool carmine_alpha_test(CarmineDraw *d, unsigned a)
{
    uint32_t mdr5 = d->reg[R_MDR5];
    unsigned ref = d->reg[R_ATR] & 0xff;

    if (!(mdr5 & MDR5_ATE)) {
        return true;
    }
    switch (MDR5_ATFUNC(mdr5)) {
    case 0:  return false;
    case 1:  return true;
    case 2:  return a < ref;
    case 3:  return a <= ref;
    case 4:  return a == ref;
    case 5:  return a >= ref;
    case 6:  return a > ref;
    default: return a != ref;
    }
}

/* Write one fragment (RGBA) through blending and the colour mask */
static inline void carmine_put(CarmineDraw *d, CarmineFrame *f, int x, int y,
                               unsigned bm, uint32_t src, unsigned alpha)
{
    uint8_t *p;
    uint32_t dst, out;

    if (x < f->x0 || x > f->x1 || y < f->y0 || y > f->y1) {
        return;
    }
    p = carmine_px(f, x, y);
    if (!p) {
        return;
    }
    if (f->bpp != 4) {
        /* 8 and 16 bit frames: no blending, no mask */
        carmine_store(f->bpp, p, carmine_from_rgba(f->bpp, src));
        return;
    }
    dst = ldl_le_p(p);
    out = carmine_blend(d, bm, src, dst, alpha);
    stl_le_p(p, (out & f->wmask) | (dst & ~f->wmask));
}

/* ------------------------------------------------------------------ */
/*  Fills and copies                                                   */
/* ------------------------------------------------------------------ */

/* DrawRectP / BltFill: fill a rectangle with the foreground colour */
static void carmine_fill(CarmineDraw *d, uint32_t pos, uint32_t size)
{
    CarmineFrame f;
    uint32_t mdr4 = d->reg[R_MDR4];
    unsigned bm = MDRx_BM(mdr4);
    int x0 = pos & 0xffff, y0 = pos >> 16;
    int w = size & 0xffff, h = size >> 16;
    uint32_t src;
    unsigned alpha;
    int x, y;

    carmine_frame(d, &f, d->reg[R_FBR], d->reg[R_XRES]);
    if (f.bpp == 4) {
        src = d->fc;
    } else if (f.bpp == 2 && !(d->reg[R_MDR0] & MDR0_CO)) {
        /* given as A1 R5 G5 B5, held in the frame as R5 G5 B5 A1 */
        uint32_t v = d->reg[R_FC];

        src = carmine_to_rgba(2, ((v & 0x7fff) << 1) | ((v >> 15) & 1));
    } else {
        src = carmine_to_rgba(f.bpp, d->reg[R_FC]);
    }
    alpha = (mdr4 & MDR4_AS) ? (src & 0xff) : (d->reg[R_ALF] & 0xff);
    for (y = MAX(y0, f.y0); y < y0 + h && y <= f.y1; y++) {
        for (x = MAX(x0, f.x0); x < x0 + w && x <= f.x1; x++) {
            carmine_put(d, &f, x, y, bm, src, alpha);
        }
    }
}

/*
 * BltCopyAlternateP (amap == NULL) and BltCopyAltAlphaMapP: copy a
 * rectangle from another frame into the drawing frame.  With an alpha map
 * each pixel is blended with the 8-bit ratio from the map; pixels whose
 * ratio is 0 are left alone.
 */
static void carmine_copy(CarmineDraw *d, uint32_t saddr, uint32_t sstride,
                         uint32_t spos, uint32_t daddr, uint32_t dstride,
                         uint32_t dpos, uint32_t size, const uint8_t *amap,
                         uint64_t amap_limit, uint32_t astride, uint32_t apos)
{
    CarmineFrame f;
    uint32_t mdr4 = d->reg[R_MDR4];
    unsigned bm = amap ? 1 : MDRx_BM(mdr4);
    int sx0 = spos & 0xffff, sy0 = spos >> 16;
    int dx0 = dpos & 0xffff, dy0 = dpos >> 16;
    int ax0 = apos & 0xffff, ay0 = apos >> 16;
    int w = size & 0xffff, h = size >> 16;
    uint64_t slimit;
    uint8_t *sbase;
    int x, y;

    carmine_frame(d, &f, daddr, dstride);
    saddr &= d->vram_size - 1;
    sbase = d->vram + saddr;
    slimit = d->vram_size - saddr;

    for (y = 0; y < h; y++) {
        if (dy0 + y < f.y0 || dy0 + y > f.y1) {
            continue;
        }
        for (x = 0; x < w; x++) {
            uint64_t soff = ((uint64_t)(sy0 + y) * sstride + sx0 + x) * f.bpp;
            uint32_t raw, src;
            unsigned alpha;

            if (dx0 + x < f.x0 || dx0 + x > f.x1 || soff + f.bpp > slimit) {
                continue;
            }
            raw = carmine_load(f.bpp, sbase + soff);
            if (!amap && (mdr4 & MDR4_TE) && raw == d->reg[R_TCOLOR]) {
                continue;
            }
            src = carmine_to_rgba(f.bpp, raw);
            if (amap) {
                uint64_t aoff = (uint64_t)(ay0 + y) * astride + ax0 + x;

                if (aoff >= amap_limit) {
                    continue;
                }
                alpha = amap[aoff];
                if (!alpha) {
                    continue;
                }
                /* the map supplies the source alpha */
                src = (src & ~0xffu) | alpha;
            } else {
                alpha = (mdr4 & MDR4_AS) ? (src & 0xff)
                                         : (d->reg[R_ALF] & 0xff);
            }
            carmine_put(d, &f, dx0 + x, dy0 + y, bm, src, alpha);
        }
    }
}

/* ------------------------------------------------------------------ */
/*  Textures                                                           */
/* ------------------------------------------------------------------ */

static uint32_t carmine_texel(CarmineDraw *d, const CarmineTexture *t,
                              float s, float tt)
{
    unsigned bpp_code = t->format & 7;
    unsigned fmt = (t->format >> 16) & 7;
    unsigned wrap_s = (t->state >> 28) & 7, wrap_t = (t->state >> 24) & 7;
    int w = t->size_s, h = t->size_t;
    int u, v;
    uint64_t off;
    uint32_t raw, c;
    const uint8_t *p;

    if (!w || !h) {
        return 0xffffffff;
    }
    u = floorf(s * w);
    v = floorf(tt * h);
    if (wrap_s == 1) {
        u = ((u % w) + w) % w;
    } else {
        u = MAX(0, MIN(u, w - 1));
    }
    if (wrap_t == 1) {
        v = ((v % h) + h) % h;
    } else {
        v = MAX(0, MIN(v, h - 1));
    }

    off = (uint64_t)(t->addr & (d->vram_size - 1));
    switch (bpp_code) {
    case 2:     /* RGBA8 */
        off += ((uint64_t)v * w + u) * 4;
        if (off + 4 > d->vram_size) {
            return 0;
        }
        c = ldl_le_p(d->vram + off);
        return fmt == 4 ? (c | 0xff) : c;
    case 0:     /* 8 bit: alpha, luminance or intensity */
        off += (uint64_t)v * w + u;
        if (off >= d->vram_size) {
            return 0;
        }
        raw = d->vram[off];
        if (fmt == 0) {
            return 0xffffff00 | raw;
        } else if (fmt == 1) {
            return (raw << 24) | (raw << 16) | (raw << 8) | 0xff;
        }
        return raw * 0x01010101u;
    default:    /* 16 bit formats */
        off += ((uint64_t)v * w + u) * 2;
        if (off + 2 > d->vram_size) {
            return 0;
        }
        p = d->vram + off;
        raw = lduw_le_p(p);
        if (bpp_code == 1) {            /* RGB5 A1 */
            return carmine_to_rgba(2, raw);
        } else if (bpp_code == 3) {     /* RGB 5:6:5 */
            unsigned r = raw >> 11, g = (raw >> 5) & 63, b = raw & 31;

            return (r << 27) | ((r >> 2) << 24) | (g << 18) |
                   ((g >> 4) << 16) | (b << 11) | ((b >> 2) << 8) | 0xff;
        } else if (bpp_code == 4) {     /* RGBA4 */
            unsigned r = raw >> 12, g = (raw >> 8) & 15;
            unsigned b = (raw >> 4) & 15, a = raw & 15;

            return (r * 17) << 24 | (g * 17) << 16 | (b * 17) << 8 | a * 17;
        }
        /* luminance, alpha */
        return ((raw >> 8) * 0x01010100u) | (raw & 0xff);
    }
}

/* One operand of the texture unit blender */
static uint32_t carmine_tu_arg(unsigned src, unsigned op_rgb, unsigned op_a,
                               uint32_t primary, uint32_t dst, uint32_t tex)
{
    uint32_t c;
    unsigned a;

    switch (src) {
    case 1: case 3: c = primary; break;
    case 2:         c = dst; break;
    case 4: case 5: c = tex; break;
    default:        c = 0xffffffff; break;      /* constant */
    }
    a = c & 0xff;
    if (op_a == 3) {
        a = 255 - a;
    }
    switch (op_rgb) {
    case 1:  c = ~c; break;
    case 2:  c = (c & 0xff) * 0x01010100u; break;
    case 3:  c = (255 - (c & 0xff)) * 0x01010100u; break;
    default: break;
    }
    return (c & ~0xffu) | a;
}

static unsigned carmine_tu_func(unsigned func, unsigned a0, unsigned a1,
                                unsigned a2)
{
    int v;

    switch (func) {
    case 1:  v = (a0 * a1 + 127) / 255; break;
    case 2:  v = a0 + a1; break;
    case 3:  v = (int)a0 + (int)a1 - 128; break;
    case 4:  v = (a0 * a2 + a1 * (255 - a2) + 127) / 255; break;
    case 5:  v = (int)a0 - (int)a1; break;
    default: v = a0; break;
    }
    return MAX(0, MIN(v, 255));
}

/* Texture unit 0: combine the texel with the fragment colour */
static uint32_t carmine_texture_unit(CarmineDraw *d, uint32_t primary,
                                     uint32_t dst, uint32_t tex)
{
    uint32_t b0 = d->reg[R_BLDTU00], b1 = d->reg[R_BLDTU01];
    uint32_t arg[3];
    uint32_t out = 0;
    int i, k;

    for (k = 0; k < 3; k++) {
        /* colour and alpha may come from different sources */
        uint32_t rgb = carmine_tu_arg((b0 >> (8 + 8 * k)) & 7,
                                      (b1 >> (8 * k)) & 3, 2,
                                      primary, dst, tex);
        uint32_t a = carmine_tu_arg((b0 >> (12 + 8 * k)) & 7, 0,
                                    (b1 >> (4 + 8 * k)) & 3,
                                    primary, dst, tex);
        arg[k] = (rgb & ~0xffu) | (a & 0xff);
    }
    for (i = 0; i < 3; i++) {
        out |= carmine_tu_func(b0 & 15, carmine_ch(arg[0], i),
                               carmine_ch(arg[1], i), carmine_ch(arg[2], i))
               << (24 - 8 * i);
    }
    out |= carmine_tu_func((b0 >> 4) & 15, arg[0] & 0xff, arg[1] & 0xff,
                           arg[2] & 0xff);
    return out;
}

/* ------------------------------------------------------------------ */
/*  Triangles and lines                                                */
/* ------------------------------------------------------------------ */

static inline float carmine_edge(const CarmineVertex *a,
                                 const CarmineVertex *b, float x, float y)
{
    return (b->x - a->x) * (y - a->y) - (b->y - a->y) * (x - a->x);
}

static inline bool carmine_top_left(const CarmineVertex *a,
                                    const CarmineVertex *b)
{
    return (a->y == b->y && b->x < a->x) || b->y > a->y;
}

static uint32_t carmine_fragment(const float *c)
{
    uint32_t out = 0;
    int i;

    for (i = 0; i < 4; i++) {
        int v = lrintf(c[i]);

        out |= (uint32_t)MAX(0, MIN(v, 255)) << (24 - 8 * i);
    }
    return out;
}

static void carmine_triangle(CarmineDraw *d, const CarmineVertex *v0,
                             const CarmineVertex *v1, const CarmineVertex *v2)
{
    CarmineFrame f;
    uint32_t mdr2 = d->reg[R_MDR2];
    unsigned bm = MDRx_BM(mdr2);
    bool textured = (mdr2 & MDR2_TU0) && (d->vertexset & VA_ST0);
    const CarmineTexture *tex = &d->tex[d->bound[0]];
    float area = carmine_edge(v0, v1, v2->x, v2->y);
    float bias0, bias1, bias2;
    int minx, maxx, miny, maxy, x, y;

    if (area == 0 || isnan(area)) {
        return;
    }
    if (area < 0) {
        const CarmineVertex *t = v1;

        v1 = v2;
        v2 = t;
        area = -area;
    }
    carmine_frame(d, &f, d->reg[R_FBR], d->reg[R_XRES]);
    if (f.bpp == 0) {
        return;
    }
    minx = MAX(f.x0, (int)floorf(MIN(v0->x, MIN(v1->x, v2->x))));
    maxx = MIN(f.x1, (int)ceilf(MAX(v0->x, MAX(v1->x, v2->x))));
    miny = MAX(f.y0, (int)floorf(MIN(v0->y, MIN(v1->y, v2->y))));
    maxy = MIN(f.y1, (int)ceilf(MAX(v0->y, MAX(v1->y, v2->y))));

    /* pixels on a shared edge belong to one triangle only */
    bias0 = carmine_top_left(v1, v2) ? 0 : -1e-4f;
    bias1 = carmine_top_left(v2, v0) ? 0 : -1e-4f;
    bias2 = carmine_top_left(v0, v1) ? 0 : -1e-4f;

    for (y = miny; y <= maxy; y++) {
        for (x = minx; x <= maxx; x++) {
            float px = x + 0.5f, py = y + 0.5f;
            float e0 = carmine_edge(v1, v2, px, py);
            float e1 = carmine_edge(v2, v0, px, py);
            float e2 = carmine_edge(v0, v1, px, py);
            float l0, l1, l2, c[4];
            uint32_t src, dst;
            uint8_t *p;
            int i;

            if (e0 + bias0 < 0 || e1 + bias1 < 0 || e2 + bias2 < 0) {
                continue;
            }
            p = carmine_px(&f, x, y);
            if (!p) {
                continue;
            }
            l0 = e0 / area;
            l1 = e1 / area;
            l2 = e2 / area;
            for (i = 0; i < 4; i++) {
                c[i] = l0 * v0->c[i] + l1 * v1->c[i] + l2 * v2->c[i];
            }
            src = carmine_fragment(c);
            dst = carmine_to_rgba(f.bpp, carmine_load(f.bpp, p));
            if (textured) {
                float s = l0 * v0->s + l1 * v1->s + l2 * v2->s;
                float t = l0 * v0->t + l1 * v1->t + l2 * v2->t;

                src = carmine_texture_unit(d, src, dst,
                                           carmine_texel(d, tex, s, t));
            }
            if (!carmine_alpha_test(d, src & 0xff)) {
                continue;
            }
            src = carmine_blend(d, bm, src, dst, src & 0xff);
            if (f.bpp == 4) {
                stl_le_p(p, (src & f.wmask) | (dst & ~f.wmask));
            } else {
                /* 8/16-bit frames: no colour mask (as carmine_put) */
                carmine_store(f.bpp, p, carmine_from_rgba(f.bpp, src));
            }
        }
    }
}

static void carmine_line(CarmineDraw *d, const CarmineVertex *a,
                         const CarmineVertex *b)
{
    CarmineFrame f;
    unsigned bm = MDRx_BM(d->reg[R_MDR1]);
    float dx = b->x - a->x, dy = b->y - a->y;
    int steps = (int)ceilf(MAX(fabsf(dx), fabsf(dy)));
    int i, k;

    if (isnan(dx) || isnan(dy) || steps > 8192) {
        return;
    }
    carmine_frame(d, &f, d->reg[R_FBR], d->reg[R_XRES]);
    for (i = 0; i <= steps; i++) {
        float t = steps ? (float)i / steps : 0;
        float c[4];
        uint32_t src;

        for (k = 0; k < 4; k++) {
            c[k] = a->c[k] + (b->c[k] - a->c[k]) * t;
        }
        src = carmine_fragment(c);
        carmine_put(d, &f, (int)floorf(a->x + dx * t),
                    (int)floorf(a->y + dy * t), bm, src, src & 0xff);
    }
}

/* ------------------------------------------------------------------ */
/*  Geometry commands                                                  */
/* ------------------------------------------------------------------ */

static inline float carmine_num(uint32_t w, bool fixed)
{
    union { uint32_t u; float f; } v = { .u = w };

    return fixed ? (int32_t)w / 65536.0f : v.f;
}

/* Vertex coordinate and matrix data: 16.16 fixed point or float */
static bool carmine_coord_fixed(CarmineDraw *d)
{
    if (d->gmdr0 & 0x80000000) {
        return (d->idfogl & 7) == 7;
    }
    return ((d->gmdr0 >> 5) & 1) != 0;
}

static unsigned carmine_vertex_words(CarmineDraw *d)
{
    uint32_t a = d->ivaogl;
    bool ubyte = ((d->idfogl >> 4) & 7) == 1;
    unsigned n = 2;

    if (!(d->gmdr0 & 0x80000000)) {
        /* Coral input mode: X, Y, optional Z, colour, S and T */
        bool f = ((d->gmdr0 >> 5) & 7) == 0;
        bool packed = ((d->gmdr0 >> 5) & 7) == 3;

        n = packed ? 1 : 2;
        n += (d->gmdr0 >> 2) & 1;
        n += (d->gmdr0 & 2) ? (f ? 3 : 1) : 0;
        n += (d->gmdr0 & 8) ? 2 : 0;
        return n;
    }
    n += !!(a & VA_Z) + !!(a & VA_W);
    if (ubyte) {
        n += (a & (VA_FC | VA_FA)) ? 1 : 0;
        n += (a & (VA_BC | VA_BA)) ? 1 : 0;
    } else {
        n += ((a & VA_FC) ? 3 : 0) + !!(a & VA_FA);
        n += ((a & VA_BC) ? 3 : 0) + !!(a & VA_BA);
    }
    n += ((a & VA_ST0) ? 2 : 0) + !!(a & VA_Q0);
    n += ((a & VA_ST1) ? 2 : 0) + !!(a & VA_Q1);
    n += ((a & VA_N) ? 3 : 0) + !!(a & VA_FOG);
    return n;
}

static void carmine_emit(CarmineDraw *d, const CarmineVertex *nv)
{
    unsigned prim = d->prim & 0x0f;     /* with or without clipping */
    unsigned n = d->nv++;

    switch (prim) {
    case 0x0:   /* points */
        carmine_line(d, nv, nv);
        break;
    case 0x1:   /* independent lines */
        if (n & 1) {
            carmine_line(d, &d->v[0], nv);
        } else {
            d->v[0] = *nv;
        }
        break;
    case 0x5:   /* line strip */
        if (n) {
            carmine_line(d, &d->v[0], nv);
        }
        d->v[0] = *nv;
        break;
    case 0x3:   /* independent triangles */
        if (n % 3 == 2) {
            carmine_triangle(d, &d->v[0], &d->v[1], nv);
        } else {
            d->v[n % 3] = *nv;
        }
        break;
    case 0x7:   /* triangle strip */
    case 0x9:   /* quad strip */
        if (n >= 2) {
            carmine_triangle(d, &d->v[0], &d->v[1], nv);
        }
        d->v[0] = d->v[1];
        d->v[1] = *nv;
        break;
    case 0x4:   /* independent quads: a fan of four */
        if (n % 4 == 0) {
            d->v[0] = *nv;
        } else {
            if (n % 4 >= 2) {
                carmine_triangle(d, &d->v[0], &d->v[1], nv);
            }
            d->v[1] = *nv;
        }
        break;
    default:    /* polygon, triangle fan */
        if (n == 0) {
            d->v[0] = *nv;
        } else {
            if (n >= 2) {
                carmine_triangle(d, &d->v[0], &d->v[1], nv);
            }
            d->v[1] = *nv;
        }
        break;
    }
}

static void carmine_vertex(CarmineDraw *d, const uint32_t *p)
{
    bool fixed = carmine_coord_fixed(d);
    uint32_t a = d->ivaogl;
    float in[4] = { 0, 0, 0, 1 };
    float clip[4];
    CarmineVertex v = { 0 };
    int i;

    /* without a colour in the vertex: foreground colour, constant alpha */
    for (i = 0; i < 3; i++) {
        v.c[i] = carmine_ch(d->fc, i);
    }
    v.c[3] = d->reg[R_ALF] & 0xff;

    if (!(d->gmdr0 & 0x80000000)) {
        unsigned fmt = (d->gmdr0 >> 5) & 7;

        if (fmt == 3) {
            in[0] = (int16_t)(*p & 0xffff);
            in[1] = (int16_t)(*p >> 16);
            p++;
        } else {
            in[0] = carmine_num(*p++, fmt == 1);
            in[1] = carmine_num(*p++, fmt == 1);
        }
        if (d->gmdr0 & 4) {
            in[2] = carmine_num(*p++, fmt != 0);
        }
        if (d->gmdr0 & 2) {
            if (fmt == 0) {
                v.c[0] = carmine_num(p[0], false) * 255;
                v.c[1] = carmine_num(p[1], false) * 255;
                v.c[2] = carmine_num(p[2], false) * 255;
                p += 3;
            } else {
                /* A, R, G, B bytes */
                v.c[0] = (*p >> 16) & 0xff;
                v.c[1] = (*p >> 8) & 0xff;
                v.c[2] = *p & 0xff;
                v.c[3] = *p >> 24;
                p++;
            }
        }
        if (d->gmdr0 & 8) {
            v.s = carmine_num(*p++, fmt != 0);
            v.t = carmine_num(*p++, fmt != 0);
        }
    } else {
        unsigned dfc = (d->idfogl >> 4) & 7;
        bool tfixed = ((d->idfogl >> 8) & 7) == 7;

        in[0] = carmine_num(*p++, fixed);
        in[1] = carmine_num(*p++, fixed);
        if (a & VA_Z) {
            in[2] = carmine_num(*p++, fixed);
        }
        if (a & VA_W) {
            in[3] = carmine_num(*p++, fixed);
        }
        if (dfc == 1) {
            /* one word: R, G, B, A bytes */
            if (a & (VA_FC | VA_FA)) {
                if (a & VA_FC) {
                    for (i = 0; i < 3; i++) {
                        v.c[i] = carmine_ch(*p, i);
                    }
                }
                if (a & VA_FA) {
                    v.c[3] = *p & 0xff;
                }
                p++;
            }
        } else {
            if (a & VA_FC) {
                for (i = 0; i < 3; i++) {
                    v.c[i] = carmine_num(*p++, dfc == 7) * 255;
                }
            }
            if (a & VA_FA) {
                v.c[3] = carmine_num(*p++, dfc == 7) * 255;
            }
        }
        if (a & VA_ST0) {
            v.s = carmine_num(*p++, tfixed);
            v.t = carmine_num(*p++, tfixed);
        }
    }

    for (i = 0; i < 4; i++) {
        clip[i] = d->mvp[i][0] * in[0] + d->mvp[i][1] * in[1] +
                  d->mvp[i][2] * in[2] + d->mvp[i][3] * in[3];
    }
    v.w = clip[3];
    if ((d->matrixset & MATRIXSET_PROJ) && clip[3] != 0 && clip[3] != 1) {
        clip[0] /= clip[3];
        clip[1] /= clip[3];
    }
    v.x = clip[0] * d->vp_xs + d->vp_xo;
    v.y = clip[1] * d->vp_ys + d->vp_yo;
    /*
     * Crude near-plane cull.  We do not clip primitives against the view
     * volume, so a vertex at or just in front of the eye (w at or near 0)
     * survives the perspective divide as a point at a near-infinite screen
     * coordinate.  The rasteriser clamps the triangle's bounding box to the
     * frame, but the box then spans almost the whole frame, so a handful of
     * such triangles cost millions of edge tests each and can wedge the
     * synchronous render path long enough for the display watchdog to reset
     * the head unit.  w for genuinely visible geometry is ~1 here (the map's
     * w is cleanly bimodal: ~0 or ~1), so discarding w below a small epsilon
     * drops only near-plane slivers that are off-frame anyway.
     *
     * Diagnostic hooks: CARMINE_NEARCULL overrides the epsilon (set 0 to keep
     * near-plane geometry), CARMINE_TRICOUNT=1 prints a 1 Hz tally of vertex
     * fates so motion vs idle can be compared live.
     */
    {
        static int diag_init;
        static float nearcull;
        static int tricount;

        if (!diag_init) {
            const char *e = getenv("CARMINE_NEARCULL");
            nearcull = e ? (float)atof(e) : 0.0625f;
            tricount = getenv("CARMINE_TRICOUNT") != NULL;
            diag_init = 1;
        }
        if (tricount) {
            static unsigned long long tot, behind, nearp, onscr, offscr;
            static time_t last;
            bool proj = (d->matrixset & MATRIXSET_PROJ) != 0;
            float fw = d->reg[R_XRES] ? (float)d->reg[R_XRES] : 1584.0f;
            time_t now;

            tot++;
            if (proj && v.w <= 0.0f) {
                behind++;
            } else if (proj && v.w <= nearcull) {
                nearp++;
            } else if (v.x >= 0 && v.x < fw && v.y >= 0 && v.y < 1200.0f) {
                onscr++;
            } else {
                offscr++;
            }
            now = time(NULL);
            if (now != last) {
                last = now;
                fprintf(stderr, "[TRI] total=%llu behind=%llu near=%llu "
                        "onscreen=%llu offscreen=%llu\n",
                        tot, behind, nearp, onscr, offscr);
            }
        }
        if ((d->matrixset & MATRIXSET_PROJ) && v.w <= nearcull) {
            v.x = v.y = NAN;
        }
    }
    carmine_emit(d, &v);
}

static void carmine_load_mvp(CarmineDraw *d, const uint32_t *p, bool colrow)
{
    bool fixed = carmine_coord_fixed(d);
    int i;

    for (i = 0; i < 16; i++) {
        float f = carmine_num(p[i], fixed);

        /*
         * Both SetMatrix variants (cmd 0 and cmd 1) deliver the matrix in
         * column-major order on this hardware.  Every matrix observed in the
         * display stream - identity, 2D scale/translate, and the navigation
         * map's rotated/projected transforms - yields a clean [0 0 0 1]
         * w-row only when read column-major.  Reading cmd 1 row-major (as the
         * "colrow" flag once implied) transposes the rotation block into the
         * w-row, so the map's vertices come out with w <= 0 and are wrongly
         * discarded as "behind the eye" (see carmine_vertex), leaving the map
         * layer empty.  cmd 0 was already column-major, so UI rendering is
         * unchanged.
         */
        d->mvp[i % 4][i / 4] = f;           /* m00 m10 m20 m30 m01 ... */
    }
    (void)colrow;
}

/* ------------------------------------------------------------------ */
/*  The interpreter                                                    */
/* ------------------------------------------------------------------ */

void carmine_draw_set_reg(CarmineDraw *d, unsigned index, uint32_t val)
{
    if (index >= R_COUNT) {
        return;
    }
    d->reg[index] = val;
    if (index == R_FC || index == R_BC) {
        /* given as ARGB unless MDR0.CO says RGBA */
        uint32_t c = (d->reg[R_MDR0] & MDR0_CO) ? val
                                                 : (val << 8) | (val >> 24);
        if (index == R_FC) {
            d->fc = c;
        } else {
            d->bc = c;
        }
    }
}

uint32_t carmine_draw_reg(CarmineDraw *d, unsigned index)
{
    return index < R_COUNT ? d->reg[index] : 0;
}

/* Words a command occupies, header included; 0 if the type is unknown */
static unsigned carmine_cmd_words(CarmineDraw *d, const uint32_t *w,
                                  uint32_t left)
{
    uint32_t h = w[0];
    unsigned type = h >> 24, cmd = (h >> 16) & 0xff;

    switch (type) {
    /* rendering */
    case 0xf1: return 1 + cmd;                      /* SetRegister */
    case 0xf0: return 1;                            /* Draw: flush */
    case 0x09: return 3;                            /* DrawRectP */
    case 0x1e: return 4;                            /* DrawRectAlphaMapP */
    case 0x0b: return 3 + (h & 0xffff);             /* DrawBitmapP */
    case 0x0d: return 4;                            /* BltCopyP */
    case 0x0f: return 8;                            /* BltCopyAlternateP */
    case 0x1f: return cmd == 1 ? 7 : 8;             /* BltCopyAltAlphaMapP */
    case 0x2d: return 6;
    case 0x2e: return 5;
    case 0x18:                                      /* LoadFirm */
        return cmd == 1 ? 3 : left > 1 ? 2 + 2 * (w[1] & 0xff) : 0;
    case 0x19: return cmd == 0 ? 4 : 3;             /* RegTexture */
    case 0x1a: return 1;                            /* BindTexture */
    case 0x1b: return 1 + 2 * (h & 0xff);           /* SetFog */
    /* geometry */
    case 0x1c: return cmd == 0 ? 4 : 2;             /* SaveRestoreReg */
    case 0x20: case 0x21: case 0x22: case 0x23: case 0x40:
    case 0xe1: case 0xe2: case 0xe3:
        return 1;
    case 0x30: case 0x32: case 0x33:                /* G_Vertex */
        return 1 + carmine_vertex_words(d);
    case 0x34: return 3;                            /* G_IndirectDL */
    case 0x3c: return left > 1 ? 6 + w[1] : 0;      /* G_BitBlt */
    case 0x41: return 5;
    case 0x42: return 3;
    case 0x43: return 17;
    case 0x44: return 5;
    case 0x45: return 3;
    case 0x46: return 2;
    case 0x49: return 5;
    case 0x4a: return 10;
    case 0x60: case 0x64: case 0x68: case 0x96: case 0x98:
        return 1;
    case 0x65: return 3;
    case 0x86: return 5;
    case 0x87: return 12;
    case 0x88: return 5;
    case 0x97: return 2;
    case 0xc0: case 0xc1: case 0xc8: case 0xc9: case 0xcc: case 0xce:
    case 0xd0: case 0xd1:
        return 2;
    case 0xdc: case 0xdd:
        return 1;
    default:
        return 0;
    }
}

bool carmine_draw_list(CarmineDraw *d, const uint32_t *w, uint32_t count)
{
    bool irq = false;
    uint32_t i = 0;

    while (i < count) {
        const uint32_t *p = w + i;
        uint32_t h = p[0];
        unsigned type = h >> 24, cmd = (h >> 16) & 0xff;
        unsigned n = carmine_cmd_words(d, p, count - i);
        unsigned k;

        if (!n || n > count - i) {
            carmine_draw_log(d, n ? "truncated command" : "unknown command",
                             h);
            break;
        }
        switch (type) {
        case 0xf1:
            for (k = 0; k < cmd; k++) {
                carmine_draw_set_reg(d, (h & 0xffff) + k, p[1 + k]);
            }
            break;
        case 0x09:
            if (cmd == 0x41) {
                carmine_fill(d, p[1], p[2]);
            }
            break;
        case 0x0f:
            carmine_copy(d, p[1], p[2], p[3], p[4], p[5], p[6], p[7],
                         NULL, 0, 0, 0);
            break;
        case 0x0d: {
            uint32_t fbr = d->reg[R_FBR], xres = d->reg[R_XRES];

            carmine_copy(d, fbr, xres, p[1], fbr, xres, p[2], p[3],
                         NULL, 0, 0, 0);
            break;
        }
        case 0x1f: {
            uint32_t fbr = d->reg[R_FBR], xres = d->reg[R_XRES];

            if (cmd == 0) {
                /* alpha map from ABR, with its own stride and position */
                uint32_t abr = d->reg[R_ABR] & (d->vram_size - 1);

                carmine_copy(d, p[1], p[2], p[3], fbr, xres, p[6], p[7],
                             d->vram + abr, d->vram_size - abr, p[4], p[5]);
            } else {
                /* alpha map at an address, as wide as the rectangle */
                uint32_t am = p[4] & (d->vram_size - 1);

                carmine_copy(d, p[1], p[2], p[3], fbr, xres, p[5], p[6],
                             d->vram + am, d->vram_size - am,
                             p[6] & 0xffff, 0);
            }
            break;
        }
        case 0x19: {
            CarmineTexture *t = &d->tex[h & 7];

            if (cmd == 0) {
                t->addr = p[1];
                t->size_s = p[2] & 0x1fff;
                t->size_t = (p[2] >> 16) & 0x1fff;
                t->format = p[3];
            } else {
                t->state = p[1];
            }
            break;
        }
        case 0x1a:
            d->bound[(h >> 8) & 1] = h & 7;
            break;
        case 0x21: case 0x22: case 0xe1: case 0xe2:
            d->prim = cmd;
            d->nv = 0;
            break;
        case 0x23: case 0xe3:
            d->prim = 0;
            break;
        case 0x30: case 0x32:
            if (d->prim) {
                carmine_vertex(d, p + 1);
            }
            break;
        case 0x41: {
            bool fixed = carmine_coord_fixed(d);

            d->vp_xs = carmine_num(p[1], fixed);
            d->vp_xo = carmine_num(p[2], fixed);
            d->vp_ys = carmine_num(p[3], fixed);
            d->vp_yo = carmine_num(p[4], fixed);
            break;
        }
        case 0x43:
            carmine_load_mvp(d, p + 1, cmd == 1);
            break;
        case 0x60:
            d->lineset = h & 0xffff;
            break;
        case 0x64:
            d->polyset = h & 0xffff;
            break;
        case 0x68:
            d->vertexset = h & 0xffff;
            break;
        case 0x96:
            d->matrixset = h & 0xffff;
            break;
        case 0xc0:
            if (cmd == 0) {
                d->reg[R_MDR1] = p[1];
            } else if (cmd == 1) {
                d->reg[R_MDR2] = p[1];
            }
            break;
        case 0xc1:
            if (cmd == 0x00) {
                d->gmdr0 = p[1];
            } else if (cmd == 0x80) {
                d->idfogl = p[1];
            } else if (cmd == 0x90) {
                d->ivaogl = p[1];
                d->vertexset = p[1] & 0xffff;
            }
            break;
        case 0xdd:
            irq = true;
            break;
        default:
            /* state this model does not use, or a no-op */
            break;
        }
        i += n;
    }
    return irq;
}

void carmine_draw_reset(CarmineDraw *d)
{
    int i;

    memset(d->reg, 0, sizeof(d->reg));
    d->reg[R_COLMASK] = 0x00ffff0f;
    d->reg[R_MDR5] = 0x00010100;
    d->reg[R_ALF] = 0xff;
    d->fc = d->bc = 0;
    d->gmdr0 = 0;
    d->idfogl = 0x00036db6;
    d->ivaogl = 0;
    d->vertexset = d->polyset = d->lineset = d->matrixset = 0;
    memset(d->mvp, 0, sizeof(d->mvp));
    for (i = 0; i < 4; i++) {
        d->mvp[i][i] = 1;
    }
    d->vp_xs = d->vp_ys = 1;
    d->vp_xo = d->vp_yo = 0;
    memset(d->tex, 0, sizeof(d->tex));
    d->bound[0] = d->bound[1] = 0;
    d->prim = 0;
    d->nv = 0;
}

CarmineDraw *carmine_draw_new(uint8_t *vram, uint32_t vram_size)
{
    CarmineDraw *d = g_new0(CarmineDraw, 1);

    d->vram = vram;
    d->vram_size = vram_size;
    carmine_draw_reset(d);
    return d;
}
