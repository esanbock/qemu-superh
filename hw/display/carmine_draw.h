/*
 * Fujitsu MB86297 "Carmine" drawing engine: display list interpreter
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_CARMINE_DRAW_H
#define HW_DISPLAY_CARMINE_DRAW_H

typedef struct CarmineDraw CarmineDraw;

/* vram: the chip's video memory, which all addresses in a list refer to */
CarmineDraw *carmine_draw_new(uint8_t *vram, uint32_t vram_size);
void carmine_draw_reset(CarmineDraw *d);

/*
 * Execute <count> display list words (host byte order).  Returns true if
 * the list contained a G_Interrupt.
 */
bool carmine_draw_list(CarmineDraw *d, const uint32_t *w, uint32_t count);

/* Rendering engine register <index> (the address SetRegister uses) */
uint32_t carmine_draw_reg(CarmineDraw *d, unsigned index);
void carmine_draw_set_reg(CarmineDraw *d, unsigned index, uint32_t val);

#endif
