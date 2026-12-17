/*
 * BMW CIC video DSP (TI TMS320DM642 on PCI): the PCI side only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SH4_BMW_CIC_DM642_H
#define HW_SH4_BMW_CIC_DM642_H

#include "hw/pci/pci.h"

#define TYPE_CIC_DM642 "bmw-cic-dm642"

typedef struct CICDm642State CICDm642State;

/* Firmware-style BAR0/BAR1 placement and the interrupt output. */
void cic_dm642_setup(PCIDevice *dev, uint32_t bar0, uint32_t bar1,
                     qemu_irq irq);

uint32_t cic_dm642_mem_read(CICDm642State *s, uint32_t addr, unsigned size);
void cic_dm642_mem_write(CICDm642State *s, uint32_t addr, uint32_t val,
                         unsigned size);
void cic_dm642_raise_host_irq(CICDm642State *s);

/*
 * The picture on the DSP's video port (opaque: the device), in the form
 * the graphics chip's capture input takes it: see carmine_set_video_source().
 */
bool cic_dm642_video_frame(void *opaque, const uint8_t **frame, int *width,
                           int *height);

#endif
