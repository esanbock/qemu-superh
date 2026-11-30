/*
 * BMW CIC board FPGA (PCI 10EE:7534)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SH4_BMW_CIC_FPGA_H
#define HW_SH4_BMW_CIC_FPGA_H

#include "hw/pci/pci.h"
#include "system/blockdev.h"

#define TYPE_CIC_FPGA "cic-fpga"

/*
 * Interrupt inputs are the device's unnamed GPIO lines 0..14; line n is
 * presented to the CPU as IRL code n (QNX interrupt vector n).
 */
#define CIC_FPGA_NR_IRQS    15
#define CIC_FPGA_IRQ_CARMINE    4
#define CIC_FPGA_IRQ_ETH        2

/* Firmware-style BAR0 placement and the IRL output (level = code + 1). */
void cic_fpga_setup(PCIDevice *dev, uint32_t bar0, qemu_irq irl);

/*
 * After realize: the hard disk (slave on the second IDE interface) and
 * the DVD drive (master on the first).  Either may be NULL.
 */
void cic_fpga_attach_drives(PCIDevice *dev, DriveInfo *hd, DriveInfo *dvd);

#endif
