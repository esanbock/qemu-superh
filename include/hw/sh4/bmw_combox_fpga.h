/*
 * BMW Combox board FPGA (PCI 10EE:B019)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SH4_BMW_COMBOX_FPGA_H
#define HW_SH4_BMW_COMBOX_FPGA_H

#include "hw/pci/pci.h"

#define TYPE_COMBOX_FPGA "combox-fpga"

/*
 * Interrupt inputs are the device's unnamed GPIO lines 0..14; line n is
 * presented to the CPU as IRL code n (QNX interrupt vector n).
 */
#define COMBOX_FPGA_NR_IRQS     15
#define COMBOX_FPGA_IRQ_ETH     2   /* "setirq -s 3 -f 0 -i 2", pci-combox.cfg */
#define COMBOX_FPGA_IRQ_PCI     4   /* slots 0 and 2 */
#define COMBOX_FPGA_IRQ_MLB     8   /* dev-mlb, as on the CIC */
#define COMBOX_FPGA_IRQ_SPI     9   /* devc-spi -A0x540000, interrupt 9 */

/* Firmware-style BAR0 placement and the IRL output (level = code + 1). */
void combox_fpga_setup(PCIDevice *dev, uint32_t bar0, qemu_irq irl);

#endif
