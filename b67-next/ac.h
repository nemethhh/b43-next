/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_H_
#define B67_AC_H_

#include <linux/types.h>

#define B67_AC_RING_SIZE	4096	/* 256 DMA64 descriptors */

struct b67_chip;
struct b67_wl;
struct bcmn_device;

/* The probe and remove of a chip with the AC-PHY (ac.c) */
int b67_ac_probe(struct bcmn_device *core, const struct b67_chip *chip);
void b67_ac_remove(struct bcmn_device *core);

u64 b67_ac_bus_addr(struct b67_wl *wl, dma_addr_t dma);

#endif /* B67_AC_H_ */
