/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_H_
#define B67_AC_H_

#include <linux/types.h>

struct b67_chip;
struct b67_wl;
struct bcmn_device;

/* The probe and remove of a chip with the AC-PHY (ac.c) */
int b67_ac_probe(struct bcmn_device *core, const struct b67_chip *chip);
void b67_ac_remove(struct bcmn_device *core);
void b67_ac_ps_kick(struct b67_wl *wl);
void b67_ac_tx_pull(struct b67_wl *wl, u8 ac);
bool b67_ac_tx_160(struct b67_wl *wl);
void b67_ac_rx_beacon(struct b67_wl *wl, const u8 *bssid);
void b67_ac_radar_found(struct b67_wl *wl);

#endif /* B67_AC_H_ */
