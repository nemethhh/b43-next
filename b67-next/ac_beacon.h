/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_BEACON_H_
#define B67_AC_BEACON_H_

#include <linux/types.h>

struct b67_wl;
struct ieee80211_bss_conf;
struct ieee80211_vif;

bool b67_ac_beacon_update(struct b67_wl *wl, struct ieee80211_vif *vif);
bool b67_ac_beacon_dtim_next(struct b67_wl *wl);
void b67_ac_beacon_chan(struct b67_wl *wl);
void b67_ac_bss_start(struct b67_wl *wl,
		      const struct ieee80211_bss_conf *conf);
void b67_ac_bss_stop(struct b67_wl *wl);

#endif /* B67_AC_BEACON_H_ */
