/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_BEACON_H_
#define B67_AC_BEACON_H_

#include <linux/types.h>
#include <net/mac80211.h>

/* APs at a time. More than one only with ac_mbss */
#define B67_AC_BSSES	4
/*
 * Of the microcode's mode for several BSSes: places for templates and names. A
 * BSS's place is the low bits of its address. The addresses are the same in
 * all other bits.
 */
#define B67_AC_PLACES	8

struct b67_wl;

/* What the mode changes, as it was with one BSS */
struct b67_ac_mbss {
	u16 pretbtt;
	u16 pretbtt_shm;
};

static inline unsigned int b67_ac_place(const struct ieee80211_vif *vif)
{
	return vif->addr[ETH_ALEN - 1] % B67_AC_PLACES;
}

bool b67_ac_beacon_update(struct b67_wl *wl, struct ieee80211_vif *vif);
bool b67_ac_beacon_dtim_next(struct b67_wl *wl);
void b67_ac_beacon_chan(struct b67_wl *wl,
			const struct ieee80211_bss_conf *conf);
void b67_ac_beacon_tsf(struct b67_wl *wl, const struct ieee80211_bss_conf *conf,
		       bool joined);
void b67_ac_bss_start(struct b67_wl *wl,
		      const struct ieee80211_bss_conf *conf,
		      bool joined);
void b67_ac_bss_stop(struct b67_wl *wl);
void b67_ac_mbss_no_probe_resp(struct b67_wl *wl);
int b67_ac_mbss_start(struct b67_wl *wl, struct b67_ac_mbss *m);
int b67_ac_mbss_stop(struct b67_wl *wl, const struct b67_ac_mbss *m);
void b67_ac_mbss_addr(struct b67_wl *wl, const struct ieee80211_vif *vif);
int b67_ac_mbss_add(struct b67_wl *wl, const struct ieee80211_vif *vif,
		    bool two);
int b67_ac_mbss_del(struct b67_wl *wl, const struct ieee80211_vif *vif,
		    unsigned int left);
void b67_ac_mbss_cookie(struct b67_wl *wl, unsigned int place, u16 id);
void b67_ac_mbss_cookies_clear(struct b67_wl *wl, unsigned long places);
void b67_ac_mbss_groups(struct b67_wl *wl, u16 places);
void b67_ac_mbss_beacons(struct b67_wl *wl, struct ieee80211_vif *const *aps);

#endif /* B67_AC_BEACON_H_ */
