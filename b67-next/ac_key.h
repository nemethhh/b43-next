/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_KEY_H_
#define B67_AC_KEY_H_

/* The entries that the RX status can name (B67_AC_RXS1_KEY) */
#define B67_AC_KEYS	64

struct b67_wl;
struct ieee80211_key_conf;
struct ieee80211_sta;
struct ieee80211_vif;

int b67_ac_key_set(struct b67_wl *wl, const struct ieee80211_vif *vif,
		   const struct ieee80211_sta *sta,
		   struct ieee80211_key_conf *key);
void b67_ac_key_clear(struct b67_wl *wl, const struct ieee80211_key_conf *key);

#endif /* B67_AC_KEY_H_ */
