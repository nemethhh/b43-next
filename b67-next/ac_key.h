/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_KEY_H_
#define B67_AC_KEY_H_

/* The entries that the RX status can name (B67_AC_RXS1_KEY) */
#define B67_AC_KEYS	64

/*
 * A slot is a row and two entries, as rev 130's B67_KEY_STA(), up to the last
 * entry that the RX status can name
 */
#define B67_AC_KEY_ENTRY(slot)	(8 + 2 * (slot))
#define B67_AC_KEY_SLOT(entry)	(((entry) - 8) / 2)
#define B67_AC_KEY_SLOTS	B67_AC_KEY_SLOT(B67_AC_KEYS)

/* One slot stays free: a new key takes another one than the last */
#define B67_AC_STAS		(B67_AC_KEY_SLOTS - 1)

struct b67_ac_dma;
struct b67_wl;
struct ieee80211_key_conf;
struct ieee80211_sta;
struct ieee80211_vif;

int b67_ac_key_set(struct b67_wl *wl, struct b67_ac_dma *dma,
		   const struct ieee80211_vif *vif,
		   const struct ieee80211_sta *sta,
		   struct ieee80211_key_conf *key);
void b67_ac_key_beam(struct b67_wl *wl, const struct ieee80211_sta *sta,
		     const struct ieee80211_key_conf *key);
void b67_ac_key_wipe(struct b67_wl *wl);
void b67_ac_key_clear(struct b67_wl *wl, const struct ieee80211_key_conf *key);

#endif /* B67_AC_KEY_H_ */
