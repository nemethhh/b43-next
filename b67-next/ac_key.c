// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The CCMP keys of the BCM4366c0 (802.11 core rev 65), docs/b67-4366c0.md. The
 * key table is rev 130's. A frame's TX header names its entry. To receive, a
 * word in shared memory names the entry of each row of the address match table,
 * and that of each group key.
 *
 * An access point's group frames are mac80211's to encrypt: they wait for a
 * DTIM beacon, maybe longer than the key is there.
 */

#include <linux/bitfield.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac_key.h"
#include "b67.h"
#include "main.h"
#include "txrec.h"

/* The words, in halfwords: 4 by the group key's index, then the rows' */
#define B67_AC_SH_KEYW_PTR	0x0030
#define B67_AC_KEYW_ROWS	4

/*
 * A slot is a row and two entries, as rev 130's B67_KEY_STA(), up to the last
 * entry that the RX status can name
 */
#define B67_AC_KEY_ENTRY(slot)	(8 + 2 * (slot))
#define B67_AC_KEY_SLOT(entry)	(((entry) - 8) / 2)
#define B67_AC_KEY_SLOTS	B67_AC_KEY_SLOT(B67_AC_KEYS)

static void b67_ac_key_word(struct b67_wl *wl,
			    const struct ieee80211_key_conf *key, u16 word)
{
	u16 i = b67_shm_read16(wl, B67_SHM_SHARED, B67_AC_SH_KEYW_PTR);

	if (key->flags & IEEE80211_KEY_FLAG_PAIRWISE)
		i += B67_AC_KEYW_ROWS + B67_AC_KEY_SLOT(key->hw_key_idx);
	else
		i += key->keyidx;
	b67_shm_write16(wl, B67_SHM_SHARED, 2 * i, word);
}

/*
 * 1 leaves the key to mac80211: an access point's group keys, TKIP group keys
 * and those for management frames. A pairwise key that the chip does not take
 * is an error, and the station's join fails.
 * A new key gets another slot than the last one: the core would encrypt the
 * frames still in the rings with the new key and their old packet numbers.
 */
int b67_ac_key_set(struct b67_wl *wl, const struct ieee80211_vif *vif,
		   const struct ieee80211_sta *sta,
		   struct ieee80211_key_conf *key)
{
	bool pairwise = key->flags & IEEE80211_KEY_FLAG_PAIRWISE;
	unsigned int i, slot, entry;

	if (!pairwise && (key->cipher != WLAN_CIPHER_SUITE_CCMP ||
			  vif->type == NL80211_IFTYPE_AP))
		return 1;
	if (key->cipher != WLAN_CIPHER_SUITE_CCMP)
		return -EOPNOTSUPP;
	for (i = 1; i <= B67_AC_KEY_SLOTS; i++) {
		slot = (wl->rx_key_last + i) % B67_AC_KEY_SLOTS;
		if (!test_bit(B67_AC_KEY_ENTRY(slot), wl->rx_keys))
			break;
	}
	if (i > B67_AC_KEY_SLOTS)
		return -ENOSPC;
	wl->rx_key_last = slot;
	entry = B67_AC_KEY_ENTRY(slot);

	for (i = 0; i < B67_SEC_KEYSIZE; i += sizeof(u32))
		b67_shm_write32(wl, B67_SHM_KEY,
				(entry * B67_SEC_KEYSIZE + i) / sizeof(u32),
				get_unaligned_le32(&key->key[i]));
	key->hw_key_idx = entry;
	b67_ac_key_word(wl, key, FIELD_PREP(B67_KEYW_ENTRY, entry) |
			FIELD_PREP(B67_KEYW_ALGO, B67_KEYW_ALGO_CCMP));
	set_bit(entry, wl->rx_keys);
	if (pairwise)
		b67_amt_write(wl, slot, sta->addr, B67_AMT_F_KEY);

	key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV |
		      IEEE80211_KEY_FLAG_SW_MGMT_TX;
	return 0;
}

/* The key itself stays in the table, for the frames still in the rings */
void b67_ac_key_clear(struct b67_wl *wl, const struct ieee80211_key_conf *key)
{
	if (key->flags & IEEE80211_KEY_FLAG_PAIRWISE)
		b67_amt_write(wl, B67_AC_KEY_SLOT(key->hw_key_idx), NULL, 0);
	clear_bit(key->hw_key_idx, wl->rx_keys);
	b67_ac_key_word(wl, key, 0);
}
