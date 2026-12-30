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

#include "ac_dma.h"
#include "ac_key.h"
#include "b67.h"
#include "main.h"
#include "txrec.h"

/* The words, in halfwords: 4 by the group key's index, then the rows' */
#define B67_AC_SH_KEYW_PTR	0x0030
#define B67_AC_KEYW_ROWS	4

/* The address of the rows' second word each, in halfwords */
#define B67_AC_SH_ROWW_PTR	0x002e
#define B67_AC_ROWW_BEAM	0x1000	/* On each row of a beamformee */
#define B67_AC_ROWW_BEAM_SLOT	GENMASK(7, 4)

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
 * The station's beam slot, in the word of its key's row. The firmware's
 * second beamformee has slot 1 in it (trace of 10.28.2).
 */
void b67_ac_key_beam(struct b67_wl *wl, const struct ieee80211_sta *sta,
		     const struct ieee80211_key_conf *key)
{
	const struct b67_ac_sta *s = (const void *)sta->drv_priv;
	u16 word = b67_shm_read16(wl, B67_SHM_SHARED, B67_AC_SH_ROWW_PTR) +
		   B67_AC_KEY_SLOT(key->hw_key_idx);

	b67_shm_write16(wl, B67_SHM_SHARED, 2 * word, !s->beam ? 0 :
			B67_AC_ROWW_BEAM |
			FIELD_PREP(B67_AC_ROWW_BEAM_SLOT, s->beam - 1));
}

/* The row that a station's last key left */
static void b67_ac_key_forget(struct b67_wl *wl, const u8 *addr)
{
	unsigned int slot;

	for (slot = 0; slot < B67_AC_KEY_SLOTS; slot++)
		if (b67_shm_read32(wl, B67_SHM_RCMTA, 2 * slot) ==
		    get_unaligned_le32(addr) &&
		    (u16)b67_shm_read32(wl, B67_SHM_RCMTA, 2 * slot + 1) ==
		    get_unaligned_le16(addr + 4))
			b67_amt_write(wl, slot, NULL, 0);
}

/* At a down: the core's reset leaves the key table as it is */
void b67_ac_key_wipe(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < B67_AC_KEYS * B67_SEC_KEYSIZE / sizeof(u32); i++)
		b67_shm_write32(wl, B67_SHM_KEY, i, 0);
	bitmap_zero(wl->rx_keys, B67_RX_KEYS);
}

/*
 * 1 leaves the key to mac80211: an access point's group keys, TKIP group keys
 * and those for management frames. A pairwise key that the chip does not take
 * is an error, and the station's join fails.
 *
 * The slot is the free one that was given out longest ago, as iwlwifi's
 * iwl_mvm_set_fw_key_idx(). A slot is not free while a frame in a FIFO needs
 * its old key: the core would encrypt it with the new one, and its packet
 * number would come twice with that key.
 */
int b67_ac_key_set(struct b67_wl *wl, struct b67_ac_dma *dma,
		   const struct ieee80211_vif *vif,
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
		if (!test_bit(B67_AC_KEY_ENTRY(slot), wl->rx_keys) &&
		    !b67_ac_dma_key_queued(dma, B67_AC_KEY_ENTRY(slot)))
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
	if (pairwise) {
		b67_ac_key_forget(wl, sta->addr);
		b67_amt_write(wl, slot, sta->addr, B67_AMT_F_KEY);
		b67_ac_key_beam(wl, sta, key);
	}

	key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV |
		      IEEE80211_KEY_FLAG_SW_MGMT_TX;
	return 0;
}

/*
 * The key stays in the table for the frames still in the rings. A station's
 * row and word stay too, until its next key or the slot's: the A-MPDUs that
 * it goes on sending would come without a key, and can stop receive FIFO 2.
 * Without the bit in rx_keys no frame counts as decrypted.
 */
void b67_ac_key_clear(struct b67_wl *wl, const struct ieee80211_key_conf *key)
{
	clear_bit(key->hw_key_idx, wl->rx_keys);
	if (!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE))
		b67_ac_key_word(wl, key, 0);
}
