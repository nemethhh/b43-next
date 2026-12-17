/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PLCP_H_
#define B67_PLCP_H_

#include <linux/bits.h>
#include <linux/types.h>
#include <net/ieee80211_radiotap.h>
#include <net/mac80211.h>

/* The PHY area of an RX buffer: the SIG fields of the PPDU */
#define B67_PHY_LEN			14

/*
 * The SIG fields, of IEEE 802.11: as plcp.c reads them, and as the entries of
 * the TX records set them. HT-SIG: HT-SIG1 from bit 0, HT-SIG2 from bit 24
 */
#define B67_HT_MCS			GENMASK_ULL(6, 0)
#define B67_HT_BW_40			BIT_ULL(7)
#define B67_HT_LENGTH			GENMASK_ULL(23, 8)
#define B67_HT_SMOOTHING		BIT_ULL(24)
#define B67_HT_NOT_SOUNDING		BIT_ULL(25)
#define B67_HT_RESERVED			BIT_ULL(26)
#define B67_HT_AGGREGATION		BIT_ULL(27)
#define B67_HT_STBC			GENMASK_ULL(29, 28)
#define B67_HT_LDPC			BIT_ULL(30)
#define B67_HT_SHORT_GI			BIT_ULL(31)
#define B67_HT_TAIL			GENMASK_ULL(47, 42)

/* VHT-SIG-A of an SU PPDU: A1 from bit 0, A2 from bit 24 */
#define B67_VHT_BW			GENMASK_ULL(1, 0)
#define B67_VHT_RESERVED1		BIT_ULL(2)
#define B67_VHT_STBC			BIT_ULL(3)
#define B67_VHT_GROUP			GENMASK_ULL(9, 4)
#define B67_VHT_NSTS			GENMASK_ULL(12, 10)
#define B67_VHT_PAID			GENMASK_ULL(21, 13)
#define B67_VHT_TXOP_PS_NOT_ALLOWED	BIT_ULL(22)
#define B67_VHT_RESERVED2		BIT_ULL(23)
#define B67_VHT_SHORT_GI		BIT_ULL(24)
#define B67_VHT_LDPC			BIT_ULL(26)
#define B67_VHT_MCS			GENMASK_ULL(31, 28)
#define B67_VHT_RESERVED3		BIT_ULL(33)
#define B67_VHT_TAIL			GENMASK_ULL(47, 42)

/* The CRC of a SIG is over the bits before it */
#define B67_HT_VHT_CRC_OFS		34
#define B67_HT_VHT_CRC			GENMASK_ULL(41, 34)
#define B67_HE_CRC_OFS			42	/* The low 4 bits of it */
#define B67_HE_CRC			GENMASK_ULL(45, 42)

/* HE-SIG-A of an HE SU PPDU: A1 from bit 0, A2 from bit 26 */
#define B67_HE_SU_FORMAT		BIT_ULL(0)
#define B67_HE_SU_BEAM_CHANGE		BIT_ULL(1)
#define B67_HE_SU_UL			BIT_ULL(2)
#define B67_HE_SU_MCS			GENMASK_ULL(6, 3)
#define B67_HE_SU_DCM			BIT_ULL(7)
#define B67_HE_SU_BSS_COLOR		GENMASK_ULL(13, 8)
#define B67_HE_SU_RESERVED1		BIT_ULL(14)
#define B67_HE_SU_SPTL_REUSE		GENMASK_ULL(18, 15)
#define B67_HE_SU_BW			GENMASK_ULL(20, 19)
#define B67_HE_SU_GI_LTF		GENMASK_ULL(22, 21)
#define B67_HE_SU_NSTS			GENMASK_ULL(25, 23)
#define B67_HE_SU_NSTS_DOPPLER		GENMASK_ULL(24, 23)
#define B67_HE_SU_MIDAMBLE		BIT_ULL(25)
#define B67_HE_SU_TXOP			GENMASK_ULL(32, 26)
#define B67_HE_SU_LDPC			BIT_ULL(33)
#define B67_HE_SU_LDPC_XSYMSEG		BIT_ULL(34)
#define B67_HE_SU_STBC			BIT_ULL(35)
#define B67_HE_SU_TXBF			BIT_ULL(36)
#define B67_HE_SU_PRE_FEC_PAD		GENMASK_ULL(38, 37)
#define B67_HE_SU_PE_DISAMBIG		BIT_ULL(39)
#define B67_HE_SU_RESERVED2		BIT_ULL(40)
#define B67_HE_SU_DOPPLER		BIT_ULL(41)
#define B67_HE_SU_TAIL			GENMASK_ULL(51, 46)

/*
 * Of a trigger frame [std]: its Common Info, bits 39:0 of it, and its User
 * Info, bits 31:12 of it, as the microcode's per-user TX status of a trigger
 * has them (ofdma-ul.md 9.2.1, 9.3 [M]). The trigger's Doppler bit is not in
 * them: the AP announces no Doppler (ofdma-ul.md 3 [M]), so the HE-LTF symbols
 * are read without it. AID12 and the target RSSI are not here.
 */
#define B67_TRIG_CI_TYPE		GENMASK_ULL(3, 0)
#define B67_TRIG_CI_UL_LENGTH		GENMASK_ULL(15, 4)
#define B67_TRIG_CI_MORE_TF		BIT_ULL(16)
#define B67_TRIG_CI_CS			BIT_ULL(17)
#define B67_TRIG_CI_UL_BW		GENMASK_ULL(19, 18)
#define B67_TRIG_CI_GI_LTF		GENMASK_ULL(21, 20)
#define B67_TRIG_CI_MU_MIMO_LTF		BIT_ULL(22)
#define B67_TRIG_CI_NLTF		GENMASK_ULL(25, 23)
#define B67_TRIG_CI_STBC		BIT_ULL(26)
#define B67_TRIG_CI_LDPC_XSYMSEG	BIT_ULL(27)
#define B67_TRIG_CI_AP_TX_POWER		GENMASK_ULL(33, 28)
#define B67_TRIG_CI_PRE_FEC_PAD		GENMASK_ULL(35, 34)
#define B67_TRIG_CI_PE_DISAMBIG		BIT_ULL(36)
#define B67_TRIG_UI_RU_SEC80		BIT(12)
#define B67_TRIG_UI_RU			GENMASK(19, 13)
#define B67_TRIG_UI_LDPC		BIT(20)
#define B67_TRIG_UI_MCS			GENMASK(24, 21)
#define B67_TRIG_UI_DCM			BIT(25)
#define B67_TRIG_UI_SS_START		GENMASK(28, 26)
#define B67_TRIG_UI_NSS			GENMASK(31, 29)	/* Streams - 1 */

/*
 * The index of a legacy OFDM rate among them, from 6 Mbit/s on, by bits 2:0 of
 * its L-SIG RATE code, whose bit 3 is always set
 */
extern const u8 b67_ofdm_idx[8];

enum b67_ppdu {
	B67_PPDU_OTHER,			/* Not decoded */
	B67_PPDU_CCK,
	B67_PPDU_LEGACY,
	B67_PPDU_HT,
	B67_PPDU_VHT_SU,
	B67_PPDU_HE_SU,
	B67_PPDU_HE_TB,			/* Of the format alone */
	B67_PPDUS
};

/*
 * The radiotap fields of a PPDU that mac80211 takes from before the frame, in
 * this order: @he with RX_FLAG_RADIOTAP_HE, @lsig with RX_FLAG_RADIOTAP_LSIG
 */
struct b67_rtap {
	struct ieee80211_radiotap_he he;
	struct ieee80211_radiotap_lsig lsig;
};

/*
 * Their length before the frame of a received skb with the status @st
 * (b67_rx_rtap()): where the frame starts. An HT, VHT or HE PPDU has the
 * L-SIG field, an HE one the HE field too.
 */
static inline unsigned int b67_rtap_len(const struct ieee80211_rx_status *st)
{
	unsigned int len = 0;

	if (st->flag & RX_FLAG_RADIOTAP_HE)
		len += sizeof(struct ieee80211_radiotap_he);
	if (st->flag & RX_FLAG_RADIOTAP_LSIG)
		len += sizeof(struct ieee80211_radiotap_lsig);
	return len;
}

bool b67_plcp_he_tb_trig(struct ieee80211_rx_status *status,
			 struct ieee80211_radiotap_he *he, u64 ci, u32 ui,
			 bool exact);

enum b67_ppdu b67_plcp_parse(const u8 *phy, unsigned int len,
			     struct ieee80211_rx_status *status,
			     struct b67_rtap *rtap);
bool b67_plcp_ac(const u8 *plcp, unsigned int kind, unsigned int len,
		 struct ieee80211_rx_status *status);

#endif /* B67_PLCP_H_ */
