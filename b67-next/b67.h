/* SPDX-License-Identifier: GPL-2.0 */
#ifndef B67_B67_H_
#define B67_B67_H_

#include <linux/kernel.h>
#include <linux/spinlock.h>
#include <linux/interrupt.h>
#include <linux/hw_random.h>
#include <bcma-next/bcmn.h>
#include <linux/ratelimit.h>
#include <net/mac80211.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/if_ether.h>
#include <linux/jiffies.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/types.h>

#include "phy_common.h"
#include "phy_ac.h"
#include "phy_ax.h"
#include "rc.h"
#include "txrec.h"

/* MMIO offsets */
#define B67_MMIO_GPTIMER		0x18	/* General-purpose timer */
#define B67_MMIO_DMA0_REASON		0x20
#define B67_MMIO_DMA0_IRQ_MASK		0x24

#define B67_MMIO_MACCTL			0x120	/* MAC control */
#define B67_MMIO_MACCMD			0x124	/* MAC command */
#define  B67_MACCMD_BGNOISE		0x00000010	/* Background noise sample */

#define B67_MMIO_GEN_IRQ_REASON		0x128
#define B67_MMIO_GEN_IRQ_MASK		0x12C
#define B67_MMIO_RAM_CONTROL		0x130
#define B67_MMIO_RAM_DATA		0x134
#define B67_MMIO_PS_STATUS		0x140

/*
 * Read only, in the fatal error's log (rates-vht-he.md 8.5.3, 8.5.5): the
 * main PSM's position in the low half (brcmsmac psmdebug) and the PHY's
 * state bits (brcmsmac phydebug), whose names on this core are [U]
 */
#define B67_MMIO_PSM_DEBUG		0x154
#define B67_MMIO_PHY_DEBUG		0x158
#define B67_MMIO_SHM_CONTROL		0x160
#define B67_MMIO_SHM_DATA		0x164
#define B67_MMIO_SHM_DATA_UNALIGNED	0x166
#define B67_MMIO_XMITSTAT_0		0x170
#define B67_MMIO_XMITSTAT_1		0x174
#define B67_MMIO_XMITSTAT_2		0x178	/* AC microcode */
#define B67_MMIO_XMITSTAT_3		0x17C	/* AC microcode */
#define B67_MMIO_REV3PLUS_TSF_LOW	0x180	/* core rev >= 3 only */
#define B67_MMIO_REV3PLUS_TSF_HIGH	0x184	/* core rev >= 3 only */
#define B67_MMIO_TSF_CFP_REP		0x188
#define B67_MMIO_TSF_CFP_START		0x18C
/* Their values at the up, with no TBTT */
#define B67_TSF_CFP_REP			0x80000000
#define B67_TSF_CFP_START		0x02000000

/* The second PSM of the 802.11ax cores (rev >= 128), as 0x120 to 0x12C */
#define B67_MMIO_PSMX_MACCTL		0x1B4
#define B67_MMIO_PSMX_MACCMD		0x1BC
#define B67_MMIO_PSMX_IRQ_REASON	0x1C0
#define B67_MMIO_PSMX_IRQ_MASK		0x1C4
/* [I] The PSM-X's 0x154; stock reads it when 0x1C0 has TIMER0 (8.5.3) */
#define B67_MMIO_PSMX_DEBUG		0x1D0

/* 64-bit DMA */
#define B67_MMIO_DMA64_BASE0		0x200

#define B67_MMIO_RADIO24_CONTROL	0x3D8	/* core rev >= 24 only */
#define B67_MMIO_RADIO24_DATA		0x3DA	/* core rev >= 24 only */
#define B67_MMIO_PHY_VER		0x3E0
#define  B67_PHYVER_TYPE		0x0F00
#define  B67_PHYVER_VERSION	0x00FF

#define B67_MMIO_PHY0			0x3E6

#define B67_MMIO_PHY_CONTROL		0x3FC
#define B67_MMIO_PHY_DATA		0x3FE

#define B67_MMIO_RNG			0x746	/* The 802.11ax cores' (name ours) */
#define B67_MMIO_IFSSLOT		0x684	/* Interframe slot time */
#define B67_MMIO_IFSCTL			0x688	/* Interframe space control */

#define B67_MMIO_UNK_3DC		0x3DC	/* AC: 10,000,000 from the stock driver, purpose unknown */

/*
 * Of the core's init, the same in rev 65 and rev 130 (lmac.c, main.c): the
 * lazy RX interrupt, and of each of the first FIFOs its DMA interrupt mask,
 * a word and a word of the queue selected (B67_MMIO_INDQSEL)
 */
#define B67_MMIO_INTRCVLAZY		0x100
#define  B67_INTRCVLAZY_FC1		0x01000000	/* After each frame */
#define  B67_INTRCVLAZY_FRAMES		GENMASK(31, 24)
#define  B67_INTRCVLAZY_US		GENMASK(23, 0)	/* From the first frame */
#define B67_FIFOS			6
#define B67_MMIO_FIFO_UNK_060		0x060	/* One a FIFO, 4 bytes apart */
#define B67_MMIO_INDQ_UNK_0BC		0x0BC	/* Of the queue selected */
#define B67_MMIO_UNK_69C		0x69C

/*
 * The queue tables: their registers move between revisions (struct
 * b67_lmac_rev, main.c's B67_MMIO_QT_*), not these. They are ready after a
 * start, and each command sets up to three of the 0x2a entries.
 */
#define  B67_QT_READY_START		0x0005
#define  B67_QT_READY_DONE		0x0004
#define  B67_QT_CMD_BUSY		0x8000
#define  B67_QT_CMD_ENTRY		0x0FF0
#define B67_QT_ENTRIES			0x2A
#define B67_QT_POLLS			1000

#define  B67_MMIO_IFSCTL_USE_EDCF	0x0004

#define B67_MMIO_WEPCTL			0x7C0

/* SHM Routing */
enum {
	B67_SHM_UCODE,		/* Microcode memory */
	B67_SHM_SHARED,		/* Shared memory */
	B67_SHM_SCRATCH,	/* Scratch memory */
	B67_SHM_HW,		/* Internal hardware register */
	B67_SHM_RCMTA,		/* Receive match transmitter address (rev >= 5 only) */
};

/* SHM Routing of the 802.11ax cores (rev >= 128) */
#define B67_SHM_PMQ_STA			7	/* A station address per PMQ power-save event */
/* In the upper half of word 1 of an entry of B67_SHM_PMQ_STA */
#define B67_PMQ_STA_ON			0x0002
#define B67_SHM_UCODE_X			8	/* Microcode memory of the second PSM */
#define B67_SHM_SHARED_X		9	/* Shared memory of the second PSM */
/* SHM Routing modifiers */
#define B67_SHM_AUTOINC_R		0x0200	/* Auto-increment address on read */
#define B67_SHM_AUTOINC_W		0x0100	/* Auto-increment address on write */
#define B67_SHM_AUTOINC_RW		(B67_SHM_AUTOINC_R | \
					 B67_SHM_AUTOINC_W)

/* Misc SHM_SHARED offsets */
#define B67_SHM_SH_WLCOREREV		0x0016	/* 802.11 core revision */
#define B67_SHM_SH_X_WLCOREREV		0x0010	/* The same, in B67_SHM_SHARED_X */
#define B67_SHM_SH_MAXRXFRMLEN		0x0020	/* Longest RX frame */

#define B67_SHM_SH_WATCHDOG_8TU		0x003C	/* MIMO receive watchdog */

#define B67_SHM_SH_PHYVER		0x0050	/* PHY version */
#define B67_SHM_SH_PHYTYPE		0x0052	/* PHY type */
#define B67_SHM_SH_RTSTHRESH		0x0054	/* RTS length threshold, bytes */
#define B67_SHM_SH_IFSCTL1		0x005A	/* IFSCTL1 copy */
#define B67_SHM_SH_ANTSWAP		0x005C	/* Antenna swap threshold */
#define B67_SHM_SH_HOSTF1		0x005E	/* Hostflags 1 for ucode options */
/* b43's B43_HF_RADARW, set with the radar detector on (AX: dfs.md 3.2, 12) */
#define  B67_HOSTF1_RADARW		0x2000
#define B67_SHM_SH_HOSTF2		0x0060	/* Hostflags 2 for ucode options */
#define B67_SHM_SH_HOSTF3		0x0062	/* Hostflags 3 for ucode options */

#define B67_SHM_SH_RADAR		0x0066	/* b43's; thresh1 with radar on */
#define B67_SHM_SH_HOSTF4		0x0078	/* Hostflags 4 for ucode options */
#define B67_SHM_SH_AGING_THRSH		0x007C	/* How long a frame waits for the medium */
#define B67_SHM_SH_CHAN			0x00A0	/* Current channel (low 8bit only); the chanspec on the AC-PHY */

#define B67_SHM_SH_MIMO_MAXSYM		0x00BA	/* MIMO receive limit */

#define B67_SHM_SH_HOSTF5		0x00D4	/* Hostflags 5 for ucode options */

#define B67_SHM_SH_EDCFQ		0x0240	/* EDCF Q info */
/* SHM_SHARED powersave mode related */
#define B67_SHM_SH_SLOTT		0x0010	/* Slot time */
#define B67_SHM_SH_DTIMPER		0x0012	/* DTIM period */
#define B67_SHM_SH_NOSLPZNATDTIM	0x004C	/* NOSLPZNAT DTIM */

#define B67_SHM_SH_BTSFOFF		0x001C	/* Beacon TSF offset */
#define B67_SHM_SH_TIMBPOS		0x001E	/* TIM B position in beacon */

#define B67_SHM_SH_SFFBLIM		0x0044	/* Short frame fallback retry limit */
#define B67_SHM_SH_LFFBLIM		0x0046	/* Long frame fallback retry limit */

#define B67_SHM_SH_BEACPHYCTL_AC	0x00CC	/* Beacon PHY TX control word, AC microcode */
#define B67_SHM_SH_BEACPWROFF_AC	0x00CE	/* Beacon TX power offset, AC microcode */
#define B67_SHM_SH_BEACPHYCTL2		0x0098	/* As B67_SHM_SH_BEACPHYCTL_AC */
#define B67_SHM_SH_BEACPWROFF2		0x009A	/* As B67_SHM_SH_BEACPWROFF_AC */

#define B67_SHM_SH_BCN_LI		0x00B6	/* beacon listen interval */
/* SHM_SHARED ACK/CTS control */
#define B67_SHM_SH_ACKCTSPHYCTL		0x0022	/* ACK/CTS PHY control word (see PHY TX control) */

/* SHM_SHARED rate tables */
#define B67_SHM_SH_OFDMDIRECT		0x01C0	/* Pointer to OFDM direct map */
#define B67_SHM_SH_OFDMBASIC		0x01E0	/* Pointer to OFDM basic rate map */
#define B67_SHM_SH_CCKDIRECT		0x0200	/* Pointer to CCK direct map */
#define B67_SHM_SH_CCKBASIC		0x0220	/* Pointer to CCK basic rate map */
/* SHM_SHARED microcode soft registers */
#define B67_SHM_SH_UCODEREV		0x0000	/* Microcode revision */
#define B67_SHM_SH_UCODEPATCH		0x0002	/* Microcode patchlevel */

#define B67_SHM_SH_UCODESTAT		0x0040	/* Microcode debug status code */

#define  B67_SHM_SH_UCODESTAT_ACTIVE	2
#define  B67_SHM_SH_UCODESTAT_SUSP	3	/* suspended */
#define  B67_SHM_SH_UCODESTAT_SLEEP	4	/* asleep (PS) */
#define B67_SHM_SH_MAXBFRAMES		0x0080	/* Maximum number of frames in a burst */
#define B67_SHM_SH_SPUWKUP		0x0094	/* pre-wakeup for synth PU in us */
#define B67_SHM_SH_PRETBTT		0x0096	/* pre-TBTT in us */

#define B67_SHM_SC_SRLIMIT		0x0006	/* Short retry count limit */
#define B67_SHM_SC_LRLIMIT		0x0007	/* Long retry count limit */
#define B67_SHM_SC_DTIMC		0x0008	/* Current DTIM count */
#define B67_SHM_SC_KEEP			0x0009	/* Unknown; kept across initvals */

#define B67_AMT_BSSID			0x3e
#define B67_AMT_SELF			0x3f
#define B67_AMT_F_VALID			0x8000
#define B67_AMT_F_BSSID			(B67_AMT_F_VALID | 0x0002)
#define B67_AMT_F_BSSID_STA		(B67_AMT_F_VALID | 0x000e)	/* Its AP, associated */
#define B67_AMT_F_SELF			(B67_AMT_F_VALID | 0x0008)
#define B67_AMT_F_KEY			(B67_AMT_F_VALID | 0x0004)

#define B67_PHYTYPE_AX			0x0d

/* MAC Control bitfield */
#define B67_MACCTL_ENABLED		0x00000001	/* MAC Enabled */
#define B67_MACCTL_PSM_RUN		0x00000002	/* Run Microcode */
#define B67_MACCTL_PSM_JMP0		0x00000004	/* Microcode jump to 0 */

#define B67_MACCTL_IHR_ENABLED		0x00000400	/* IHR Region Enabled */

#define B67_MACCTL_BE			0x00010000	/* Big Endian mode */
#define B67_MACCTL_INFRA		0x00020000	/* Infrastructure mode */
#define B67_MACCTL_AP			0x00040000	/* AccessPoint mode */

#define B67_MACCTL_BEACPROMISC		0x00100000	/* Beacon Promiscuous */

#define B67_MACCTL_KEEP_CTL		0x00400000	/* Keep control frames */
#define B67_MACCTL_KEEP_BAD		0x00800000	/* Keep bad frames (FCS) */
#define B67_MACCTL_PROMISC		0x01000000	/* Promiscuous mode */
#define B67_MACCTL_HPS			0x02000000	/* Host power save */

#define B67_MACCTL_AWAKE		0x04000000	/* Device is awake */
#define B67_MACCTL_CLOSEDNET		0x08000000	/* Closed net (no SSID bcast) */
#define B67_MACCTL_TBTTHOLD		0x10000000	/* TBTT Hold */

#define B67_MACCTL_DISCPMQ		0x40000000	/* Discard Power Management Queue */
#define B67_MACCTL_GMODE		0x80000000	/* G Mode */

/* See BCMN_CLKCTLST_EXTRESREQ and BCMN_CLKCTLST_EXTRESST */
#define B67_BCMA_CLKCTLST_80211_PLL_REQ	0x00000100
#define B67_BCMA_CLKCTLST_PHY_PLL_REQ	0x00000200

/* BCMA 802.11 core specific IO Control (BCMN_IOCTL) flags */
#define B67_BCMA_IOCTL_PHY_CLKEN	0x00000004	/* PHY Clock Enable */
#define B67_IOCTL_DAC_LOW		0x00000100	/* Low bit of B43_BCMA_IOCTL_DAC */
#define B67_BCMA_IOCTL_PHY_RESET	0x00000008	/* PHY Reset */
#define B67_BCMA_IOCTL_MACPHYCLKEN	0x00000010	/* MAC PHY Clock Control Enable */
#define B67_BCMA_IOCTL_PLLREFSEL	0x00000020	/* PLL Frequency Reference Select */
#define B67_BCMA_IOCTL_PHY_BW		0x000000C0	/* PHY band width and clock speed mask (N-PHY+ only?) */

#define  B67_BCMA_IOCTL_PHY_BW_20MHZ	0x00000040	/* 20 MHz bandwidth, 80 MHz PHY */
#define  B67_BCMA_IOCTL_PHY_BW_40MHZ	0x00000080	/* 40 MHz bandwidth, 160 MHz PHY */
#define  B67_BCMA_IOCTL_PHY_BW_80MHZ	0x000000C0	/* 80 MHz bandwidth */

#define B67_BCMA_IOCTL_GMODE		0x00002000	/* G Mode Enable */
#define B67_IOCTL_BW_160		0x00080000	/* Rev 65: 160 MHz, with 80 in PHY_BW */

/* Generic-Interrupt reasons. */
#define B67_IRQ_MAC_SUSPENDED		0x00000001

#define B67_IRQ_TBTT_INDI		0x00000004
#define B67_IRQ_BEACON_TX_OK		0x00000008

#define B67_IRQ_PMQ			0x00000040

/*
 * brcmsmac MI_GP0: the PSM's watchdog, a microcode fatal error. In 0x1C0 it
 * is the PSM-X's, the one bit of its mask (rates-vht-he.md 8.5.4 [M]).
 */
#define B67_IRQ_TIMER0			0x00002000
#define B67_IRQ_TIMER1			0x00004000
#define B67_IRQ_NOISESAMPLE_OK		0x00040000	/* Of B67_MACCMD_BGNOISE */

#define B67_IRQ_TX_OK			0x20000000
/*
 * brcmsmac MI_PHYCHANGED. Stock's PSM-X fatal errors raise it, with TIMER0
 * in 0x1C0; alone, it is not known as one (rates-vht-he.md 8.5.4 [M]).
 */
#define B67_IRQ_PHY_G_CHANGED		0x40000000

#define B67_IRQ_TIMEOUT			0x80000000

/*
 * A microcode fatal error's, in stock's mask, 0xfaef206c (dma/interrupts.md
 * 3, d11-registers.md); b67 takes them with ax_fatal only
 */
#define B67_IRQ_FATAL			(B67_IRQ_TIMER0 | B67_IRQ_PHY_G_CHANGED)

/* The format of a frame, as PHY control has it */
enum b67_rate_format {
	B67_FORMAT_CCK,
	B67_FORMAT_OFDM,
	B67_FORMAT_HT,
	B67_FORMAT_VHT,
	B67_FORMAT_HE,
};

/*
 * A legacy rate's hw_value, as mt76's: its format above its PLCP code. CCK's
 * code is the SIGNAL of its PLCP header, the rate in 100 kbit/s, and OFDM's the
 * RATE of its L-SIG. The OFDM rates' modulation and code rate: 6 and 9 Mbit/s
 * BPSK 1/2 and 3/4, 12 and 18 QPSK 1/2 and 3/4, 24 and 36 16-QAM 1/2 and 3/4,
 * 48 and 54 64-QAM 2/3 and 3/4. An HT or VHT frame's response goes at the
 * legacy rate of its modulation and code rate, its non-HT reference rate: 54
 * Mbit/s for 64-QAM 5/6 and for 256-QAM.
 */
#define B67_RATE_FORMAT			GENMASK(15, 8)
#define B67_RATE_CODE			GENMASK(7, 0)
#define B67_RATE_HW(format, code)	(FIELD_PREP_CONST(B67_RATE_FORMAT,     \
							  B67_FORMAT_##format) | \
					 (code))
#define B67_CCK_RATE_1MB		B67_RATE_HW(CCK, 0x0A)
#define B67_CCK_RATE_2MB		B67_RATE_HW(CCK, 0x14)
#define B67_CCK_RATE_5MB		B67_RATE_HW(CCK, 0x37)
#define B67_CCK_RATE_11MB		B67_RATE_HW(CCK, 0x6E)
#define B67_OFDM_RATE_6MB		B67_RATE_HW(OFDM, 0xB)
#define B67_OFDM_RATE_9MB		B67_RATE_HW(OFDM, 0xF)
#define B67_OFDM_RATE_12MB		B67_RATE_HW(OFDM, 0xA)
#define B67_OFDM_RATE_18MB		B67_RATE_HW(OFDM, 0xE)
#define B67_OFDM_RATE_24MB		B67_RATE_HW(OFDM, 0x9)
#define B67_OFDM_RATE_36MB		B67_RATE_HW(OFDM, 0xD)
#define B67_OFDM_RATE_48MB		B67_RATE_HW(OFDM, 0x8)
#define B67_OFDM_RATE_54MB		B67_RATE_HW(OFDM, 0xC)

/* Max size of a security key */
#define B67_SEC_KEYSIZE			16
/* The key entries that the RX status names, by its 6-bit key index */
#define B67_RX_KEYS			64
/* Security algorithms. */
enum {
	B67_SEC_ALGO_NONE = 0,	/* unencrypted, as of TX header. */
	B67_SEC_ALGO_WEP40,
	B67_SEC_ALGO_TKIP,
	B67_SEC_ALGO_AES,
	B67_SEC_ALGO_WEP104,
	B67_SEC_ALGO_AES_LEGACY,
};

/* The firmware file header */
#define B67_FW_TYPE_UCODE	'u'
#define B67_FW_TYPE_IV		'i'
struct b67_fw_header {
	/* File type */
	u8 type;
	/* File format version */
	u8 ver;
	u8 __padding[2];
	/* Size of the data. For ucode this is in bytes.
	 * For IV this is number-of-ivs. */
	__be32 size;
} __packed;

/* Initial Value file format */
#define B67_IV_OFFSET_MASK	0x7FFF
#define B67_IV_32BIT		0x8000
struct b67_iv {
	__be16 offset_size;
	union {
		__be16 d16;
		__be32 d32;
	} __packed data;
} __packed;

#define B67_QOS_PARAMS(queue)	(B67_SHM_SH_EDCFQ + \
				 (B67_NR_QOSPARAMS * sizeof(u16) * (queue)))
#define B67_QOS_BACKGROUND	B67_QOS_PARAMS(0)
#define B67_QOS_BESTEFFORT	B67_QOS_PARAMS(1)
#define B67_QOS_VIDEO		B67_QOS_PARAMS(2)
#define B67_QOS_VOICE		B67_QOS_PARAMS(3)

/* QOS parameter hardware data structure offsets. */
#define B67_NR_QOSPARAMS	16
enum {
	B67_QOSPARAM_TXOP = 0,
	B67_QOSPARAM_CWMIN,
	B67_QOSPARAM_CWMAX,
	B67_QOSPARAM_CWCUR,
	B67_QOSPARAM_AIFS,
	B67_QOSPARAM_BSLOTS,
	B67_QOSPARAM_REGGAP,
	B67_QOSPARAM_STATUS,
};

/* In the status word: the AC's parameters are new */
#define B67_QOSPARAM_STATUS_UPDATED	0x0100

/* The firmware files, in the order they are requested */
enum b67_fw_file {
	B67_FW_UCODE,
	B67_FW_UCODEX,
	B67_FW_INITVALS,
	B67_FW_INITVALSX,
	B67_FW_BSINITVALS,
	B67_FW_VASIP_PROG,
	B67_FW_VASIP_DATA,
	B67_FW_SMC,
	B67_NR_FW,
};

/* The CCK rates, which come first in the 2.4 GHz band */
#define B67_RATES_CCK			4

#define B67_MACCTL_FILTER		(B67_MACCTL_BEACPROMISC | \
					 B67_MACCTL_KEEP_CTL | \
					 B67_MACCTL_KEEP_BAD | \
					 B67_MACCTL_PROMISC)

#define B67_CHANNELS_MAX		25	/* 1-14; 36-64, 100-144, 149-165 */

/* The search memory, which has the SSIDs */
#define B67_SHM_SRCHM			6
#define B67_SRCHM_STRIDE		9	/* 32-bit words */

/* The key table, of entries of B67_SEC_KEYSIZE bytes */
#define B67_SHM_KEY			0xC
#define B67_KEYS			256

#define B67_SHM_SH_UNK_0A4		0x00A4
#define B67_SHM_SH_UNK_0B4		0x00B4
#define B67_SHM_SH_UNK_0D0		0x00D0	/* The TX cores (inferred) */
#define B67_SHM_SH_UNK_0D6		0x00D6
/*
 * The ucode's 32-bit counters of channel time, in us, at idx 0x510, 0x511
 * and 0x53a (mac/survey.md 2.1)
 */
#define B67_SHM_SH_SURVEY_TX		0x1440	/* Its own TX [I, strong] */
#define B67_SHM_SH_SURVEY_BSS_RX	0x1444	/* RX of frames to the BSS [I] */
#define B67_SHM_SH_SURVEY_RX_BUSY	0x14E8	/* RX-side busy [I] */
/*
 * The background noise sample: six halfwords that the host zeroes before
 * each, the power of core 0 and that of core 1 [I] in the first four, as two
 * 32-bit words (mac/survey.md 5.2)
 */
#define B67_SHM_SH_NOISE		0x03B0
#define  B67_SHM_SH_NOISE_HALVES	6
#define B67_SHM_SH_NOISE_P0		0x03B0
#define B67_SHM_SH_NOISE_P1		0x03B4
#define  B67_NOISE_INVALID		BIT(31)	/* Of P0, bit 15 of 0x3B2 [I] */
#define B67_SHM_SH_MACADDR		0x0388	/* Three halfwords */
#define B67_SHM_SH_STA_UNK(slot)	(0x1558 + 2 * (slot))
/* Key words without the slot: of the default keys, then of the stations */
#define B67_SHM_SH_KEYW			0x1758
#define  B67_KEYWS			260
#define B67_SHM_SH_KEYW_STA(slot)	(0x1760 + 2 * (slot))

/* COPY around each pair of 256-byte M2M copies of the TX records */
#define B67_MMIO_UNK_878		0x878
#define  B67_UNK_878_COPY		0x0040
#define  B67_UNK_878_IDLE		0x002A

/* A beacon's template: a header with the PLCP, and the frame */
#define B67_TPL_SIZE			0x280
#define B67_TPL_HDR			12

/*
 * At the pre-TBTT time of an AP's beacon with a DTIM (ap.md 2.11 item 3); of
 * a STA, at that of a TBTT when the last beacon that it received had DTIM
 * count 0: the TBTT after the DTIM, not the DTIM's (sta-mode.md 6.2 "Stock
 * session 6f", Q-PS11 [M])
 */
#define B67_IRQ_DTIM_TBTT		0x00080000

/* PMQ is on from the up: see b67_ap_pmq() */
#define B67_IRQ_AP			(B67_IRQ_TBTT_INDI | \
					 B67_IRQ_BEACON_TX_OK | \
					 B67_IRQ_DTIM_TBTT)
/*
 * The pre-TBTT interrupts of the station interface's AP's TBTTs, with
 * ax_staps while no BSS is on: b67_mgd_ps_tick(). The stock driver as a STA
 * takes DTIM_TBTT alone, for its STA tick, and masks TBTT_INDI (sta-mode.md
 * 6.2 "Stock session 6f", Q-PS11 [M]); here TBTT_INDI too, for the TBTTs that
 * may be a DTIM's, which DTIM_TBTT follows
 */
#define B67_IRQ_STA_TBTT		(B67_IRQ_TBTT_INDI | B67_IRQ_DTIM_TBTT)

/* The stations' slots are the first ones */
#define B67_STAS			32

/*
 * The most users of DL OFDMA that the driver has room for. Each has a TX queue
 * of its own, and only those of the stock driver's two users are known
 * (ofdma-dl.md 16.7): a chip's max_dl_users and each layout are within it.
 */
#define B67_DL_USERS_MAX		2

/* Of a layout of DL OFDMA: what goes with one of its users */
struct b67_dl_user {
	u8 txq;				/* The queue select of its TX queue */
	u16 link;			/* Bits of word 10 of its link record */
	u16 mac_ctl_hi;			/* Bits of its frames' TX headers */
	u16 unk_06;
};

/* A layout of DL OFDMA: of a number of users at a bandwidth */
struct b67_dl_layout {
	u8 bw;				/* B67_CHANSPEC_BW_* */
	u8 users;
	const struct b67_dl_user *user;		/* Each user's, in their order */
};

/* A-MSDUs by their MSDUs: 2, 3 and 4, as mac80211 makes them, and the others */
#define B67_AMSDU_KINDS			4

/* The (re)association requests kept, the newest first */
#define B67_ASSOCS			8

/* TX statuses and received PPDUs by their MPDUs: 1, 2-7, 8-15, 16-31, 32-63, more */
#define B67_SIZES			6

static inline unsigned int b67_size(unsigned int mpdus)
{
	if (mpdus < 2)
		return 0;
	if (mpdus < 8)
		return 1;
	return min_t(unsigned int, ilog2(mpdus) - 1, B67_SIZES - 1);
}

/* What the TX statuses of a station, or of all, tell of the air */
struct b67_air {
	u32 sizes[B67_SIZES];		/* Statuses by their MPDUs */
	u64 mpdus;
	u64 us;				/* On the air, with all tries */
	u32 mu;				/* Statuses of HE MU PPDUs */
	u64 mu_acked;			/* Their MPDUs acked */
	/* MPDUs acked by the statuses' counts, and suppressed (file ul) */
	u64 acked;
	u64 supp;
	/* Of a station's, b67_tx_mu_run()'s: those without a block ack */
	u32 mu_lost;
	u32 mu_unrated;			/* Of them, kept from the rates */
	u32 mu_lost_pair;		/* In a pair of B67_TXS_CLASS_MU_DONE */
	u32 mu_lost_cts;		/* After a CTS of its own */
	u32 mu_runs;			/* Runs of them */
	u32 mu_run_max;			/* The longest run */
	u32 mu_benched;			/* Runs that made it no user */
};

/* How a turn of a TX queue of mac80211 in a round ended */
enum b67_turn {
	B67_TURN_EMPTY,			/* mac80211 gave no more */
	B67_TURN_AQL,			/* Of those, by its airtime limit */
	B67_TURN_FULL,			/* The sessions have enough in flight */
	B67_TURN_ROOM,			/* The queue of the hardware is full */
	B67_TURN_HELD,			/* Its frames that came back go first */
	B67_TURN_DOZING,
	B67_TURNS,
};

/* Turns of a station, or of an access category, with the pull lock held */
struct b67_turns {
	u32 end[B67_TURNS];
	u32 frames;			/* Taken in them */
};

/* The rounds of an access category, with the pull lock held */
struct b67_pulls {
	u32 rounds;
	u32 no_room;			/* Of them, those that ended for lack of room */
	u32 frames_max;			/* In one */
	struct b67_turns turns;
	u64 ns;				/* Spent in them, with the lock held */
};

/*
 * The times from events to the first rounds that took frames for them; and
 * how many there were below 16 us, in each power of 2 from it to 8192 us, and
 * from 8192 us on
 */
#define B67_LAG_BINS		11
struct b67_pull_lag {
	u32 n;
	u32 max_us;
	u64 ns;
	u32 bins[B67_LAG_BINS];
};

/* What a caller's rounds count, with the pull lock held */
struct b67_pull_run {
	u64 clock;		/* At the start of a round, then at its end */
	u64 from;		/* Of the event that the rounds are for */
	struct b67_pull_lag *lag;	/* Of it, or NULL */
	unsigned int frames;	/* Taken in them */
};

/* The thread that takes mac80211's TX queues for their wakes */
struct b67_pull_worker {
	u32 runs;
	u32 idle;		/* Of them, with no wake that a round had not taken */
	u64 frames;
	struct b67_pull_lag lag;	/* From the wake that woke it */
};

/* The interrupt lines */
enum { B67_IRQ_D11, B67_IRQ_M2M, B67_IRQS };

/* What a kick of the 802.11 line's thread asks for (b67_ctl_kick()) */
#define B67_CTL_HELD			BIT(0)	/* The frames that came back */
#define B67_CTL_DUE			BIT(1)	/* A beacon write waits (ap.due) */

/* Times from an interrupt to its handling, in us */
struct b67_lat {
	unsigned int n;
	u64 us;				/* Their sum */
	u32 max;
	unsigned int hist[4];		/* Under 100 us, 1 ms, 3 ms, and more */
};

struct b67_txrec;
struct b67_radar;
struct b67_phy_ax_watch;
struct b67_bfgap;
struct b67_bss;
struct dentry;
struct b67_lmac_rev;
struct b67_rx;
struct b67_tx;

/* A chip that b67 drives: its IDs, firmware files and limits */
struct b67_chip {
	u16 chip_id;
	u8 core_rev;
	u8 core_minor;
	const char *ucode;
	const char *ucodex;
	const char *initvals;
	const char *initvalsx;
	const char *bsinitvals;
	const char *vasip_prog;
	const char *vasip_data;
	const char *smc;
	u16 chanspec[2];	/* Default, and with it the band, per bus */
	u8 max_dl_users;	/* Of DL OFDMA, up to B67_DL_USERS_MAX */
	bool ac;		/* The BCM4366c0's AC-PHY (ac.c) */
	const struct b67_lmac_rev *lmac;	/* Its MAC, where lmac.c has it */
};

/*
 * Of a station's QoS data MPDUs or QoS nulls (b67_ul_rx()), as received: their
 * HE A-Control fields of each kind (UPH, CAS, BSR, OM, others) and the last
 * UPH; their QoS Controls with a queue size (bit 4 set, as a non-AP station
 * sends it), those of a size other than 0, and the last size
 */
struct b67_ul_ctl {
	u32 uph;
	u32 cas;
	u32 bsr;
	u32 om;
	u32 other;
	u32 qs;
	u32 qs_set;
	u8 uph_last;
	u8 qs_last;
};

/* A station's block ack sessions, of the frames to it */
struct b67_agg {
	bool on;			/* The link record is for one */
	bool low;			/* Its limits are those of slow rates */
	unsigned long tids;		/* With a session */
	unsigned long fields;		/* With a field in the link record */
	/* Of each with a field: the window there, 1 to B67_AGG_WINDOW */
	u8 window[IEEE80211_FIRST_TSPEC_TSID];
	unsigned long asked;		/* For a session, in jiffies */
	unsigned long amsdu;		/* With a session that takes A-MSDUs */
	u16 amsdu_len;			/* The longest A-MSDU from mac80211 */
	u8 msdus[IEEE80211_NUM_TIDS];	/* The most in an A-MSDU */
	u32 amsdus[B67_AMSDU_KINDS];	/* Posted: of 2 to 4 MSDUs */
	u16 next[IEEE80211_NUM_TIDS];	/* SN, after those posted */
};

/* What mac80211 keeps with a TX queue: one held to the end of a round */
struct b67_txq_priv {
	struct list_head held;
	bool force;			/* Scheduled even without frames */
};

/* What mac80211 keeps with a station */
struct b67_sta {
	struct b67_bss *bss;		/* Its BSS; NULL if mgd */
	/* A peer of the station interface: its AP, or a TDLS peer */
	bool mgd;
	bool tdls;			/* A TDLS peer (ax_tdls) */
	u8 slot;
	u8 format;			/* B67_FORMAT_*, the best it has */
	u16 key;			/* Its key word, or 0 */
	/*
	 * The MIC of its pairwise key, in the hardware or not, and no shorter
	 * than CCMP's: its A-MSDUs and A-MPDUs have room for it
	 */
	u8 mic;
	bool rates;			/* Its rate record is loaded */
	u8 erp;				/* Of its BSS, as in it (b67_sta_erp()) */
	bool ps;			/* It dozes, says mac80211 */
	bool rekeyed;			/* It has had another key */
	/*
	 * Its new pairwise key, set while frames in flight still have the one
	 * before, until they are done (ax_ptk0, b67_key_sta_switch()), or NULL
	 */
	struct ieee80211_key_conf *key_next;
	bool authorized;		/* Says mac80211: its port is open */
	/* Its frames have 4-address headers, says mac80211 (ax_wds) */
	bool wds;
	/*
	 * Its bandwidth, IEEE80211_STA_RX_BW_*: mac80211's that its records
	 * were written for (b67_sta_bw()); a new one of mac80211's waits for
	 * them while the station is a user of DL OFDMA (b67_stas_relink());
	 * with the mutex held
	 */
	u8 bw;
	/* Its link record failed in b67_stas_relink(): again in jobs_work */
	bool relink;
	u32 gen;			/* Of the slot, with its frames */
	u16 vht_mpdu;			/* Its VHT MPDU length, in bytes, or 0 */
	u32 assoc;			/* Its association, in their order */
	u16 dl_link;			/* Of DL OFDMA: bits of its link record */
	/* Of b67_tx_mu_run(), with the TX lock held; benched also without */
	unsigned int mu_run;
	unsigned long mu_since;		/* Its first one, in jiffies */
	unsigned int mu_bench_ms;	/* The last while, or 0 */
	unsigned long mu_until;		/* Of it, in jiffies */
	bool mu_benched;		/* No user, until an ack after it */
	/*
	 * Its rates began anew at a move: no user of DL OFDMA until they are
	 * past their start (b67_ofdma_settled())
	 */
	bool readmit;
	struct b67_turns turns;
	struct b67_air air;		/* With the TX lock held */
	/* Tries after the first of its statuses' MPDUs, with the TX lock held */
	u32 tx_retries;
	/*
	 * Of UL OFDMA (b67_ul_rx()), in the RX path: its QoS data MPDUs (an
	 * A-MSDU once), those of them in HE TB PPDUs, its QoS nulls; the
	 * A-Control fields and queue sizes of each
	 */
	u32 ul_mpdus;
	u32 ul_tb;
	u32 ul_nulls;
	struct b67_ul_ctl ul_data_ctl;
	struct b67_ul_ctl ul_null_ctl;
	/*
	 * Its PPDUs of QoS data and nulls, each counted at its first MPDU here,
	 * by the TSF stamp that all have (b67_ul_ppdu()): HE TB ones and others,
	 * with their time; its QoS nulls in HE TB PPDUs; the last stamp
	 */
	u32 ul_tb_ppdus;
	u32 ul_tb_us;
	u32 ul_su_ppdus;
	u32 ul_su_us;
	u32 ul_tb_nulls;
	u32 ul_stamp;
	bool ul_stamped;
	/*
	 * With the mutex held: ul_mpdus at the start of the period of the
	 * survey, and those of the last period; its record's UL MCS and target
	 * RSSI, kept from one admission to the next (ofdma-ul.md 9.2.1 [M]);
	 * whether it had a status of a trigger; whether it was admitted since
	 * its association (ax_ultrig)
	 */
	u32 ul_mpdus_at;
	u32 ul_period;
	u8 ul_mcs;
	u8 ul_rssi;
	bool ul_trig;
	bool ul_admitted;
	struct b67_agg agg;
	struct b67_rc rc;
};

/*
 * To be done: the beacon in the interrupt thread (of a BSS), the station jobs
 * in jobs_work (B67_AP_JOBS), DL and UL OFDMA each in its own work
 */
enum {
	B67_AP_BEACON, B67_AP_RATES, B67_AP_KEPT, B67_AP_LINKS,
	B67_AP_OFDMA, B67_AP_UL,
};

#define B67_AP_JOBS		(BIT(B67_AP_RATES) | BIT(B67_AP_KEPT) | \
				 BIT(B67_AP_LINKS))

/* DL OFDMA: its users, as they switch to their TX queues and back */
enum b67_ofdma_state {
	B67_OFDMA_OFF,
	B67_OFDMA_JOINING,		/* Their frames drain from 0x21 */
	B67_OFDMA_ON,
	B67_OFDMA_LEAVING,		/* From those of the users */
	/*
	 * A move that keeps the users comes (b67_ofdma_keeps()): they are on
	 * until it, then their frames held from before its switch to their
	 * relink at the new bandwidth after it
	 */
	B67_OFDMA_MOVING,
	B67_OFDMA_MOVED,
};

struct b67_ofdma {
	enum b67_ofdma_state state;
	const struct b67_dl_layout *layout;	/* Theirs, but when off */
	s8 slot[B67_DL_USERS_MAX];	/* Of the users, or -1 */
	u32 gen[B67_DL_USERS_MAX];	/* Theirs */
	unsigned long since;		/* The state, in jiffies */
	u32 assocs;			/* Since the probe */
	unsigned int joins;		/* Of all the users together */
	unsigned int leaves;
	/* Leaves undone: the same users again before their frames were shut */
	unsigned int stays;
	unsigned int forced;		/* With frames in flight still */
	unsigned int late;		/* Of them, at the switch of a move */
	unsigned int moves;		/* Of the users together, kept */
	unsigned int failed;		/* Link records not written */
	u8 minu;			/* b67_ofdma_minu()'s, or 0: the up's */
	/* The chanspec of a move that comes (b67_ofdma_next()), or 0 */
	u16 next;
	struct work_struct work;	/* b67_ofdma_step(), when dirty */
};

/*
 * UL OFDMA (b67_ul_*(), ofdma-ul.md 9, 11), with ax_ulofdma: the stations
 * whose UL the microcode triggers, its users. umsched's maxclients is 8 and
 * its minulusers 2 (ofdma-ul.md 2.2 [M]; that they bound the users is
 * inferred [I]). The records of the users are known for two of them (9.2.1
 * [M], U-13): no more are admitted.
 */
#define B67_UL_USERS_MAX		8
#define B67_UL_USERS_KNOWN		2
#define B67_UL_USERS_MIN		2
/* PSM-X's list of the users' records' h13, 0x17f6 to 0x1834 (9.2.1 [M]) */
#define B67_SHM_SH_X_UL_LIST		0x17F6
#define B67_UL_LIST			32
/*
 * PSM-X 0x17aa of the umsched block, which the header of a queue-0x25 frame
 * has too (9.1, 9.2.1 [M]; what it is, U-15)
 */
#define B67_UL_UNK_17AA			0x0400
/*
 * The bits that stock's up adds with UL OFDMA on (9.1 [M]): to PSM-X SHM
 * 0x0016 and to host flags 5. What each does alone is U-15.
 */
#define B67_UL_X_016_ON			BIT(0)
#define B67_UL_HOSTF5_ON		BIT(8)
/* Header +6 of a user's record: what the event is (9.2.1 [M]) */
#define B67_UL_EVENT_ADMIT		0x0031
#define B67_UL_EVENT_EVICT		0x0002
/*
 * A user's record of an event (9.2.1 [M]): its index (h0), which the
 * per-user trigger statuses have too, and which is taken to be the station's
 * link record, b67's slot (9.2.1 [I]: the order of the joins; `wl umsched`'s
 * lmem, 2.2); its UL MCS and streams (h14), its UL target RSSI (h13) as a
 * trigger's User Info has it, with h13's low byte (B67_UL_H13_LOW), and
 * whether those are of a trigger (h11 [I]).
 */
struct b67_ul_user {
	u8 index;
	u8 mcs;
	u8 nss;
	u8 rssi;
	u8 h13_low;
	bool triggered;
};

/*
 * The first record of a station: stock's first admission had MCS 11 and
 * target RSSI 80 for both users (9.2.1 [M], event A1); the microcode starts
 * each user at target RSSI 80 whatever the record has (9.2.1 [M])
 */
#define B67_UL_MCS_START		11
#define B67_UL_RSSI_START		80

/*
 * h13, which PSM-X's list has too: the target RSSI, then 0x17 (9.2.1 [M]).
 * Of the low byte, bits 3:0 are umsched's mcs, 7 unless it is set, and bit 6
 * is set once it is: 0x53 after `umsched mcs 3`, 0x57 after `mcs 7`; bit 4
 * is set in all (9.2.1 s6a [M; the names I]).
 */
#define B67_UL_H13_LOW			0x17
#define  B67_UL_H13_MCS			GENMASK(3, 0)
#define  B67_UL_H13_FIXED		BIT(6)

static inline u16 b67_ul_h13(const struct b67_ul_user *u)
{
	return u->rssi << 8 | u->h13_low;
}

/*
 * The counters of the file ul (b67_ul_counts()), of all: the triggers by the
 * count of their statuses' frame IDs, which steps by one a trigger (9.3 [M]),
 * those of a step back, the statuses, those of triggers of one user and of
 * two; the HE TB PPDUs with an MPDU of a station, their time, their MPDUs
 * of data; the gaps from the stamp of one to the next's, with a station's
 * other PPDU between them, and by their length (b67_ul_gap_us[]); the
 * stations' other PPDUs of QoS data and nulls, their time; the events, the
 * frames posted on queue 0x25, back and lost; the time of all TX statuses.
 */
#define B67_UL_GAPS			7

enum b67_ulc {
	B67_ULC_TRIGS,
	B67_ULC_TRIGS_BACK,
	B67_ULC_TRIG_STATUSES,
	B67_ULC_TRIG_1USER,
	B67_ULC_TRIG_2USERS,
	B67_ULC_TB_PPDUS,
	B67_ULC_TB_US,
	B67_ULC_TB_MPDUS,
	B67_ULC_TB_GAP_SU,
	B67_ULC_TB_GAP,
	B67_ULC_SU_PPDUS = B67_ULC_TB_GAP + B67_UL_GAPS,
	B67_ULC_SU_US,
	B67_ULC_EVENTS,
	B67_ULC_POSTED,
	B67_ULC_BACK,
	B67_ULC_LOST,
	B67_ULC_TX_US,
	B67_ULCS,
};

/*
 * Of each station (b67_ul_sta_counts()): the statuses of its triggers while
 * it is a user; its HE TB PPDUs, their time, its MPDUs of data and QoS nulls
 * in them; its other PPDUs, their time, its MPDUs of data in them; to it,
 * the frames taken from mac80211, the TX statuses, their MPDUs, those acked
 * and suppressed, and their time.
 */
enum b67_uls {
	B67_ULS_TRIGS,
	B67_ULS_TB_PPDUS,
	B67_ULS_TB_US,
	B67_ULS_TB_MPDUS,
	B67_ULS_TB_NULLS,
	B67_ULS_SU_PPDUS,
	B67_ULS_SU_US,
	B67_ULS_SU_MPDUS,
	B67_ULS_DL_FRAMES,
	B67_ULS_DL_STATUSES,
	B67_ULS_DL_MPDUS,
	B67_ULS_DL_ACKED,
	B67_ULS_DL_SUPP,
	B67_ULS_DL_US,
	B67_ULSS,
};

/*
 * The counters at the last of the survey's once-a-second ticks, and those
 * of the period that it ended; of each station by its slot, while it is the
 * one that it was. With the mutex held.
 */
struct b67_ul_stats {
	u64 tick_ns;			/* Monotonic, or 0: none since the up */
	u32 period_ms;
	u32 at[B67_ULCS];
	u32 last[B67_ULCS];
	struct {
		bool on;
		u32 gen;
		u32 at[B67_ULSS];
		u32 last[B67_ULSS];
	} sta[B67_STAS];
};

/*
 * Overrides of umsched's words, for A/B tests (file ul, b67_ul_knobs[]): a
 * bit and a value of each one set
 */
#define B67_UL_KNOBS			19

struct b67_ul_knobs {
	unsigned long set;
	u16 val[B67_UL_KNOBS];
};

/*
 * What a per-user TX status of a trigger had (ofdma-ul.md 9.2.1, 9.3 [M]): the
 * trigger's Common Info, bits 39:0, its User Info, bits 31:12 in place, as
 * B67_TRIG_* have them, and the UL target RSSI
 */
struct b67_ul_trig {
	u64 ci;
	u32 ui;
	u8 rssi;
};

struct b67_ul {
	/* With the mutex held */
	unsigned int n;			/* Users; read in the RX path too */
	u8 slot[B67_UL_USERS_MAX];	/* Theirs, in the order of the list */
	u32 gen[B67_UL_USERS_MAX];
	u16 list[B67_UL_LIST];		/* As PSM-X has it */
	bool broken;			/* An event failed: none until the down */
	/* Since the probe */
	unsigned int admissions;	/* Events */
	unsigned int evictions;
	unsigned int admitted;		/* Users */
	unsigned int evicted;
	unsigned int failed;		/* Events that failed */
	unsigned int gated;		/* Users active, not admitted: no records */
	unsigned int dropped;		/* Users let go without an event */
	struct work_struct work;	/* b67_ul_step(), when dirty */
	/* In the RX path, since the up */
	unsigned int rx_tb;		/* MPDUs of HE TB PPDUs */
	unsigned int rx_tb_trig;	/* Of them with their trigger's rate */
	unsigned int rx_tb_last;	/* With their user's last trigger's */
	/* Of b67_ul_ppdu(): enum b67_ulc's, and the last HE TB PPDU's stamp */
	u32 rx_tb_ppdus;
	u32 rx_tb_us;
	u32 rx_su_ppdus;
	u32 rx_su_us;
	u32 tb_gaps[B67_UL_GAPS];
	u32 tb_gap_su;
	u32 tb_stamp;
	bool tb_stamped;
	bool su_since;			/* A station's other PPDU since it */
	/*
	 * With the mutex held: set, those of the start (b67_ul_latch()), and
	 * the fields last written, set or not
	 */
	struct b67_ul_knobs knobs;
	struct b67_ul_knobs knobs_on;
	struct b67_ul_knobs knobs_wrote;
	/* umsched's mcs of the records, if fixed (9.2.1 s6a) */
	bool mcs_fixed;
	u8 mcs;
	struct b67_ul_stats stats;
};

/* A station's (re)association request: its VHT MPDU length, or 0 */
struct b67_assoc {
	u8 addr[ETH_ALEN];
	u16 mpdu;
};

/* The countdown of mac80211 whose count a BSS's template has */
enum b67_cntdwn {
	B67_CNTDWN_NONE,
	B67_CNTDWN_CSA,			/* Of a channel switch */
	B67_CNTDWN_COLOR,		/* Of a BSS color change */
};

/* The BSS color change announcement of count 0 after a change (b67_color_end()) */
enum b67_color_end {
	B67_COLOR_END_NONE,
	B67_COLOR_END_DUE,		/* Until mac80211's beacon after */
	B67_COLOR_END_GIVEN,		/* For the next whole write */
	B67_COLOR_END_IN,		/* Written, its beacon not yet sent */
	B67_COLOR_END_OUT,		/* Sent: the next write is without it */
};

/* A BSS's beacon, as its template has it */
struct b67_beacon {
	bool written;			/* The template, since the start */
	u64 tbtt;			/* Whose count it has */
	u64 first;			/* The first after the write */
	u16 len;			/* Of the frame in the image below */
	u16 tim;			/* Its offset */
	/* Those of mac80211's counts of a countdown in it, or 0 */
	u16 cntdwn[IEEE80211_MAX_CNTDWN_COUNTERS_NUM];
	u8 ssid_len;
	bool hidden;			/* The SSID */
	bool privacy;			/* Its capability bit */
	/* Of a color change that ended: its announcement of count 0 */
	enum b67_color_end color_end;
	u8 color;			/* The new color */
	/* Of its stations' records in a color change (b67_rec_color()) */
	u8 rec_color;
	bool rec_new;			/* Taken at count 1, until the end */
	/*
	 * Of a BSS that beacons for nontransmitted ones (ax_mbssid): the bits
	 * of their group frames in its TIM, by BSSID index, for the next
	 * write, and those of the image (b67_tim_nontx())
	 */
	u16 nontx;
	u16 nontx_in;
	/*
	 * EMA (ax_ema, b67_ema()): the profile periodicity of the set, 0
	 * without (b67_ema_period()); the image's beacon of the set, its turn
	 * (b67_beacon_ema()); the BSSID indexes of the profiles in it
	 */
	u8 ema_period;
	u8 ema_turn;
	u16 profiles;
	/* A TPC Report element in the image, which ax_tpc fills */
	bool tpc;
	/*
	 * Beacon protection (ax_bcnprot, b67_bcnprot()): a BIGTK set whose
	 * MME is not in an image yet (b67_ap_bigtk()); the image's MME
	 */
	bool bigtk;
	bool prot;
	/*
	 * Of a protected image: the bytes of its MME at the end, 0 where it is
	 * written without (b67_beacon_dtim()); how many were
	 */
	u8 mme;
	unsigned int bare;
	/*
	 * HOST_BROADCAST_PS_BUFFERING (ax_bcnprot): mac80211's group frames
	 * posted (b67_tx_buffered_bc()); the DTIMs of a protected image with its
	 * group bit and none on 0x24, and without it and some (b67_bss_decide())
	 */
	unsigned int drained;
	unsigned int group_none;
	unsigned int group_wait;
	/*
	 * Of a protected image of a DTIM: its decision for the group frames
	 * taken, the cookie written, and its bit for SHM 0x322
	 * (b67_bss_decide()); until the next image
	 */
	bool group_in;
	bool group_bit;
	u8 tpl[B67_TPL_SIZE] __aligned(4);
};

/*
 * A BSS, which mac80211 keeps with its AP interface: the first one (struct
 * b67_ap's first) or one in addition. Its beacon, SSID and link record are
 * its own; the TBTT, the channel and the slots of the stations are of the
 * first one.
 */
struct b67_bss {
	struct ieee80211_vif *vif;
	unsigned long dirty;		/* B67_AP_BEACON */

	/* The rest with the mutex held */
	bool on;			/* Of one in addition (else ap.on) */
	u8 n;				/* In addition: in mbss[] */
	u8 idx;				/* BSS index */
	u8 slot;			/* Of its link record */
	u16 key;			/* Key word of its link record */
	struct b67_beacon beacon;
	enum b67_cntdwn cntdwn;		/* Of the count in the template */
	unsigned int updates;		/* Since the start */
	unsigned int late;
	unsigned int counts;		/* Written alone, late */
	unsigned int groups;		/* DTIMs with group frames */
	/*
	 * Of a nontransmitted BSS of a multiple BSSID set (ax_mbssid): the BSS
	 * whose beacons have its profile, else NULL; read without the mutex
	 * too (b67_bss_beacon_dirty()). Its BSSID index in the set.
	 */
	struct b67_bss *tx;
	u8 bssid_index;
	/*
	 * Whether the host holds its group frames for after a DTIM
	 * (b67_bss_hold()); whether they go after the transmitted BSS's DTIM
	 * beacon of ap->group_tbtt, whose TIM has its bit (b67_group_arm());
	 * the frames posted at its releases
	 */
	bool held;
	bool group_armed;
	unsigned int group_frames;
};

struct b67_ap {
	struct b67_bss *first;		/* Of the AP interface, or NULL */
	unsigned long dirty;		/* B67_AP_* but B67_AP_BEACON */

	spinlock_t assoc_lock;		/* The requests */
	struct b67_assoc assoc[B67_ASSOCS];

	/* The rest with the mutex held */
	bool on;
	u16 beacon_int;			/* In TU */
	u32 basic_rates;
	bool short_slot;
	bool moved;			/* Beacons wait for the new channel's */
	bool due;			/* A write waits; read without the mutex */
	u64 sent;			/* The TBTT of the last BEACON_TX_OK */
	unsigned int acks;		/* Passes with one for it */
	u16 bsses;			/* SHM N_BSS: beacons of a TBTT */
	u64 free;			/* The TSF from which templates are free */
	/*
	 * The TBTT of the DTIM beacon after which the group frames of
	 * nontransmitted BSSes go, or U64_MAX (b67_group_release())
	 */
	u64 group_tbtt;
	unsigned int group_late;	/* Releases at a later pass */
	u8 dtim_period;
	u16 beacus;			/* SHM 0x2c: the last-started BSS's */
	u16 beacus_len;			/* Of its frame then */
	/*
	 * The beacons' rate, of the band's, from the first BSS's start
	 * (ax_bcnrate): NULL for none, the lowest basic rate (b67_basic_low())
	 */
	const struct ieee80211_rate *bcn_rate;
	struct b67_bss *mbss[B67_MBSS];		/* The others, or NULL */

	struct b67_rc_mask mask;	/* Of the stations' rates */
	DECLARE_BITMAP(slots, B67_STAS);
	struct b67_sta *sta[B67_STAS];		/* NULL as it leaves */
	u8 sta_addr[B67_STAS][ETH_ALEN];
	/* Slots whose AMT row has their address: one of each address */
	DECLARE_BITMAP(rows, B67_STAS);
	unsigned int rows_moved;	/* To another slot, since the probe */
	DECLARE_BITMAP(dozing, B67_STAS);	/* Says the PMQ */
	u8 again[B67_STAS];		/* Frames posted again: times, a wake */
	/* For frames in flight, of a station that left, or of a key */
	DECLARE_BITMAP(kept, B67_STAS);		/* Slots: their records */
	DECLARE_BITMAP(key_kept, B67_STAS);	/* Their keys */
	unsigned int kept_slots;	/* Since the probe */
	unsigned int kept_keys;
	unsigned int keys_refused;
	/*
	 * Replaced pairwise keys (ax_ptk0): slots whose key is in the second
	 * entry of their pair (B67_KEY_STA2()), and keys since the probe: set
	 * after another of their station, of which those that waited for
	 * frames in flight, switched to after them, and taken away by
	 * mac80211 before
	 */
	DECLARE_BITMAP(key_second, B67_STAS);
	unsigned int keys_replaced;
	unsigned int keys_waited;
	unsigned int keys_switched;
	unsigned int keys_cancelled;
	int suppressed;			/* Slot whose frames are, or -1 */
	/* The first BSS's group key before its start (b67_key_group_early()) */
	struct ieee80211_key_conf *key_early;
	struct b67_ofdma ofdma;
	struct b67_ul ul;

	unsigned int tbtt;		/* Since the start */
	unsigned int dtim_tbtt;
	/* Of those two, the ones against the TSF's DTIM count (b67_dtim_count()) */
	unsigned int dtim_off;
	unsigned int beacons;
	unsigned int merged;		/* TBTTs with fewer of them */
	unsigned int pmq_on;
	unsigned int pmq_off;
	unsigned int pmq_other;
	/* Since the up, popped while no BSS runs; the head of the last one */
	unsigned int pmq_alone;
	u32 pmq_alone_head;
	unsigned int suppressions;
	/* Of b67_op_release_buffered_frames(), under the pull lock */
	unsigned int releases[2];	/* For PS-Polls, for triggers */
	unsigned int released;		/* Frames posted */
	unsigned int release_empty;	/* Without a frame */
	unsigned int release_unsent;	/* Whose last frame was not posted */
	unsigned int release_nulls;	/* mac80211's QoS nulls for the end */
	unsigned int release_awake;	/* For a station that does not doze */
	/*
	 * DTIM_TBTT passes too late for their TBTT, which write no SHM 0x322
	 * (b67_dtim_late()); writes of 0x322 at the fetch of a DTIM's images
	 * (b67_groups_early()); protected images of a DTIM with the group bit
	 * whose 0x322 bit was not written by its TBTT; fetches for the TBTT of
	 * such an image put off to the next (b67_beacon_kept())
	 */
	unsigned int dtim_late;
	unsigned int group_early;
	unsigned int group_missed;
	unsigned int dtim_kept;
	u32 dtim_pos;			/* Of the last one, in us */
	u32 dtim_pos_min;
	u32 dtim_pos_max;
	int sent_pos;			/* Of BEACON_TX_OK, from the TBTT */
	int sent_pos_min;
	int sent_pos_max;
};

/* Of struct b67_mgd_ps: set in the RX poll, the TX status and the TBTT tick */
enum {
	B67_PS_POLL,		/* A PS-Poll is out: awake up to the next beacon */
	B67_PS_BEACON,		/* Awake for a beacon that may be a DTIM's */
	B67_PS_CAB,		/* A DTIM beacon has the group bit: awake */
	B67_PS_REVERT,		/* A Null of PM 1 was not acknowledged */
	B67_PS_PERIOD,		/* The AP's DTIM period changed: SHM 0x12 */
	B67_PS_TBTT,		/* The TBTTs wait for a beacon of the association */
};

/*
 * Power save of the station interface, with ax_staps (b67_mgd_ps_work()):
 * mac80211's Nulls and PS-Polls to its AP, which the work posts after it has
 * written maccontrol's HPS and WAKE for them; and the wake for a DTIM's group
 * frames (b67_mgd_ps_tick())
 */
struct b67_mgd_ps {
	struct work_struct work;
	struct sk_buff_head held;	/* For the work to post */
	unsigned long flags;		/* BIT(B67_PS_*) */

	/* With the mutex held */
	bool conf;			/* mac80211's IEEE80211_CONF_PS */
	bool hps;			/* The PM bit of the last Null */
	bool tbtt;			/* The AP's TBTTs written */
	/* Since the association */
	unsigned int nulls[2];		/* Posted, by their PM bit */
	unsigned int polls;		/* PS-Polls posted */
	unsigned int reverts;		/* HPS cleared at a Null not acked */
	unsigned int dozes;		/* WAKE cleared */

	/*
	 * With the lock held, in the RX poll and at the TBTT tick: B67_PS_BEACON
	 * and B67_PS_CAB are set and cleared under it too. A TBTT is the TSF
	 * over the interval, modulo 2^32.
	 */
	spinlock_t lock;
	u32 tick_tbtt;			/* Of the last tick */
	u32 beacon_tbtt;		/* Of the AP's last beacon */
	u32 dtim_tbtt;			/* A DTIM's, from that beacon */
	u8 dtim_period;			/* From that beacon; 0: none yet */
	/* Since the association */
	unsigned int ticks;		/* TBTT ticks */
	unsigned int ticks_late;	/* Of which after their TBTT */
	unsigned int sta_ticks;		/* DTIM_TBTT interrupts: STA ticks */
	unsigned int waits;		/* Awake for a beacon that may be a DTIM's */
	unsigned int unseen;		/* Of which the beacon was not seen */
	unsigned int cabs;		/* DTIM beacons with the group bit */
	unsigned int cab_frames;	/* Group frames while awake for them */
	unsigned int cab_timeouts;	/* Woken without the last group frame */
};

/*
 * The infrastructure station interface, which is alone with the monitor ones
 * (sta-mode.md), or with AP interfaces in AP+STA (b67_mgd_add()). Its AP is a
 * station in a slot, as a client of an AP is.
 */
struct b67_mgd {
	struct ieee80211_vif *vif;	/* The station interface, or NULL */

	/* Written with the mutex held */
	bool on;			/* Associated */

	/* In the RX poll, since the association */
	unsigned int beacons;		/* Of its BSS */
	s32 offset;			/* Of the last: see b67_mgd_rx() */
	s32 offset_min;
	s32 offset_max;

	struct b67_mgd_ps ps;
};

/*
 * Spatial reuse (OBSS-PD) of the radio, with ax_sr (b67_sr_update()): what
 * mac80211's interfaces ask, and what is written. With the mutex held.
 */
/* Of spatial reuse: the SRG's part */
struct b67_sr_srg {
	bool on;			/* SRG Information of every interface */
	s8 min;				/* SRG OBSS-PD min and max, dBm */
	s8 max;
	u64 colors;			/* SRG BSS Color Bitmap: bit n colour n */
	u64 bssids;			/* SRG Partial BSSID Bitmap */
};

struct b67_sr {
	bool on;			/* Written on, since the up */
	s8 nsrg_max;			/* While on: the non-SRG OBSS-PD max, dBm */
	u16 options;			/* While on: SHM 0x3f6 */
	struct b67_sr_srg srg;		/* While on: as written */
	/* While on, debugfs's words of 0x3f6 and the flag instead (U-SR2) */
	bool test;
	u16 test_options;
	bool test_flag;
	/* Of the last merge: the interfaces, the first one's settings */
	u8 sources;
	bool differ;			/* Another one's are not the same */
	struct ieee80211_he_obss_pd pd;
	unsigned int ons;		/* Since the probe */
	unsigned int offs;
};

#define B67_NOISE_SAMPLES		16

/* Of a channel, in us; its last valid noise samples, in 1/100 dBm */
struct b67_survey {
	u64 time;
	u64 tx;
	u64 bss_rx;
	u64 busy;
	s16 noise[B67_NOISE_SAMPLES];
	u8 noise_n;			/* Of them, up to B67_NOISE_SAMPLES */
	u8 noise_pos;			/* The next to write */
	u16 noise_chanspec;		/* That they were taken on */
};

/* The counters and the TSF where an interval of the survey began */
struct b67_survey_at {
	u32 tx;
	u32 bss_rx;
	u32 rx_busy;
	u64 tsf;
};

/*
 * The TX-stall watchdog's values: policy, not the hardware's. Its period; how
 * long frames may wait in the rings without a TX status, ax_tx_watch_ms's
 * default (iwlwifi takes 2500 ms; the longest gap between TX statuses seen
 * under load is 75.7 ms, FULL.md 7.122).
 */
#define B67_TX_WATCH_MS			500
#define B67_TX_STALL_MS			2000
/*
 * Of a restart at a stall, policy values too: the time that mac80211's
 * replay may take, to its reconfig_complete; after the third restart in a
 * row, each waits until B67_TX_HOLD_MS after the one before; after the fifth,
 * none. A row ends after B67_TX_CALM_MS without a restart.
 */
#define B67_TX_REPLAY_MS		2000
#define B67_TX_RESTARTS_HOLD		3
#define B67_TX_RESTARTS_MAX		5
#define B67_TX_HOLD_MS			60000
#define B67_TX_CALM_MS			600000

/*
 * Of the fast restart at a microcode fatal error (ax_fatal), policy values:
 * at most B67_FATAL_FAST of them in B67_FATAL_FAST_MS. Another one in that
 * time gets a stall's restart, within its limits.
 */
#define B67_FATAL_FAST			3
#define B67_FATAL_FAST_MS		30000

/* Why the watch restarts the core */
enum b67_restart_why {
	B67_RESTART_STALL,		/* A TX stall */
	B67_RESTART_FATAL,		/* A fatal error, in a stall's form */
	B67_RESTART_FATAL_FAST,		/* A fatal error, at once */
};

/*
 * Microcode fatal errors (ax_fatal; rates-vht-he.md 8.5.4): the thread's log
 * of the last one, with the IRQ lock; the counts and the restart's flags with
 * the wiphy lock
 */
struct b67_fatal {
	struct wiphy_work work;		/* The restart, queued by the thread */
	u64 at;				/* Its pass's start, in ns */
	u32 status;			/* 0x128's bits of it */
	u32 psmx_status;		/* 0x1C0 */
	u32 psm_pos[2];			/* 0x154, twice */
	u32 psmx_pos[2];		/* 0x1D0, twice, if 0x1C0 has TIMER0 */
	u32 phy_debug;			/* 0x158 */
	/* The jiffies of the last B67_FATAL_FAST fast restarts, in a ring */
	unsigned long fast_at[B67_FATAL_FAST];
	bool down;			/* The down of a fast restart: no waits */
	bool keep;			/* Its up: the VASIP and SMC kept */
	/* Since the probe */
	unsigned int seen;		/* By the thread */
	unsigned int alone;		/* PHY_G_CHANGED without the PSM-X's */
	unsigned int fast;		/* Fast restarts */
	unsigned int fallbacks;		/* Restarts in a stall's form */
	unsigned int ignored;		/* Not on: stopped, restarting, wedged */
};

enum b67_watch_state {
	B67_WATCH_ON,			/* Sampling, while started */
	B67_WATCH_RESTARTING,		/* Stopped: mac80211's start is due */
	B67_WATCH_RESTARTED,		/* Started: its reconfig_complete is due */
	B67_WATCH_WEDGED,		/* No sample and no restart, until the reload */
};

/* Of b67_tx_watch(), with the wiphy lock */
struct b67_watch {
	struct wiphy_delayed_work work;	/* Each B67_TX_WATCH_MS while started */
	enum b67_watch_state state;
	unsigned int status;		/* The TX statuses of the last sample */
	unsigned long since;		/* Its last progress, in jiffies */
	unsigned long last;		/* The last restart, in jiffies */
	bool stalled;			/* Since then, and counted */
	bool held;			/* Its restart waits, and is counted */
	unsigned int row;		/* Restarts in a row */
	/* Since the probe */
	unsigned int stalls;
	unsigned int restarts;
	unsigned int replayed;		/* Restarts that mac80211 completed */
	unsigned int holds;
	unsigned int wedged;
	/*
	 * No beamforming until the reload: a stall came while a station had
	 * beamformed rates or was a user of DL OFDMA (b67_watch_txbf()). Read
	 * without the wiphy lock.
	 */
	bool txbf_off;
	/* The slots of those stations; set before txbf_off */
	DECLARE_BITMAP(txbf_slots, B67_STAS);
	bool txbf_dl;			/* One was a user; set before it too */
	bool txbf_fatal;		/* At a fatal error; set before it too */
	enum b67_restart_why why;	/* Of the last restart */
	struct b67_fatal fatal;
};

struct b67_wl {
	struct bcmn_device *core;
	const struct b67_chip *chip;
	/* The entries whose frames the RX status reports decrypted with a key */
	DECLARE_BITMAP(rx_keys, B67_RX_KEYS);
	unsigned int rx_key_last;	/* ac_key.c: the slot last taken */
	/*
	 * Of each of those, set before its bit: the algorithm of its key word
	 * (B67_KEYW_ALGO), and the length of the MIC that its frames keep
	 */
	u8 rx_algo[B67_RX_KEYS];
	u8 rx_mic[B67_RX_KEYS];
	const struct firmware *fw[B67_NR_FW];
	u16 state;			/* B67_STATE_* (lmac.h) */
	bool mac_held;			/* Off in a restart, until mac80211 is done */
	struct b67_phy_ac ac;
	struct b67_ac_dev *ac_dev;	/* ac.c's, of a chip with ac */
	struct b67_phy_ax ax;
	u16 chanspec;
	int power;			/* Its limit in dBm, INT_MAX if none */
	/* While a level below the least target waits for the loop's index */
	struct delayed_work power_work;
	unsigned int power_polls;	/* Reads left, 0 if none waits */
	/* The level of the stations' records at a visit's start, in dBm */
	int visit_power;
	u16 rts_thresh;			/* mac80211's, for SHM 0x54 (ax_rtsth) */
	struct work_struct jobs_work;	/* Of B67_AP_JOBS */
	u8 addr[ETH_ALEN];
	/* For the BSSes, then a station interface's (AP+STA) */
	struct mac_address addrs[1 + B67_MBSS + 1];
	/* AP and station interfaces together (ax_apsta), from the probe */
	bool apsta;
	struct ieee80211_iface_limit if_limits[2];
	struct ieee80211_iface_combination if_comb;

	struct ieee80211_hw *hw;
	struct ieee80211_supported_band sband;
	struct ieee80211_sband_iftype_data iftype_data[2];	/* AP, station */
	struct ieee80211_channel channels[B67_CHANNELS_MAX];
	u32 filter;			/* Receive filter bits of maccontrol */
	struct mutex mutex;		/* The MAC's set-up and records while up */
	struct b67_ap ap;
	struct b67_mgd mgd;
	struct b67_sr sr;
	bool up;
	bool tuned;			/* While up: to the chanspec */
	u16 visit;			/* While up: of a scan, the chanspec, or 0 */
	bool scan;			/* mac80211's, between its start and end */
	/*
	 * mac80211's EDCF parameters of each AC since the start
	 * (b67_conf_tx()), whole, as its MU EDCA ones are in them
	 */
	struct ieee80211_tx_queue_params qos[IEEE80211_NUM_ACS];
	u8 qos_given;			/* The ACs of qos, by BIT(ac) */
	u8 qos_due;			/* Given, not uploaded yet */
	unsigned int switches;		/* Of the channel, since the up */
	unsigned int switch_errs;
	u32 switch_us_max;
	unsigned int visits;		/* Since the up */
	unsigned int visit_errs;
	u32 visit_tx_us_max;		/* Of a visit's TX power and record */
	u64 visit_tx_us;
	unsigned int visit_limited;	/* Visits at a limit of the power */
	unsigned int visit_tx_errs;	/* Visits with no TX */
	unsigned int visit_late;	/* Ways back before a visit's TX status */
	atomic_t visit_probes;		/* Probe requests posted on visits */
	atomic_t visit_unsent;		/* Probe requests not posted */
	atomic_t visit_drops;		/* Other frames on a visit */
	/* TX power insertion (ax_tpc), since the probe */
	atomic_t tpc_filled;		/* Frames whose fields were filled */
	atomic_t tpc_unread;		/* Protected action frames */
	struct b67_survey survey[B67_CHANNELS_MAX];	/* As the channels */
	struct b67_survey_at survey_at;
	int survey_idx;			/* The channel of survey_at, or -1 */
	u16 survey_chanspec;		/* That survey_at was read on */
	unsigned int survey_drops;	/* Intervals not taken */
	struct delayed_work survey_work;	/* Each second, while up */
	struct delayed_work noise_work;	/* The read of a noise sample */
	int noise_idx;			/* The channel of the sample asked, or -1 */
	u16 noise_chanspec;		/* That it was asked on */
	unsigned long noise_at;		/* In jiffies, when it was asked */
	unsigned int noise_tries;	/* Asked in a row, those before failed */
	unsigned int noise_samples;	/* Valid ones */
	unsigned int noise_aborted;	/* With B67_NOISE_INVALID */
	unsigned int noise_empty;	/* Of 0 */
	unsigned int noise_torn;	/* Changed in each read */
	unsigned int noise_missed;	/* Without B67_IRQ_NOISESAMPLE_OK */
	unsigned int noise_given_up;	/* At a switch, before they were due */
	bool started;			/* mac80211 takes frames */
	struct b67_watch watch;
	/*
	 * mac80211's RX and its TX statuses, which must not run at once: each
	 * ieee80211_rx_list() and ieee80211_tx_status_ext() under it, per
	 * frame, so that neither waits behind the other's batch
	 */
	spinlock_t rx_lock;
	/*
	 * RX and TX status in NAPI, on a dummy netdev named after the wiphy:
	 * the M2M line's hard handler schedules the RX NAPI, the 802.11 line's
	 * the TX NAPI at TX_OK; each poll unmasks its source
	 */
	struct net_device *napi_dev;
	struct napi_struct rx_napi;
	struct napi_struct tx_napi;
	struct hrtimer rx_repoll;	/* For a frame status word */
	bool napi_on;			/* Enabled, from the IRQs' up to their down */
	bool napi_set;			/* Threaded, at the first up */
	bool rx_gro;			/* debugfs: frames to the stack by GRO, else as lists */
	unsigned int rx_polls;		/* Since the up */
	unsigned int rx_polls_full;	/* That took all of their budget */
	unsigned int rx_polls_stopped;	/* After B67_RX_POLL_US */
	unsigned int tx_polls;
	unsigned int tx_polls_full;	/* That left statuses for the next */
	spinlock_t pull_lock;		/* Rounds over mac80211's TX queues */
	struct b67_pulls pulls[IEEE80211_NUM_ACS];
	struct b67_pull_lag status_lag;	/* From a TX status's interrupt */
	/* With ax_tx_pull_worker, the wakes of the TX queues wake a thread */
	struct task_struct *pull_task;
	atomic_long_t pull_woken;	/* The ACs woken that it is to take */
	u64 pull_woken_at;		/* When the first of them was */
	struct b67_pull_worker worker;	/* With the pull lock */

	unsigned long last_rx;		/* Jiffies of the last frame, or the up */

	struct b67_rx *rx;
	struct b67_tx *tx;
	struct b67_txrec *txrec;	/* With transmission on */
	struct b67_radar *radar;	/* Of a 5 GHz core with ax_dfs */
	struct b67_phy_ax_watch *phywatch;	/* With ax_phywatch */
	struct b67_bfgap *bfgap;	/* With ax_dbg_gapdump or ax_dbg_gapw */
	struct dentry *dfs;
	u32 dfs_sp1;			/* What the sp1 file shows */
	u32 dfs_sp1_len;
	bool ht_dynamic;

	spinlock_t irq_lock;		/* The IRQ state and masks below */
	bool irq_on;			/* The handlers may touch the cores */
	u32 irq_mask;			/* 802.11 core interrupt mask when on */
	/*
	 * Of irq_mask, masked while their handling runs: TX_OK from the hard
	 * handler to the TX poll's end, the others to the thread's
	 */
	u32 irq_held;
	u32 irq_reason;			/* For the thread */
	u32 irq_soft;			/* B67_CTL_*: its kicks */
	u64 tx_irq_at;			/* The last TX_OK's, as irq_at */
	bool tx_irq_new;		/* Not polled since */
	struct b67_lat tx_lat;		/* TX_OK to the poll's FIFO read */
	struct b67_lat ap_lat;		/* A beacon or timer bit to b67_ap_irq() */
	struct b67_lat ap_mutex;	/* Its waits for the mutex */
	unsigned int ctl_kicks;
	unsigned int irqs[B67_IRQS];		/* Requested, or 0 */
	char irq_name[B67_IRQS][32];
	unsigned int irq_handled;
	unsigned int irq_none;
	unsigned int irq_rx;
	unsigned int irq_tx;
	unsigned int irq_timer;
	/* Of the thread: from the hard handler to its start, and its runs */
	u64 irq_at;			/* In ns, of the fast monotonic clock */
	unsigned int irq_threads;
	u64 irq_wait_us;
	u64 irq_run_us;
	u32 irq_wait_max;
	u32 irq_run_max;
};

static inline u16 b67_read16(struct b67_wl *wl, u16 offset)
{
	return bcmn_read16(wl->core, offset);
}

static inline void b67_write16(struct b67_wl *wl, u16 offset, u16 value)
{
	bcmn_write16(wl->core, offset, value);
}

static inline void b67_maskset16(struct b67_wl *wl, u16 offset, u16 mask,
				 u16 set)
{
	b67_write16(wl, offset, (b67_read16(wl, offset) & mask) | set);
}

static inline u32 b67_read32(struct b67_wl *wl, u16 offset)
{
	return bcmn_read32(wl->core, offset);
}

static inline void b67_write32(struct b67_wl *wl, u16 offset, u32 value)
{
	bcmn_write32(wl->core, offset, value);
}

/* Selects a word of a memory: @offset is the index of the word */
static inline void b67_shm_control_word(struct b67_wl *wl, u16 routing,
					u16 offset)
{
	b67_write32(wl, B67_MMIO_SHM_CONTROL, (u32)routing << 16 | offset);
}

static inline void b67_maskset32(struct b67_wl *wl, u16 offset, u32 mask,
				 u32 set)
{
	b67_write32(wl, offset, (b67_read32(wl, offset) & mask) | set);
}

static inline bool b67_band_2g(const struct b67_wl *wl)
{
	return b67_chanspec_2g(wl->chanspec);
}

/*
 * Whether a P2P group owner's or client's interface is on the core (ax_p2p,
 * b67_op_add_interface()): an AP's BSS or the station interface with
 * vif->p2p. With the mutex held.
 */
static inline bool b67_p2p_on(const struct b67_wl *wl)
{
	const struct b67_ap *ap = &wl->ap;
	unsigned int n;

	if (wl->mgd.vif && wl->mgd.vif->p2p)
		return true;
	if (ap->first && ap->first->vif->p2p)
		return true;
	for (n = 0; n < B67_MBSS; n++)
		if (ap->mbss[n] && ap->mbss[n]->vif->p2p)
			return true;
	return false;
}

/* The PHY's chanspec: that of a visit, or of the BSS */
static inline u16 b67_phy_chanspec(const struct b67_wl *wl)
{
	return wl->visit ? wl->visit : wl->chanspec;
}

/*
 * The lowest of the basic rates that b67_basic_rates() wrote last: the first
 * BSS's while the AP is on, the station interface's alone. Without any, the
 * band's lowest, CCK 1 MBit/s on 2.4 GHz and OFDM 6 on 5 GHz, the lowest of
 * the mandatory ones, which b67_basic_rates() takes then. The beacons' rate
 * without hostapd's beacon_rate (b67_beacon_rate()) and the fixed-rate slot's
 * (b67_txrec_load_rate_at()).
 */
static inline const struct ieee80211_rate *
b67_basic_low(const struct b67_wl *wl)
{
	u32 basic = wl->ap.basic_rates & GENMASK(wl->sband.n_bitrates - 1, 0);

	return &wl->sband.bitrates[basic ? __ffs(basic) : 0];
}

/* The BSS index of one of our BSSIDs, its low nibble */
static inline unsigned int b67_bss_idx(const u8 *bssid)
{
	return bssid[ETH_ALEN - 1] % B67_BSSES;
}

/*
 * The station of the first slot from *@slot on that has one, which *@slot is
 * then; NULL after the last. For a walk of the stations of @ap in the order
 * of their slots: for (slot = 0; (s = b67_sta_next(ap, &slot)); slot++).
 */
static inline struct b67_sta *b67_sta_next(const struct b67_ap *ap,
					   unsigned int *slot)
{
	for (; *slot < B67_STAS; (*slot)++)
		if (ap->sta[*slot])
			return ap->sta[*slot];
	return NULL;
}

/* The mac80211 station that @s is the driver's part of */
static inline struct ieee80211_sta *b67_sta_to_sta(const struct b67_sta *s)
{
	return container_of((void *)s, struct ieee80211_sta, drv_priv);
}

/*
 * The longest A-MPDU that a station takes in PPDUs of @format (B67_FORMAT_*),
 * as a power of two: that of HT, or of VHT if it has that; of HE with HE's
 * extension, as ath11k's (802.11ax: with VHT 2^(20 + it) - 1, as VHT's
 * exponent is 7, else 2^(16 + it) - 1, as HT's is 3). That the extension adds
 * to VHT's exponent in the link record's word is inferred (b67_sta_agg()).
 */
static inline unsigned int b67_sta_ampdu_log(const struct ieee80211_sta *sta,
					     u8 format)
{
	const struct ieee80211_link_sta *link = &sta->deflink;
	unsigned int len;

	len = IEEE80211_HT_MAX_AMPDU_FACTOR + link->ht_cap.ampdu_factor;
	if (link->vht_cap.vht_supported)
		len = IEEE80211_HT_MAX_AMPDU_FACTOR +
		      u32_get_bits(link->vht_cap.cap,
				   IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK);
	if (format == B67_FORMAT_HE)
		len += u8_get_bits(link->he_cap.he_cap_elem.mac_cap_info[3],
				   IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_MASK);
	return len;
}

/*
 * The bandwidth of a station's records, IEEE80211_STA_RX_BW_*: mac80211's that
 * they were written for, and not wider than the channel; with the mutex held
 */
static inline u8 b67_sta_bw(const struct b67_wl *wl, const struct b67_sta *s)
{
	return min_t(u8, s->bw, b67_chanspec_bw(wl->chanspec));
}

/* Whether @fc is of QoS data with a payload, not of a QoS null */
static inline bool b67_is_qos_data(__le16 fc)
{
	return ieee80211_is_data_qos(fc) && ieee80211_is_data_present(fc);
}

/* Of HE; of the BSS of an interface */
static inline u8 b67_vif_color(const struct ieee80211_vif *vif)
{
	const struct cfg80211_he_bss_color *color =
		&vif->bss_conf.he_bss_color;

	return color->enabled ? color->color : 0;
}

/*
 * Of the stations' records of the BSS of an interface, whose template has B:
 * in a color change, which mac80211 starts with the color disabled, the one
 * from before it until count 1, then the new one (b67_color_one())
 */
static inline u8 b67_rec_color(const struct ieee80211_vif *vif,
			       const struct b67_beacon *b)
{
	return vif->bss_conf.color_change_active ? b->rec_color :
						   b67_vif_color(vif);
}

/* Of the BSS of a station */
static inline u8 b67_sta_color(const struct b67_wl *wl,
			       const struct b67_sta *s)
{
	if (s->mgd)
		return b67_vif_color(wl->mgd.vif);
	return b67_rec_color(s->bss->vif, &s->bss->beacon);
}

/*
 * Whether the stations may have records: those of an AP that is on, or the AP
 * of the station interface. With the mutex held.
 */
static inline bool b67_peers_on(const struct b67_wl *wl)
{
	return wl->ap.on || wl->mgd.vif;
}

/*
 * The level of the PHY's TX power tables in force, which the TX records have:
 * that of the least target while a level below it waits (b67_power_work())
 */
static inline int b67_power_now(const struct b67_wl *wl)
{
	return wl->power_polls ? B67_PHY_AX_POWER_FLOOR : wl->power;
}

/* Jiffies since the last frame; it can be newer than the jiffies read here */
static inline unsigned long b67_rx_idle(const struct b67_wl *wl)
{
	return max_t(long, jiffies - READ_ONCE(wl->last_rx), 0);
}

/* Any context. A nontransmitted BSS's profile is in its transmitted BSS's. */
static inline void b67_bss_beacon_dirty(struct b67_bss *bss)
{
	struct b67_bss *tx = READ_ONCE(bss->tx);

	set_bit(B67_AP_BEACON, &(tx ?: bss)->dirty);
}

void b67_ap_job(struct b67_ap *ap, unsigned int job);

static inline void b67_ap_rates_dirty(struct b67_ap *ap)
{
	b67_ap_job(ap, B67_AP_RATES);
}

static inline void b67_ap_kept_dirty(struct b67_ap *ap)
{
	b67_ap_job(ap, B67_AP_KEPT);
}

static inline void b67_ap_links_dirty(struct b67_ap *ap)
{
	b67_ap_job(ap, B67_AP_LINKS);
}

static inline void b67_ap_ofdma_dirty(struct b67_ap *ap)
{
	set_bit(B67_AP_OFDMA, &ap->dirty);
}

static inline void b67_ap_ul_dirty(struct b67_ap *ap)
{
	set_bit(B67_AP_UL, &ap->dirty);
}

void b67_ofdma_settled(struct b67_wl *wl, struct b67_sta *s);

#endif /* B67_B67_H_ */
