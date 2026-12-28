/* SPDX-License-Identifier: GPL-2.0 */
#ifndef B67_PHY_AC_H_
#define B67_PHY_AC_H_

#include <linux/types.h>

#include "phy_common.h"

/*
 * The AC-PHY of the BCM4366c0 (802.11 core rev 65): PHY type 0xb, rev 33,
 * four RF cores, radio ID 0x03eb rev 0x21. Its registers are reached through
 * the 802.11 core as the AX-PHY's are, with the same per-core stride and bit
 * 14 of a write for every core.
 */

#define B67_PHY_AC_BBCFG			0x001
#define  B67_PHY_AC_BBCFG_RSTCCA		0x4000	/* Reset CCA */
#define B67_PHY_AC_BANDCTL			0x003
#define  B67_PHY_AC_BANDCTL_5GHZ		0x0100
#define B67_PHY_AC_CORECAP			0x00b
#define  B67_PHY_AC_CORECAP_CORES		0x0007	/* Number of RF cores */
#define B67_PHY_AC_TABLE_ID			0x00d
#define B67_PHY_AC_TABLE_OFFSET			0x00e
#define B67_PHY_AC_TABLE_DATA_LO		0x00f
#define B67_PHY_AC_TABLE_DATA_HI		0x010
#define B67_PHY_AC_TABLE_DATA_WIDE		0x011	/* 48-bit cells */
#define B67_PHY_AC_TPC				0x070
#define  B67_PHY_AC_TPC_ON			0xe000
#define B67_PHY_AC_CLASSCTL			0x140	/* As b43's */
#define  B67_PHY_AC_CLASSCTL_CCKEN		0x0001
#define  B67_PHY_AC_CLASSCTL_OFDMEN		0x0002
#define  B67_PHY_AC_CLASSCTL_BW20		0x0800
#define B67_PHY_AC_RXCORES			0x160
#define B67_PHY_AC_UNK_16C			0x16c
#define B67_PHY_AC_UNK_173			0x173
#define B67_PHY_AC_TBL_GATE			0x19e
#define  B67_PHY_AC_TBL_GATE_BIT0		0x0001	/* Of an RF sequence, of a switch */
#define  B67_PHY_AC_TBL_GATE_LOCK		0x0002
#define B67_PHY_AC_SUBBAND			0x30f
#define  B67_PHY_AC_SUBBAND_PRIMARY		0xc000	/* As B67_CHANSPEC_SB */
#define B67_PHY_AC_CCA_OFF			0x339	/* 0: off, 0x0fff: on */
#define B67_PHY_AC_RFSEQ_MODE			0x400
#define  B67_PHY_AC_RFSEQ_MODE_CORES		0x0001	/* RF core override */
#define  B67_PHY_AC_RFSEQ_MODE_TROVER		0x0002	/* Trigger override */
#define B67_PHY_AC_RFSEQ_CORES			0x401
#define  B67_PHY_AC_RFSEQ_CORES_TX		0x000f
#define B67_PHY_AC_RFSEQ_TRIGGER		0x402
#define  B67_PHY_AC_RFSEQ_RX2TX			0x0001
#define  B67_PHY_AC_RFSEQ_TX2RX			0x0002
#define  B67_PHY_AC_RFSEQ_RESET2RX		0x0020
#define B67_PHY_AC_RFSEQ_STATUS			0x403	/* The trigger's bits, until done */
#define B67_PHY_AC_RFCTL_CMD			0x408	/* As b43's B43_PHY_AC_RFCTL_CMD */
/*
 * The hardware's TX power loop of core 0, the others' at the core stride,
 * as the AX-PHY's (phy_ax.h): its estimate, and the index it starts from,
 * which a channel switch writes from the estimate
 */
#define B67_PHY_AC_TPC_EST			0x640	/* Read only */
#define  B67_PHY_AC_TPC_EST_VALID		0x8000	/* New since the last read */
#define  B67_PHY_AC_TPC_EST_INDEX		0x7f00
#define  B67_PHY_AC_TPC_EST_POWER		0x007f	/* In 0.25 dBm */
#define B67_PHY_AC_TPC_START			0x644
#define  B67_PHY_AC_TPC_START_SET		0x1000
#define  B67_PHY_AC_TPC_START_INDEX		0x007f
#define  B67_PHY_AC_TPC_START_INIT		0x0032	/* The index of an init */
/* Its power on 5 GHz, in 0.25 dBm: the RT-AC86U's mean and 2 dB */
#define  B67_PHY_AC_TPC_START_LEVEL		0x004c
#define B67_PHY_AC_TPC_TARGET			0x646
#define  B67_PHY_AC_TPC_TARGET_POWER		0x007f	/* In 0.25 dBm */
#define  B67_PHY_AC_TPC_TARGET_MIN		0x0008	/* The firmware's lowest */
/* The firmware's highest on 2.4 GHz with all four cores (trace D) */
#define  B67_PHY_AC_TPC_TARGET_MAX_2G		0x0020
#define B67_PHY_AC_CLIP				0x6d4	/* Of core 0, as b43's */
#define  B67_PHY_AC_CLIP_OFF			0x4000

/*
 * The resamplers of the channel (phy_ac.c, b67_phy_ac_sfo_setup() and
 * _farrow_setup()): the SFO's, as b43's B43_PHY_AC_BW1A to BW6, and the
 * Farrow resampler's deltaphase of core 0, twice, as b43's on the AC-PHY
 * rev 1 and the AX-PHY's
 */
#define B67_PHY_AC_BW1A				0x371
#define B67_PHY_AC_BW2				0x372
#define B67_PHY_AC_BW3				0x373
#define B67_PHY_AC_BW4				0x374
#define B67_PHY_AC_BW5				0x375
#define B67_PHY_AC_BW6				0x376
#define B67_PHY_AC_FARROW_DPHASE_HI		0x602
#define B67_PHY_AC_FARROW_DPHASE_LO		0x603
#define B67_PHY_AC_FARROW_DPHASE2_HI		0x606
#define B67_PHY_AC_FARROW_DPHASE2_LO		0x607

/* At 160 MHz B67_PHY_AC_BW1A to BW6 of each core, at the core stride */
#define B67_PHY_AC_CORE_BW1A			0x1750
#define B67_PHY_AC_CORE_BW4			0x1753

#define B67_PHY_AC_CORE_STRIDE			0x200
#define B67_PHY_AC_ALL_CORES			0x4000	/* Of a write, for every core */
#define B67_PHY_AC_CORES			4
#define B67_PHY_AC_OFDM_RATES			8
#define B67_PHY_AC_MCS				10	/* Of VHT, of one stream */
#define B67_PHY_AC_BWS				4	/* 20, 40, 80 and 160 MHz */
#define B67_PHY_AC_CLASSES			8	/* Modulation and coding */

/*
 * The 802.11 core rev 65's register of the PHY's clock on the MAC's side,
 * where rev 129 has B67_MMIO_WEPCTL's bits (b43's B43_MMIO_PSM_PHY_HDR)
 */
#define B67_MMIO_PSM_PHY_HDR			0x492
#define  B67_PSM_PHY_HDR_CLOCK_EN		0x0002
#define  B67_PSM_PHY_HDR_FORCE_CLK		0x0004
#define  B67_PSM_PHY_HDR_UNK_8000		0x8000
/* Unknown: b67_phy_ac_tssi_gpio() sets their bits on 2.4 GHz, as trace A */
#define B67_PHY_AC_MMIO_UNK_6B4			0x6b4
#define B67_PHY_AC_MMIO_UNK_6B8			0x6b8

/*
 * The offset of each RF core in turn, of the PHY's registers and of the
 * radio's (radio_20693.h), at the same stride
 */
#define for_each_core(co) \
	for ((co) = 0; (co) < B67_PHY_AC_CORES * B67_PHY_AC_CORE_STRIDE; \
	     (co) += B67_PHY_AC_CORE_STRIDE)

/* Table 0x30's control cell: 0 while the VASIP program goes in, then 4 */
#define B67_PHY_AC_VASIP_CTL			0x8000

struct b67_wl;

struct b67_phy_ac {
	/* Of the polls, since the probe */
	unsigned int timeouts;
	/* The last one programmed, 0 before the first */
	u16 chanspec;
	/* The radar detector armed once: an up keeps it so */
	bool radar;
	/*
	 * The entry of table 0x70 the TX gains were last taken from: a switch
	 * takes the nominal one of the chanspec before it, as the calibration
	 * after it
	 */
	u16 txgain_index;
	/*
	 * Each RF core's TSSI with nothing transmitted, of the last init or
	 * calibration; [1] at 160 MHz, 0 if not measured since the init
	 */
	u16 idle_tssi[2][B67_PHY_AC_CORES];
	/* The microcode's patch level: some shared memory words move with it */
	u16 ucode_patch;
	/* The band of the chanspec being programmed, or of the last one */
	bool band_2g;
	/* A TX power loop had no TSSI: b67_phy_ac_tpc_check() */
	bool tpc_lost;
	/* 160 MHz since the last init: a switch leaves some of it at 20 MHz */
	bool was_160;
	/* Both VASIP files are there: each up loads them (and it beamforms) */
	bool vasip;
	/*
	 * Of each OFDM rate, from 6 Mbit/s on: its power under the target, as
	 * PHY TX control word 1 has it (b43's B43_TXH_AC_PHY1_TXPWR_OFFSET)
	 */
	u16 rate_po[B67_PHY_AC_OFDM_RATES];
	/* And of each MCS, the same for any number of streams */
	u16 mcs_po[B67_PHY_AC_BWS][B67_PHY_AC_MCS];
};

/*
 * The entry points check the core's state (lmac.h, B67_REQUIRE()) in the
 * firmware's order: the init, a switch, a calibration and the temperature
 * with the MAC suspended
 */
bool b67_phy_ac_chanspec_known(u16 chanspec);
int b67_phy_ac_init_chanspec(struct b67_wl *wl, u16 chanspec);
int b67_phy_ac_switch_chanspec(struct b67_wl *wl, u16 chanspec);
void b67_phy_ac_set_power(struct b67_wl *wl, int dbm);
bool b67_phy_ac_tpc_check(struct b67_wl *wl);
void b67_phy_ac_tpc_hold(struct b67_wl *wl);
void b67_phy_ac_tpc_start_target(struct b67_wl *wl);
bool b67_phy_ac_vasip_ok(struct b67_wl *wl);
bool b67_phy_ac_radar_known(u16 chanspec);

/*
 * phy_ac.c's, for phy_ac_cal.c and radio_20693.c: a poll of a PHY or radio
 * register counts in timeouts when it fails
 */
int b67_phy_ac_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val);
int b67_phy_ac_radio_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val);
void b67_phy_ac_mac_check(struct b67_wl *wl);
void b67_phy_ac_reset_cca(struct b67_wl *wl);
u8 b67_phy_ac_rxchain(struct b67_wl *wl);
u8 b67_phy_ac_rxcores(struct b67_wl *wl);
unsigned int b67_phy_ac_txchains(struct b67_wl *wl);
void b67_phy_ac_cal_rxcores(struct b67_wl *wl);
void b67_phy_ac_carrier_search(struct b67_wl *wl, bool on);
int b67_phy_ac_rfseq(struct b67_wl *wl, u16 trigger);
void b67_phy_ac_override_clear(struct b67_wl *wl);
void b67_phy_ac_override_set(struct b67_wl *wl);
void b67_phy_ac_06ba_pulse(struct b67_wl *wl);

/* A TX gain: table 0x07's words of an RF core, and its multiplier */
struct b67_phy_ac_gain {
	u16 rf[3];
	u16 bbmult;
};

/* phy_ac_cal.c */
void b67_phy_ac_txgain_load(struct b67_wl *wl, unsigned int core, u16 index);
void b67_phy_ac_txgain_set(struct b67_wl *wl, unsigned int core, u16 index,
			   const struct b67_phy_ac_gain *gain);
u16 b67_phy_ac_txgain_nominal(u16 chanspec);
void b67_phy_ac_idle_tssi(struct b67_wl *wl);
int b67_phy_ac_idle_tssi_160(struct b67_wl *wl);
void b67_phy_ac_idle_tssi_restore(struct b67_wl *wl, bool w160);
bool b67_phy_ac_160(u16 chanspec);
void b67_phy_ac_tempsense(struct b67_wl *wl, u32 *sum);
int b67_phy_ac_calibrate(struct b67_wl *wl);

#endif /* B67_PHY_AC_H_ */
