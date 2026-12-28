/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_RADIO_20693_H_
#define B67_RADIO_20693_H_

#include <linux/types.h>

struct b67_ac_bw_2g;
struct b67_ac_chan_2g;
struct b67_radio_20693_bw;
struct b67_radio_20693_chan;
struct b67_wl;

/*
 * The radio 20693 of the BCM4366c0, ID 0x03eb rev 0x21. A block of
 * registers per RF core from 0x000, 0x200 apart as the PHY's, and one per
 * pair of cores from 0x800, of their PLL.
 */
#define B67_RADIO_20693_CORE_STRIDE		0x200
#define B67_RADIO_20693_PLLS			2

/* Its revision and its ID */
#define B67_RADIO_20693_REV			0x000
#define  B67_RADIO_20693_REV_21			0x0021
#define B67_RADIO_20693_ID			0x001
#define  B67_RADIO_20693_ID_20693		0x03eb

/* In place of a core's offset: a write to every core */
#define B67_RADIO_20693_ALL_CORES		0xc00

/* The offset of each PLL's block in turn */
#define for_each_pll(co) \
	for ((co) = 0; (co) < B67_RADIO_20693_PLLS * B67_RADIO_20693_CORE_STRIDE; \
	     (co) += B67_RADIO_20693_CORE_STRIDE)

/*
 * The PLL's ratio to the channel's centre frequency, 2 / 15 of it in 16.16,
 * as the AX's radio 20704 has it in 1 / 75 (B67_RADIO_AX_PLL_INT): exact on
 * every chanspec of the captures
 */
#define B67_RADIO_20693_PLL_INT			0x810
#define B67_RADIO_20693_PLL_FRAC		0x811
#define B67_RADIO_20693_FREQ			0x953	/* The centre, MHz */

/* Inference: the VCO's calibration, its result and its status */
#define B67_RADIO_20693_VCOCAL_RES		0x94d
#define B67_RADIO_20693_VCOCAL_STAT		0x94e
#define  B67_RADIO_20693_VCOCAL_DONE		0x0001

/* Inference: the RC calibration's engine, as b43's of the radio 2069 */
#define B67_RADIO_20693_RCCAL_CFG0		0x87a
#define  B67_RADIO_20693_RCCAL_CFG0_EN		0x0001
#define B67_RADIO_20693_RCCAL_CFG1		0x87b
#define  B67_RADIO_20693_RCCAL_CFG1_START	0x0001
#define B67_RADIO_20693_RCCAL_CFG2		0x87c
#define B67_RADIO_20693_RCCAL_STAT		0x87d
#define  B67_RADIO_20693_RCCAL_STAT_DONE	0x0001
#define B67_RADIO_20693_RCCAL_RES		0x87e	/* And on, one a register */

/*
 * The rows of a chanspec and of its bandwidth, gen.py's (test/b67_phy_ac):
 * the PLL's ratio and the centre frequency are not in them,
 * b67_radio_20693_pll_tune() computes them
 */
const struct b67_radio_20693_chan *b67_radio_20693_find(u16 chanspec);
const struct b67_radio_20693_bw *b67_radio_20693_bw(u16 chanspec);

void b67_radio_20693_defaults(struct b67_wl *wl);
void b67_radio_20693_cals(struct b67_wl *wl);
void b67_radio_20693_off(struct b67_wl *wl);
void b67_radio_20693_pll1_on(struct b67_wl *wl);
void b67_radio_20693_8a5_pulse(struct b67_wl *wl);
void b67_radio_20693_pll_tune(struct b67_wl *wl,
			      const struct b67_radio_20693_chan *rc,
			      const struct b67_ac_chan_2g *g, unsigned int freq,
			      const struct b67_radio_20693_chan *rc2,
			      unsigned int freq2, bool width);
void b67_radio_20693_vcocal(struct b67_wl *wl, unsigned int plls, u16 *res);
void b67_radio_20693_lo_on(struct b67_wl *wl, bool width, bool split);
void b67_radio_20693_lpf(struct b67_wl *wl,
			 const struct b67_radio_20693_bw *rbw,
			 const struct b67_ac_bw_2g *g, unsigned int mhz);

/* gen.py: begin */
struct b67_radio_20693_chan {
	u16 chanspec;
	u16 radio_962;
	u16 radio_95a;
	u16 radio_95b;
	u16 radio_957;
	u16 radio_81f;
	u16 radio_818;
	u16 radio_813;
	u16 radio_814;
	u16 radio_8a1;
	u16 radio_8a2;
	u16 radio_8a3;
	u16 radio_8a4;
	u16 radio_cb1;
	u16 radio_c52;
	u16 radio_e08;
	u16 radio_e04;
	u16 radio_c3c;
};

struct b67_radio_20693_bw {
	u16 radio_0b6;
	u16 radio_0b6_2;
	u16 radio_0e5;
	u16 radio_0e5_2;
	u16 radio_0e6;
	u16 radio_0e6_2;
	u16 radio_0e1;
	u16 radio_0ec;
	u16 radio_0ec_2;
	u16 radio_0ed;
	u16 radio_0e4;
	u16 radio_0ef;
	u16 radio_0ef_2;
	const u16 *radio_0fb;
};
/* gen.py: end */

#endif /* B67_RADIO_20693_H_ */
