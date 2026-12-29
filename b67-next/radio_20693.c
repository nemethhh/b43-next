// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The radio 20693 of the BCM4366c0
 *
 * Its own steps of the AC-PHY's init and switch, which phy_ac.c calls in its
 * phases, in the firmware's order: its defaults after the reset, its
 * calibrations, the PLL's tuning to a channel with the VCO's calibration and
 * the LOs, the filters of a bandwidth. The values of each chanspec and of
 * each bandwidth are generated (test/b67_phy_ac/gen.py); where the meaning
 * of a register is not known it stays a number.
 */

#include "b67.h"
#include "phy_ac.h"
#include "radio_20693.h"
#include "tables_phy_ac_2g.h"

/*
 * The radio's defaults, written after its reset: those of each RF core,
 * then those of each PLL
 */
static const u16 b67_radio_20693_defaults_core[][2] = {
	{ 0x02f, 0x0008 }, { 0x04b, 0x0e00 }, { 0x04e, 0x010e },
	{ 0x059, 0x0b0b }, { 0x05e, 0x0d0f }, { 0x060, 0x010e },
	{ 0x081, 0x0200 }, { 0x08d, 0x2000 }, { 0x0b1, 0x0007 },
	{ 0x0b2, 0x381c }, { 0x0b3, 0x07c0 }, { 0x0b4, 0x000f },
	{ 0x0bb, 0x0250 }, { 0x0bd, 0x0200 }, { 0x0c0, 0x0018 },
	{ 0x0c1, 0x4008 }, { 0x0c2, 0x0044 }, { 0x0c3, 0x0008 },
	{ 0x0c5, 0x0090 }, { 0x0c8, 0x000c }, { 0x0ca, 0x0068 },
	{ 0x0cc, 0x0004 }, { 0x0f6, 0x00ff },
};

static const u16 b67_radio_20693_defaults_pll[][2] = {
	{ 0x803, 0x0033 }, { 0x804, 0x2100 }, { 0x808, 0x01c8 },
	{ 0x812, 0x0066 }, { 0x821, 0x0004 }, { 0x822, 0x0048 },
	{ 0x894, 0x0014 }, { 0x895, 0x001d }, { 0x89c, 0x0007 },
	{ 0x89e, 0x0099 }, { 0x8a1, 0x0ee6 }, { 0x8a2, 0x1dc4 },
	{ 0x8a3, 0x003b }, { 0x8a4, 0x003b }, { 0x8a7, 0xc924 },
	{ 0x8a9, 0xc924 }, { 0x8ab, 0xc924 }, { 0x8ad, 0xc924 },
	{ 0x8ae, 0x0080 }, { 0x8f8, 0x00ff }, { 0x987, 0x000f },
};

/* gen.py: begin */
static const u16 b67_radio_20693_0fb[82] = {
	0x00ff, 0x00ff, 0x00ff, 0x00ff, 0x00c0, 0x00ff, 0x00ff, 0x00ff,
	0x00b7, 0x00b5, 0x0097, 0x0081, 0x00e5, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0014, 0x001d, 0x0028, 0x0034, 0x0034, 0x0034,
	0x0034, 0x001d, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0020,
	0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0040, 0x0040, 0x0040, 0x0040,
	0x005b, 0x006c, 0x0080, 0x0080, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x00b5, 0x0080, 0x005a, 0x0040, 0x002d, 0x0020, 0x0017,
	0x0000, 0x0100, 0x00b5, 0x0080, 0x005b, 0x0040, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0080, 0x001f, 0x1fe0,
	0xf500, 0x00ff,
};

static const u16 b67_radio_20693_0fb_2[82] = {
	0x00ff, 0x00e1, 0x00b9, 0x0081, 0x005d, 0x00ff, 0x00ad, 0x0082,
	0x006d, 0x005d, 0x004c, 0x0041, 0x0073, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0016, 0x0016, 0x001b, 0x001d, 0x001d, 0x001f,
	0x0020, 0x000f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0020,
	0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0040, 0x0040, 0x0040, 0x004c,
	0x005b, 0x006c, 0x0080, 0x0080, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x00b5, 0x0080, 0x005a, 0x0040, 0x002d, 0x0020, 0x0017,
	0x0000, 0x0100, 0x00b5, 0x0080, 0x005b, 0x0040, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0080, 0x001f, 0x1fe0,
	0xf500, 0x00ff,
};

static const u16 b67_radio_20693_0fb_3[82] = {
	0x00c2, 0x0086, 0x005d, 0x00ff, 0x00be, 0x0088, 0x005f, 0x0043,
	0x0037, 0x002e, 0x0026, 0x0020, 0x0039, 0x0000, 0x0000, 0x0000,
	0x000b, 0x000e, 0x000e, 0x000e, 0x000e, 0x000e, 0x000e, 0x000d,
	0x000d, 0x0007, 0x0000, 0x0000, 0x0000, 0x0020, 0x0020, 0x0020,
	0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0000,
	0x0000, 0x0000, 0x0040, 0x0040, 0x0040, 0x0040, 0x0040, 0x004c,
	0x005b, 0x006c, 0x0080, 0x0080, 0x0000, 0x0000, 0x0000, 0x016b,
	0x0100, 0x00b6, 0x0080, 0x005a, 0x0040, 0x002d, 0x0020, 0x0017,
	0x0000, 0x0100, 0x00b5, 0x0080, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0080, 0x0007, 0x1ff8,
	0xf500, 0x00ff,
};

static const struct b67_radio_20693_chan b67_radio_20693_chans[] = {
	{
		.chanspec = 0xd024,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff5,
		.radio_814 = 0xf5fb,
		.radio_8a1 = 0x19a6,
		.radio_8a2 = 0x1f44,
		.radio_8a3 = 0x006b,
		.radio_8a4 = 0x005b,
		.radio_cb1 = 0x0009,
		.radio_c52 = 0x0bbe,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd028,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff4,
		.radio_814 = 0xf4fa,
		.radio_8a1 = 0x19a6,
		.radio_8a2 = 0x1f44,
		.radio_8a3 = 0x006b,
		.radio_8a4 = 0x005b,
		.radio_cb1 = 0x0009,
		.radio_c52 = 0x0bb3,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd02c,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff3,
		.radio_814 = 0xf3f9,
		.radio_8a1 = 0x19a6,
		.radio_8a2 = 0x1f44,
		.radio_8a3 = 0x006b,
		.radio_8a4 = 0x005b,
		.radio_cb1 = 0x0009,
		.radio_c52 = 0x0bad,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd030,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff2,
		.radio_814 = 0xf2f8,
		.radio_8a1 = 0x1786,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0bad,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd034,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x063c,
		.radio_813 = 0xfff1,
		.radio_814 = 0xf1f7,
		.radio_8a1 = 0x1786,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0aad,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd038,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xfff0,
		.radio_814 = 0xf0f6,
		.radio_8a1 = 0x1586,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0a9c,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd03c,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xffef,
		.radio_814 = 0xeff5,
		.radio_8a1 = 0x1566,
		.radio_8a2 = 0x1ec4,
		.radio_8a3 = 0x005b,
		.radio_8a4 = 0x004b,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0a9c,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd040,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xffee,
		.radio_814 = 0xeef4,
		.radio_8a1 = 0x1566,
		.radio_8a2 = 0x1ec4,
		.radio_8a3 = 0x005b,
		.radio_8a4 = 0x004b,
		.radio_cb1 = 0x0007,
		.radio_c52 = 0x0a9b,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0600,
	},
	{
		.chanspec = 0xd064,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073e,
		.radio_813 = 0xf6e6,
		.radio_814 = 0xe6ec,
		.radio_8a1 = 0x0f06,
		.radio_8a2 = 0x1e04,
		.radio_8a3 = 0x0043,
		.radio_8a4 = 0x0033,
		.radio_cb1 = 0x0006,
		.radio_c52 = 0x0778,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd068,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf5e6,
		.radio_814 = 0xe6eb,
		.radio_8a1 = 0x0f06,
		.radio_8a2 = 0x1e04,
		.radio_8a3 = 0x0043,
		.radio_8a4 = 0x0033,
		.radio_cb1 = 0x0006,
		.radio_c52 = 0x0767,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd06c,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf4e5,
		.radio_814 = 0xe5eb,
		.radio_8a1 = 0x0ee6,
		.radio_8a2 = 0x1dc4,
		.radio_8a3 = 0x003b,
		.radio_8a4 = 0x002b,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0767,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd070,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf3e4,
		.radio_814 = 0xe4ea,
		.radio_8a1 = 0x0ce6,
		.radio_8a2 = 0x1dc4,
		.radio_8a3 = 0x003b,
		.radio_8a4 = 0x002b,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0767,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd074,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf2e3,
		.radio_814 = 0xe3e9,
		.radio_8a1 = 0x0cc6,
		.radio_8a2 = 0x1d84,
		.radio_8a3 = 0x0033,
		.radio_8a4 = 0x002b,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0667,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd078,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf2e2,
		.radio_814 = 0xe2e8,
		.radio_8a1 = 0x0cc6,
		.radio_8a2 = 0x1d84,
		.radio_8a3 = 0x0033,
		.radio_8a4 = 0x002b,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0657,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd07c,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0740,
		.radio_813 = 0xf1e1,
		.radio_814 = 0xe1e7,
		.radio_8a1 = 0x0cc6,
		.radio_8a2 = 0x1d84,
		.radio_8a3 = 0x0033,
		.radio_8a4 = 0x0023,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0656,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd080,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0740,
		.radio_813 = 0xf0e1,
		.radio_814 = 0xe1e6,
		.radio_8a1 = 0x0ac6,
		.radio_8a2 = 0x1d84,
		.radio_8a3 = 0x0033,
		.radio_8a4 = 0x0023,
		.radio_cb1 = 0x0005,
		.radio_c52 = 0x0556,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd084,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0740,
		.radio_813 = 0xefe0,
		.radio_814 = 0xe0e5,
		.radio_8a1 = 0x0aa6,
		.radio_8a2 = 0x1d44,
		.radio_8a3 = 0x002b,
		.radio_8a4 = 0x0023,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0555,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd088,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0740,
		.radio_813 = 0xeedf,
		.radio_814 = 0xdfe5,
		.radio_8a1 = 0x0aa6,
		.radio_8a2 = 0x1d44,
		.radio_8a3 = 0x002b,
		.radio_8a4 = 0x0023,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0555,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd08c,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xedde,
		.radio_814 = 0xdee4,
		.radio_8a1 = 0x08a6,
		.radio_8a2 = 0x1d44,
		.radio_8a3 = 0x002b,
		.radio_8a4 = 0x001b,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0555,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd090,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xecdd,
		.radio_814 = 0xdde3,
		.radio_8a1 = 0x0886,
		.radio_8a2 = 0x1d04,
		.radio_8a3 = 0x0023,
		.radio_8a4 = 0x001b,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0555,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd095,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xebdc,
		.radio_814 = 0xdce2,
		.radio_8a1 = 0x0886,
		.radio_8a2 = 0x1d04,
		.radio_8a3 = 0x0023,
		.radio_8a4 = 0x001b,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0444,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd099,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xeadc,
		.radio_814 = 0xdce1,
		.radio_8a1 = 0x0886,
		.radio_8a2 = 0x1d04,
		.radio_8a3 = 0x0023,
		.radio_8a4 = 0x001b,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0444,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd09d,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0742,
		.radio_813 = 0xeadb,
		.radio_814 = 0xdbe0,
		.radio_8a1 = 0x0666,
		.radio_8a2 = 0x1cc4,
		.radio_8a3 = 0x001b,
		.radio_8a4 = 0x0013,
		.radio_cb1 = 0x0003,
		.radio_c52 = 0x0433,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd0a1,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0742,
		.radio_813 = 0xe9da,
		.radio_814 = 0xdae0,
		.radio_8a1 = 0x0666,
		.radio_8a2 = 0x1cc4,
		.radio_8a3 = 0x001b,
		.radio_8a4 = 0x0013,
		.radio_cb1 = 0x0003,
		.radio_c52 = 0x0333,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd0a5,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0742,
		.radio_813 = 0xe8d9,
		.radio_814 = 0xd9df,
		.radio_8a1 = 0x0666,
		.radio_8a2 = 0x1cc4,
		.radio_8a3 = 0x001b,
		.radio_8a4 = 0x0013,
		.radio_cb1 = 0x0003,
		.radio_c52 = 0x0333,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0800,
	},
	{
		.chanspec = 0xd826,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff4,
		.radio_814 = 0xf4fb,
		.radio_8a1 = 0x19a6,
		.radio_8a2 = 0x1f44,
		.radio_8a3 = 0x006b,
		.radio_8a4 = 0x005b,
		.radio_cb1 = 0x0009,
		.radio_c52 = 0x0bb8,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0400,
	},
	{
		.chanspec = 0xd82e,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff3,
		.radio_814 = 0xf3f9,
		.radio_8a1 = 0x1986,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0bad,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0400,
	},
	{
		.chanspec = 0xd897,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xebdc,
		.radio_814 = 0xdce2,
		.radio_8a1 = 0x0886,
		.radio_8a2 = 0x1d04,
		.radio_8a3 = 0x0023,
		.radio_8a4 = 0x001b,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0444,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0400,
	},
	{
		.chanspec = 0xd89f,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0742,
		.radio_813 = 0xe9da,
		.radio_814 = 0xdae0,
		.radio_8a1 = 0x0666,
		.radio_8a2 = 0x1cc4,
		.radio_8a3 = 0x001b,
		.radio_8a4 = 0x0013,
		.radio_cb1 = 0x0003,
		.radio_c52 = 0x0433,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0400,
	},
	{
		.chanspec = 0xe02a,
		.radio_962 = 0x0006,
		.radio_95a = 0x0800,
		.radio_95b = 0x0900,
		.radio_957 = 0x13ce,
		.radio_81f = 0x0078,
		.radio_818 = 0x063b,
		.radio_813 = 0xfff4,
		.radio_814 = 0xf3fa,
		.radio_8a1 = 0x19a6,
		.radio_8a2 = 0x1f44,
		.radio_8a3 = 0x006b,
		.radio_8a4 = 0x005b,
		.radio_cb1 = 0x0009,
		.radio_c52 = 0x0ba8,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0200,
	},
	{
		.chanspec = 0xe03a,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xfff0,
		.radio_814 = 0xf0f6,
		.radio_8a1 = 0x1586,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0a9c,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0200,
	},
	{
		.chanspec = 0xe06a,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x073f,
		.radio_813 = 0xf5e5,
		.radio_814 = 0xe5eb,
		.radio_8a1 = 0x0ee6,
		.radio_8a2 = 0x1dc4,
		.radio_8a3 = 0x003b,
		.radio_8a4 = 0x0033,
		.radio_cb1 = 0x0006,
		.radio_c52 = 0x0767,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0200,
	},
	{
		.chanspec = 0xe08a,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0740,
		.radio_813 = 0xeedf,
		.radio_814 = 0xdfe4,
		.radio_8a1 = 0x08a6,
		.radio_8a2 = 0x1d44,
		.radio_8a3 = 0x002b,
		.radio_8a4 = 0x0023,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0555,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0200,
	},
	{
		.chanspec = 0xe09b,
		.radio_962 = 0x0009,
		.radio_95a = 0x0400,
		.radio_95b = 0x0500,
		.radio_957 = 0x1644,
		.radio_81f = 0x0068,
		.radio_818 = 0x0741,
		.radio_813 = 0xeadb,
		.radio_814 = 0xdbe1,
		.radio_8a1 = 0x0886,
		.radio_8a2 = 0x1d04,
		.radio_8a3 = 0x0023,
		.radio_8a4 = 0x0013,
		.radio_cb1 = 0x0004,
		.radio_c52 = 0x0444,
		.radio_e08 = 0x0000,
		.radio_e04 = 0x0040,
		.radio_c3c = 0x0200,
	},
};

/* By b67_chanspec_bw() */
static const struct b67_radio_20693_bw b67_radio_20693_bws[] = {
	{	/* 20 MHz */
		.radio_0b6 = 0x0020,
		.radio_0b6_2 = 0x0010,
		.radio_0e5 = 0x0010,
		.radio_0e5_2 = 0x0800,
		.radio_0e6 = 0x0008,
		.radio_0e6_2 = 0x0800,
		.radio_0e1 = 0x0010,
		.radio_0ec = 0x0009,
		.radio_0ec_2 = 0x0480,
		.radio_0ed = 0x000b,
		.radio_0e4 = 0x0a80,
		.radio_0ef = 0x0002,
		.radio_0ef_2 = 0x0020,
		.radio_0fb = b67_radio_20693_0fb,
	},
	{	/* 40 MHz */
		.radio_0b6 = 0x0020,
		.radio_0b6_2 = 0x0020,
		.radio_0e5 = 0x0020,
		.radio_0e5_2 = 0x1000,
		.radio_0e6 = 0x0010,
		.radio_0e6_2 = 0x1000,
		.radio_0e1 = 0x0027,
		.radio_0ec = 0x0017,
		.radio_0ec_2 = 0x0a80,
		.radio_0ed = 0x0010,
		.radio_0e4 = 0x0540,
		.radio_0ef = 0x0000,
		.radio_0ef_2 = 0x0040,
		.radio_0fb = b67_radio_20693_0fb_2,
	},
	{	/* 80 MHz */
		.radio_0b6 = 0x0000,
		.radio_0b6_2 = 0x0030,
		.radio_0e5 = 0x0060,
		.radio_0e5_2 = 0x6000,
		.radio_0e6 = 0x0040,
		.radio_0e6_2 = 0x4000,
		.radio_0e1 = 0x0280,
		.radio_0ec = 0x0009,
		.radio_0ec_2 = 0x0480,
		.radio_0ed = 0x000b,
		.radio_0e4 = 0x0100,
		.radio_0ef = 0x0002,
		.radio_0ef_2 = 0x0020,
		.radio_0fb = b67_radio_20693_0fb_3,
	},
};
/* gen.py: end */

/*
 * 52/40 and 60/40, as the firmware 10.28.2 of the AP-344 writes them when it is
 * brought up there without a network; on 44/40 it writes that row's values
 */
static const struct b67_radio_20693_chan b67_radio_20693_chans_dfs40[] = {
	{
		.chanspec = 0xd836,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xfff1,
		.radio_814 = 0xf1f7,
		.radio_8a1 = 0x1786,
		.radio_8a2 = 0x1f04,
		.radio_8a3 = 0x0063,
		.radio_8a4 = 0x0053,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0aac,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0400,
	},
	{
		.chanspec = 0xd83e,
		.radio_962 = 0x0005,
		.radio_95a = 0x0780,
		.radio_95b = 0x0880,
		.radio_957 = 0x14fa,
		.radio_81f = 0x0068,
		.radio_818 = 0x073c,
		.radio_813 = 0xffef,
		.radio_814 = 0xeff5,
		.radio_8a1 = 0x1566,
		.radio_8a2 = 0x1ec4,
		.radio_8a3 = 0x005b,
		.radio_8a4 = 0x004b,
		.radio_cb1 = 0x0008,
		.radio_c52 = 0x0a9c,
		.radio_e08 = 0x0080,
		.radio_e04 = 0x0120,
		.radio_c3c = 0x0400,
	},
};

const struct b67_radio_20693_chan *b67_radio_20693_find(u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_radio_20693_chans); i++)
		if (b67_radio_20693_chans[i].chanspec == chanspec)
			return &b67_radio_20693_chans[i];
	for (i = 0; i < ARRAY_SIZE(b67_radio_20693_chans_dfs40); i++)
		if (b67_radio_20693_chans_dfs40[i].chanspec == chanspec)
			return &b67_radio_20693_chans_dfs40[i];
	return NULL;
}

const struct b67_radio_20693_bw *b67_radio_20693_bw(u16 chanspec)
{
	return &b67_radio_20693_bws[b67_chanspec_bw(chanspec)];
}

void b67_radio_20693_defaults(struct b67_wl *wl)
{
	u16 co;

	for_each_core(co)
		b67_radio_write_list(wl, co, b67_radio_20693_defaults_core,
				     ARRAY_SIZE(b67_radio_20693_defaults_core));
	for_each_pll(co)
		b67_radio_write_list(wl, co, b67_radio_20693_defaults_pll,
				     ARRAY_SIZE(b67_radio_20693_defaults_pll));
}

/*
 * Inference: the calibration of each RF core's PMU LDOs: started on every
 * core, then polled on each. A core whose start bit is cleared before its
 * done bit is set keeps the default trim.
 */
static void b67_radio_20693_ldo_cal(struct b67_wl *wl)
{
	unsigned int core;
	u16 co;

	for_each_core(co)
		b67_radio_set(wl, 0x08b + co, 0x00fc);
	for_each_core(co) {
		b67_radio_set(wl, 0x084 + co, 0x0080);
		b67_radio_set(wl, 0x084 + co, 0x0008);
	}
	/* Each core's enable and a PLL's: core 0's the first, the others the second */
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		b67_radio_set(wl, 0x081 + co, 0x0001);
		b67_radio_set(wl, 0x873 + (core ? B67_RADIO_20693_CORE_STRIDE : 0),
			      0x0001);
	}
	for_each_core(co) {
		b67_radio_set(wl, 0x084 + co, 0x0010);
		b67_radio_set(wl, 0x084 + co, 0x0004);
		b67_radio_set(wl, 0x084 + co, 0x0002);
		b67_radio_set(wl, 0x088 + co, 0x0010);
	}
	for_each_core(co) {
		b67_radio_clear(wl, 0x084 + co, 0x0010);
		b67_radio_clear(wl, 0x084 + co, 0x0004);
		b67_radio_clear(wl, 0x084 + co, 0x0002);
		b67_radio_clear(wl, 0x088 + co, 0x0010);
	}
	for_each_core(co) {
		b67_radio_rewrite(wl, 0x087 + co);
		b67_radio_set(wl, 0x084 + co, 0x8000);
		b67_radio_rewrite(wl, 0x086 + co);
		b67_radio_rewrite(wl, 0x083 + co);
	}
	for_each_core(co)
		b67_radio_set(wl, 0x084 + co, 0x4000);
	for_each_core(co)
		b67_radio_clear(wl, 0x084 + co, 0x4000);
	for_each_core(co)
		b67_radio_set(wl, 0x083 + co, 0x0002);
	for_each_core(co)
		b67_radio_set(wl, 0x084 + co, 0x4000);
	for_each_core(co) {
		b67_phy_ac_radio_poll(wl, 0x083 + co, 0x0001, 0x0001);
		b67_radio_clear(wl, 0x084 + co, 0x4000);
	}
	for_each_core(co)
		b67_radio_clear(wl, 0x083 + co, 0x0002);
	for_each_core(co) {
		b67_radio_set(wl, 0x084 + co, 0x0010);
		b67_radio_set(wl, 0x084 + co, 0x0004);
		b67_radio_set(wl, 0x084 + co, 0x0002);
		b67_radio_set(wl, 0x088 + co, 0x0010);
	}
}

/* The radio off: the enables that b67_radio_20693_ldo_cal() leaves on */
void b67_radio_20693_off(struct b67_wl *wl)
{
	unsigned int core;
	u16 co;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_RADIO_20693_CORE_STRIDE;
		b67_radio_clear(wl, 0x088 + co, 0x0010);
		b67_radio_clear(wl, 0x084 + co, 0x001e);
		b67_radio_clear(wl, 0x873 + (core ? B67_RADIO_20693_CORE_STRIDE : 0),
				0x0001);
		b67_radio_clear(wl, 0x081 + co, 0x0001);
	}
}

/*
 * Inference: the resistor calibration: enabled, two reads of its status,
 * its result read and the trim written. The trim's write is of the value
 * it had in the capture: which field takes the result is not known.
 */
static void b67_radio_20693_rcal(struct b67_wl *wl)
{
	b67_radio_set(wl, 0x878, 0x0001);
	b67_radio_set(wl, 0x803, 0x0300);
	b67_radio_rewrite(wl, 0xc6d);
	b67_radio_rewrite(wl, 0xc6e);
	b67_radio_rewrite(wl, 0x070);
	b67_radio_rewrite(wl, 0x071);
	b67_radio_set(wl, 0x072, 0x0001);
	b67_radio_rewrite(wl, 0x878);
	b67_radio_read(wl, 0x878);
	b67_radio_read(wl, 0x878);
	b67_radio_rewrite(wl, 0x877);
	b67_radio_rewrite(wl, 0x877);
	b67_radio_rewrite(wl, 0xc6f);
	b67_radio_clear(wl, 0x072, 0x0001);
	b67_radio_clear(wl, 0x878, 0x0001);
	b67_radio_clear(wl, 0x803, 0x0300);
}

/*
 * What runs between the resistor and the RC calibrations, of the PLL at
 * @pll: an up runs it for PLL 0, a switch to 160 MHz for PLL 1
 */
static void b67_radio_20693_pll_pwron(struct b67_wl *wl, u16 pll)
{
	static const u16 regs_82e[] = {
		0x82e, 0x82e, 0x82e, 0x82e, 0x82e, 0x82e,
	};

	b67_radio_set(wl, 0x803, 0x03c0);
	b67_radio_rewrite_list(wl, pll, regs_82e, ARRAY_SIZE(regs_82e));
	b67_radio_set(wl, 0x81b + pll, 0x0200);
	b67_radio_set(wl, 0x80a + pll, 0x2000);
	b67_radio_set(wl, 0x81b + pll, 0x0100);
	b67_radio_set(wl, 0x81b + pll, 0x0800);
	b67_radio_rewrite(wl, 0x81b + pll);
	b67_radio_rewrite(wl, 0x817 + pll);
	b67_radio_set(wl, 0x828 + pll, 0x0020);
	b67_radio_set(wl, 0x828 + pll, 0x0010);
	b67_radio_rewrite(wl, 0x81b + pll);
	b67_radio_rewrite(wl, 0x82e + pll);
	b67_radio_set(wl, 0x96a + pll, 0x0004);
	b67_radio_set(wl, 0x82e + pll, 0x0400);
	b67_radio_set(wl, 0x82e + pll, 0x0200);
	b67_radio_clear(wl, 0x81c + pll, 0x0001);
	b67_radio_clear(wl, 0x94f + pll, 0x0080);
	b67_radio_set(wl, 0x828 + pll, 0x0100);
	b67_radio_set(wl, 0x828 + pll, 0x0080);
	b67_radio_set(wl, 0x81c + pll, 0x0001);
	b67_radio_set(wl, 0x94f + pll, 0x0080);
	b67_radio_clear(wl, 0x828 + pll, 0x0100);
	b67_radio_clear(wl, 0x828 + pll, 0x0080);
}

/* PLL 1, which an up leaves off, on for 160 MHz */
void b67_radio_20693_pll1_on(struct b67_wl *wl)
{
	b67_radio_20693_pll_pwron(wl, B67_RADIO_20693_CORE_STRIDE);
}

/*
 * One run of the RC calibration's engine, set up by the caller: started,
 * polled, stopped, and @n of its results read. The engine stays enabled.
 */
static void b67_radio_20693_rccal_run(struct b67_wl *wl, unsigned int n)
{
	unsigned int i;

	b67_radio_rewrite(wl, B67_RADIO_20693_RCCAL_CFG0);
	b67_radio_set(wl, B67_RADIO_20693_RCCAL_CFG0, B67_RADIO_20693_RCCAL_CFG0_EN);
	b67_radio_set(wl, B67_RADIO_20693_RCCAL_CFG1,
		      B67_RADIO_20693_RCCAL_CFG1_START);
	b67_phy_ac_radio_poll(wl, B67_RADIO_20693_RCCAL_STAT,
			      B67_RADIO_20693_RCCAL_STAT_DONE,
			      B67_RADIO_20693_RCCAL_STAT_DONE);
	b67_radio_clear(wl, B67_RADIO_20693_RCCAL_CFG1,
			B67_RADIO_20693_RCCAL_CFG1_START);
	for (i = 0; i < n; i++)
		b67_radio_read(wl, B67_RADIO_20693_RCCAL_RES + i);
}

/*
 * Inference: the RC calibration, three runs with two results each and a
 * third of the last, as b43's of the radio 2069 (the LPF's, the ADC's and
 * the DAC buffer's). What takes the results is not known: the capture's
 * later writes are constants.
 */
static void b67_radio_20693_rccal(struct b67_wl *wl)
{
	b67_radio_set(wl, B67_RADIO_20693_RCCAL_CFG0, 0x0020);
	b67_radio_rewrite(wl, B67_RADIO_20693_RCCAL_CFG0);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG1, 0x1300, 0x1000);
	b67_radio_set(wl, B67_RADIO_20693_RCCAL_CFG2, 0x022d);
	b67_radio_20693_rccal_run(wl, 2);
	b67_radio_clear(wl, B67_RADIO_20693_RCCAL_CFG0, B67_RADIO_20693_RCCAL_CFG0_EN);

	b67_radio_rewrite(wl, B67_RADIO_20693_RCCAL_CFG0);
	b67_radio_set(wl, B67_RADIO_20693_RCCAL_CFG0, 0x0010);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG1, 0x6c00, 0x6000);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG2, 0x02dd, 0x00d0);
	b67_radio_20693_rccal_run(wl, 2);
	b67_radio_clear(wl, B67_RADIO_20693_RCCAL_CFG0, B67_RADIO_20693_RCCAL_CFG0_EN);

	b67_radio_clear(wl, B67_RADIO_20693_RCCAL_CFG0, 0x0020);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG0, 0x0018, 0x0008);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG1, 0x1800, 0x0800);
	b67_radio_rmw(wl, B67_RADIO_20693_RCCAL_CFG2, 0x01c4, 0x0104);
	b67_radio_clear(wl, 0xc31, 0x0001);
	b67_radio_set(wl, 0xc3e, 0x0008);
	b67_radio_20693_rccal_run(wl, 3);
	b67_radio_clear(wl, 0xc3e, 0x0008);
	b67_radio_clear(wl, B67_RADIO_20693_RCCAL_CFG0, B67_RADIO_20693_RCCAL_CFG0_EN);
}

/* The radio's calibrations of an up, after its defaults */
void b67_radio_20693_cals(struct b67_wl *wl)
{
	b67_radio_20693_ldo_cal(wl);
	b67_radio_20693_rcal(wl);
	b67_radio_20693_pll_pwron(wl, 0);
	b67_radio_clear(wl, 0x803, 0x01c0);
	b67_radio_20693_rccal(wl);
	b67_radio_clear(wl, 0x803, 0x0200);
}

/* 2 / 15 of the centre frequency, 16.16; 3 / 10 on 2.4 GHz */
static u32 b67_radio_20693_pll_ratio(unsigned int freq, bool g)
{
	if (g)
		return (freq * 3 << 16) / 10;
	return (freq * 2 << 16) / 15;
}

/* Before a PLL is tuned, at a change of the width; its meaning is not known */
void b67_radio_20693_8a5_pulse(struct b67_wl *wl)
{
	b67_radio_set(wl, 0x8a5, 0x0001);
	b67_radio_clear(wl, 0x8a5, 0x0001);
}

/*
 * The registers that b67_radio_20693_pll_tune() rewrites at the other widths,
 * with the bits that the firmware changes at 160 MHz (traces I and T1,
 * 10.28.2): inference, RF cores 2 and 3 take the LO of PLL 1 in place of
 * PLL 0's
 */
static void b67_radio_20693_lo_split(struct b67_wl *wl)
{
	static const u16 regs[] = { 0x8a7, 0x8a9, 0x8ab, 0x8ad };

	b67_radio_rewrite(wl, 0x89c);
	b67_radio_rewrite(wl, 0x8a1);
	b67_radio_set(wl, 0x89c, 0x0020);
	b67_radio_set(wl, 0x8a2, 0x0008);
	b67_radio_set(wl, 0x8a2, 0x0002);
	b67_radio_rewrite(wl, 0x8a1);
	b67_radio_rewrite(wl, 0x8a2);
	b67_radio_clear(wl, 0x8a3, 0x0002);
	b67_radio_rewrite(wl, 0x8a4);
	b67_radio_rewrite(wl, 0x8a3);
	b67_radio_set(wl, 0x8a3, 0x0004);
	b67_radio_rewrite(wl, 0x8a4);
	b67_radio_set(wl, 0x8a4, 0x0004);
	b67_radio_rewrite_list(wl, 0, regs, ARRAY_SIZE(regs));
	b67_radio_set(wl, 0x89c, 0x0008);
	b67_radio_set(wl, 0x89c, 0x0010);
}

/*
 * The values of the PLL at @pll for the channel at @freq MHz: its ratio and
 * its frequency, the others of its row, which are not known to come from a
 * formula of the frequency; on 2.4 GHz those of @g, else NULL
 */
static void b67_radio_20693_pll_regs(struct b67_wl *wl, u16 pll,
				     const struct b67_radio_20693_chan *rc,
				     const struct b67_ac_chan_2g *g,
				     unsigned int freq)
{
	u32 ratio = b67_radio_20693_pll_ratio(freq, g);

	static const u16 list1[][2] = {
		{ 0x805, 0x1525 }, { 0x960, 0x0050 }, { 0x951, 0x0190 },
		{ 0x952, 0x0014 },
	};
	static const u16 list2[][2] = {
		{ 0x95f, 0x0000 }, { 0x95d, 0x0000 }, { 0x950, 0x0000 },
		{ 0x966, 0x01b3 },
	};
	static const u16 list2b[][2] = {
		{ 0x967, 0x0000 }, { 0x963, 0x0000 }, { 0x964, 0x0000 },
		{ 0x965, 0x0000 }, { 0x824, 0x001f },
	};
	static const u16 list3[][2] = {
		{ 0x823, 0x1d00 }, { 0x822, 0x0038 }, { 0x821, 0x0005 },
		{ 0x815, 0x0006 }, { 0x816, 0x0006 },
	};

	b67_radio_write_list(wl, pll, list1, ARRAY_SIZE(list1));
	b67_radio_write(wl, 0x955 + pll, g ? g->radio_955 : 0x3078);
	b67_radio_write(wl, 0x956 + pll, g ? g->radio_956 : 0x0000);
	b67_radio_write(wl, 0x962 + pll, g ? g->radio_962 : rc->radio_962);
	b67_radio_write(wl, 0x94f + pll, 0x5ec1);
	b67_radio_write(wl, 0x95a + pll, g ? g->radio_95a : rc->radio_95a);
	b67_radio_write(wl, 0x95b + pll, g ? g->radio_95b : rc->radio_95b);
	b67_radio_write(wl, 0x958 + pll, g ? g->radio_958 : 0x03ce);
	b67_radio_write(wl, 0x959 + pll, g ? g->radio_959 : 0x0032);
	b67_radio_write(wl, 0x961 + pll, 0x0028);
	b67_radio_write(wl, 0x954 + pll, 0x0000);
	b67_radio_write(wl, 0x957 + pll, g ? g->radio_957 : rc->radio_957);
	b67_radio_write_list(wl, pll, list2, ARRAY_SIZE(list2));
	b67_radio_write(wl, 0x968 + pll, g ? g->radio_968 : 0x0c86);
	b67_radio_write_list(wl, pll, list2b, ARRAY_SIZE(list2b));
	b67_radio_write(wl, 0x81f + pll, g ? g->radio_81f : rc->radio_81f);
	b67_radio_write(wl, B67_RADIO_20693_PLL_INT + pll, ratio >> 16);
	b67_radio_write(wl, B67_RADIO_20693_PLL_FRAC + pll, ratio & 0xffff);
	b67_radio_write_list(wl, pll, list3, ARRAY_SIZE(list3));
	b67_radio_write(wl, 0x818 + pll, g ? g->radio_818 : rc->radio_818);
	b67_radio_write(wl, 0x813 + pll, g ? g->radio_813 : rc->radio_813);
	b67_radio_write(wl, 0x814 + pll, g ? g->radio_814 : rc->radio_814);
	b67_radio_write(wl, 0x80d + pll, 0xe068);
	b67_radio_write(wl, B67_RADIO_20693_FREQ + pll, freq);
	b67_radio_write(wl, 0x892 + pll, g ? g->radio_892 : 0x0000);
	b67_radio_write(wl, 0x89d + pll, 0x3474);
	b67_radio_write(wl, 0x893 + pll, g ? g->radio_893 : 0x0700);
	b67_radio_write(wl, 0x8a1 + pll, g ? g->radio_8a1 : rc->radio_8a1);
	b67_radio_write(wl, 0x8a2 + pll, g ? g->radio_8a2 : rc->radio_8a2);
	b67_radio_write(wl, 0x8a3 + pll, g ? g->radio_8a3 : rc->radio_8a3);
	b67_radio_write(wl, 0x8a4 + pll, g ? g->radio_8a4 : rc->radio_8a4);
}

/*
 * The LO's values of the RF core at @lo, or with B67_RADIO_20693_ALL_CORES of
 * every one
 */
static void b67_radio_20693_lo_regs(struct b67_wl *wl, u16 lo,
				    const struct b67_radio_20693_chan *rc,
				    const struct b67_ac_chan_2g *g)
{
	static const u16 list4[][2] = {
		{ 0x0c1, 0x4000 }, { 0x0ca, 0x0040 }, { 0x044, 0x003f },
		{ 0x047, 0x0000 }, { 0x04d, 0x0080 },
	};

	if (g) {
		b67_radio_write(wl, lo + 0x0c1, g->radio_cc1);
		b67_radio_write(wl, lo + 0x0ca, g->radio_cca);
		b67_radio_write(wl, lo + 0x044, g->radio_c44);
		b67_radio_write(wl, lo + 0x047, g->radio_c47);
		b67_radio_write(wl, lo + 0x04d, g->radio_c4d);
	} else {
		b67_radio_write_list(wl, lo, list4, ARRAY_SIZE(list4));
	}
	b67_radio_write(wl, lo + 0x0b1, g ? g->radio_cb1 : rc->radio_cb1);
	b67_radio_write(wl, lo + 0x0bb, g ? g->radio_cbb : 0x0250);
	b67_radio_write(wl, lo + 0x052, g ? g->radio_c52 : rc->radio_c52);
	b67_radio_write(wl, lo + 0x061, g ? g->radio_c61 : 0x8ccb);
}

/*
 * The PLL and the LOs to the channel at @freq MHz; the VCO is calibrated after
 * it. At 160 MHz that is the lower 80 MHz, and PLL 1 and RF cores 2 and 3 go to
 * the upper one, of row @rc2 at @freq2, else NULL. With @width, a switch to
 * or from 160 MHz, each PLL has a pulse of 0x8a5 first, as an up's.
 */
void b67_radio_20693_pll_tune(struct b67_wl *wl,
			      const struct b67_radio_20693_chan *rc,
			      const struct b67_ac_chan_2g *g, unsigned int freq,
			      const struct b67_radio_20693_chan *rc2,
			      unsigned int freq2, bool width)
{
	static const u16 regs_8a2[] = {
		0x8a2, 0x8a2, 0x8a1, 0x8a2, 0x8a3, 0x8a4, 0x8a3, 0x8a3, 0x8a4,
		0x8a4, 0x8a7, 0x8a9, 0x8ab, 0x8ad, 0x89c, 0x89c,
	};
	u16 co;

	if (width)
		b67_radio_20693_8a5_pulse(wl);
	b67_radio_20693_pll_regs(wl, 0, rc, g, freq);
	b67_radio_20693_lo_regs(wl, B67_RADIO_20693_ALL_CORES, rc, g);
	if (rc2) {
		b67_radio_20693_8a5_pulse(wl);
		b67_radio_20693_pll_regs(wl, B67_RADIO_20693_CORE_STRIDE, rc2,
					 NULL, freq2);
		for (co = 2 * B67_RADIO_20693_CORE_STRIDE;
		     co < B67_PHY_AC_CORES * B67_RADIO_20693_CORE_STRIDE;
		     co += B67_RADIO_20693_CORE_STRIDE)
			b67_radio_20693_lo_regs(wl, co, rc2, NULL);
	}
	/* 2.4 GHz clears bits of them here, where 5 GHz rewrites them below */
	if (g) {
		b67_radio_rmw(wl, 0x89c, 0x0004, 0x0000);
		b67_radio_rmw(wl, 0x8a1, 0x0004, 0x0000);
		b67_radio_rewrite(wl, 0x89c);
		b67_radio_rewrite(wl, 0x8a2);
		b67_radio_rewrite(wl, 0x8a2);
		b67_radio_rmw(wl, 0x8a1, 0x0002, 0x0000);
		b67_radio_rmw(wl, 0x8a2, 0x0004, 0x0000);
		b67_radio_rmw(wl, 0x8a3, 0x0002, 0x0000);
		b67_radio_rmw(wl, 0x8a4, 0x0002, 0x0000);
		b67_radio_rmw(wl, 0x8a3, 0x0001, 0x0000);
		b67_radio_rewrite(wl, 0x8a3);
		b67_radio_rmw(wl, 0x8a4, 0x0001, 0x0000);
		b67_radio_rewrite(wl, 0x8a4);
		b67_radio_rmw(wl, 0x8a7, 0x8000, 0x0000);
		b67_radio_rmw(wl, 0x8a9, 0x8000, 0x0000);
		b67_radio_rmw(wl, 0x8ab, 0x8000, 0x0000);
		b67_radio_rmw(wl, 0x8ad, 0x8000, 0x0000);
		b67_radio_rewrite(wl, 0x89c);
		b67_radio_rewrite(wl, 0x89c);
	}
	b67_radio_rmw(wl, 0x890, 0x0002, g ? 0x0002 : 0x0000);
	b67_radio_rmw(wl, 0x891, 0x0002, g ? 0x0002 : 0x0000);
	b67_radio_rewrite(wl, 0x891);
	/* These and 0x0020 below: b67_radio_20693_lo_split()'s, of 160 MHz only */
	b67_radio_rmw(wl, 0x89c, 0x0008, 0x0000);
	b67_radio_rmw(wl, 0x89c, 0x0010, 0x0000);
	b67_radio_rmw(wl, 0x89e, 0x0008, 0x0000);
	b67_radio_rewrite(wl, 0x89e);
	b67_radio_rmw(wl, 0x896, 0x0018, 0x0000);
	b67_radio_rmw(wl, 0x896, 0x0004, 0x0000);
	if (rc2) {
		b67_radio_20693_lo_split(wl);
	} else if (!g) {
		b67_radio_rewrite(wl, 0x89c);
		b67_radio_rewrite(wl, 0x8a1);
		b67_radio_rmw(wl, 0x89c, 0x0020, 0x0000);
		b67_radio_rewrite_list(wl, 0, regs_8a2, ARRAY_SIZE(regs_8a2));
	}
	b67_radio_rmw(wl, 0xe08, 0x0080, 0x0080);
	b67_radio_rmw(wl, 0xe2c, 0x0020, 0x0020);
	b67_radio_rmw(wl, 0xe2c, 0x000b, 0x0008);
	b67_radio_rmw(wl, 0xe2d, 0x000b, 0x0008);
	b67_radio_rewrite(wl, 0xc2f);
	b67_radio_rmw(wl, 0xe08, 0x0080, g ? g->radio_e08 : rc->radio_e08);
	b67_radio_rmw(wl, 0xe09, 0x0100, 0x0100);
	b67_radio_rmw(wl, 0xe04, 0x0160, g ? g->radio_e04 : rc->radio_e04);
	if (g)
		b67_radio_rmw(wl, 0xe06, 0x000f, 0x0003);
}

/*
 * Inference: the VCO's calibration, of the first @plls PLLs, and its three
 * results, which the microcode is given. For PLL 1 the firmware reads PLL 0's
 * result register again, and gives the microcode these (traces I and T1).
 */
void b67_radio_20693_vcocal(struct b67_wl *wl, unsigned int plls, u16 *res)
{
	const u16 end = plls * B67_RADIO_20693_CORE_STRIDE;
	u16 pll;

	/* 0x0040 is on after b67_radio_20693_pll1_on() */
	b67_radio_rmw(wl, 0x803, 0x03c0, 0x0380);
	for (pll = 0; pll < end; pll += B67_RADIO_20693_CORE_STRIDE) {
		b67_radio_rmw(wl, 0x94f + pll, 0x0100, 0x0100);
		b67_radio_rmw(wl, 0x96a + pll, 0x0001, 0x0001);
		b67_radio_rewrite(wl, 0x95d + pll);
		b67_radio_rewrite(wl, 0x94f + pll);
		b67_radio_rewrite(wl, 0x94f + pll);
		b67_radio_read(wl, 0x966 + pll);
		b67_radio_rewrite(wl, 0x966 + pll);
		b67_radio_rewrite(wl, 0x94f + pll);
		b67_radio_rmw(wl, 0x81c + pll, 0x0001, 0x0000);
		b67_radio_rmw(wl, 0x94f + pll, 0x0080, 0x0000);
		b67_radio_rmw(wl, 0x81c + pll, 0x0001, 0x0001);
		b67_radio_rmw(wl, 0x94f + pll, 0x0080, 0x0080);
	}
	for (pll = 0; pll < end; pll += B67_RADIO_20693_CORE_STRIDE)
		b67_phy_ac_radio_poll(wl, B67_RADIO_20693_VCOCAL_STAT + pll,
				      B67_RADIO_20693_VCOCAL_DONE,
				      B67_RADIO_20693_VCOCAL_DONE);
	for (pll = 0; pll < end; pll += B67_RADIO_20693_CORE_STRIDE)
		b67_radio_rmw(wl, 0x96a + pll, 0x0001, 0x0000);
	for (pll = 0; pll < end; pll += B67_RADIO_20693_CORE_STRIDE) {
		b67_radio_rmw(wl, 0x955 + pll, 0x1000, 0x0000);
		res[0] = b67_radio_read(wl, B67_RADIO_20693_VCOCAL_RES);
		b67_radio_rmw(wl, 0x955 + pll, 0x1000, 0x1000);
		res[1] = b67_radio_read(wl, B67_RADIO_20693_VCOCAL_RES);
		b67_radio_rmw(wl, 0x955 + pll, 0x7000, 0x4000);
		res[2] = b67_radio_read(wl, B67_RADIO_20693_VCOCAL_RES);
	}
}

/*
 * Each core's LO path on; then at an init and at a change of the width bit 4,
 * which is on at 160 MHz only
 */
void b67_radio_20693_lo_on(struct b67_wl *wl, bool width, bool split)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_radio_rewrite(wl, 0x03c + core * B67_RADIO_20693_CORE_STRIDE);
		b67_radio_set(wl, 0x8ae, 0x1000 << core);
		b67_radio_set(wl, 0x8ae, 0x0100 << core);
	}
	b67_radio_clear(wl, 0x803, 0x0380);
	if (width)
		b67_radio_rmw(wl, 0x8ae, 0x0010, split ? 0x0010 : 0);
}

/*
 * Inference: 0x0e2, 0x0e3 and 0x0e7 of the filters take values of the RC
 * calibration's results, which are measured: these are those of most ups,
 * at 20 and at 40 MHz. The masks on 5 GHz have the bits of 80 MHz too: a
 * switch from 160 MHz has no reset before it.
 */
struct b67_radio_20693_lpf_rc {
	u16 r0e2, r0e2_2, r0e3, r0e7;
};

static const struct b67_radio_20693_lpf_rc b67_radio_20693_lpf_rcs[] = {
	{ .r0e2 = 0x0021, .r0e2_2 = 0x0a80, .r0e3 = 0x0014, .r0e7 = 0x011c },
	{ .r0e2 = 0x0041, .r0e2_2 = 0x1480, .r0e3 = 0x0027, .r0e7 = 0x00b0 },
};

static void b67_radio_20693_lpf_20_40(struct b67_wl *wl,
				      const struct b67_radio_20693_bw *bw,
				      const struct b67_ac_bw_2g *g,
				      unsigned int mhz, u16 co)
{
	const struct b67_radio_20693_lpf_rc *rc =
		&b67_radio_20693_lpf_rcs[mhz == 40];

	b67_radio_clear(wl, 0x0ee + co, 0x3740);
	b67_radio_set(wl, 0x0f2 + co, 0x0400);
	b67_radio_rmw(wl, 0x0e5 + co, 0x0071, bw->radio_0e5);
	b67_radio_rmw(wl, 0x0e5 + co, 0x7800, bw->radio_0e5_2);
	b67_radio_rmw(wl, 0x0e6 + co, 0x0058, bw->radio_0e6);
	b67_radio_rmw(wl, 0x0e6 + co, 0x5800, bw->radio_0e6_2);
	b67_radio_rewrite(wl, 0x0e7 + co);
	b67_radio_rewrite(wl, 0x0e8 + co);
	b67_radio_rewrite(wl, 0x0e8 + co);
	b67_radio_rmw(wl, 0x0e1 + co, 0x02f7, bw->radio_0e1);
	b67_radio_rmw(wl, 0x0e2 + co, 0x007f, g ? g->radio_0e2 : rc->r0e2);
	b67_radio_rmw(wl, 0x0e2 + co, 0x3f80, g ? g->radio_0e2_2 : rc->r0e2_2);
	b67_radio_rmw(wl, 0x0e3 + co, g ? 0x0033 : 0x003f,
		      g ? g->radio_0e3 : rc->r0e3);
	b67_radio_rmw(wl, 0x0ec + co, 0x001f, g ? g->radio_0ec : bw->radio_0ec);
	/* 2.4 GHz changes more bits of three of them */
	if (g)
		b67_radio_rmw(wl, 0x0ec + co, 0x0f80, g->radio_0ec_2);
	else
		b67_radio_rmw(wl, 0x0ec + co, 0x0e80, bw->radio_0ec_2);
	b67_radio_rmw(wl, 0x0ed + co, 0x001f, g ? g->radio_0ed : bw->radio_0ed);
	b67_radio_rmw(wl, 0x0ed + co, 0x0180, 0x0100);
	b67_radio_rmw(wl, 0x0e4 + co, 0x0ff1, bw->radio_0e4);
	if (g) {
		b67_radio_rmw(wl, 0x0e7 + co, 0x01ec, g->radio_0e7);
		b67_radio_rmw(wl, 0x0e3 + co, 0x1f00, g->radio_0e3_2);
	} else {
		b67_radio_rmw(wl, 0x0e7 + co, 0x01bc, rc->r0e7);
		b67_radio_rmw(wl, 0x0e3 + co, 0x3f00, 0x0b00);
	}
	b67_radio_rmw(wl, 0x0ef + co, 0x0002, bw->radio_0ef);
	b67_radio_rmw(wl, 0x0ef + co, 0x0060, bw->radio_0ef_2);
}

/*
 * At 80 MHz: 0x0ee and 0x0ea instead of 0x0ec, 0x0ed and 0x0ef. The masks
 * have the bits of 20 MHz too: a switch to 160 MHz has no reset before it.
 */
static void b67_radio_20693_lpf_80(struct b67_wl *wl, u16 co)
{
	b67_radio_rewrite(wl, 0x0e0 + co);
	b67_radio_rewrite(wl, 0x0e0 + co);
	b67_radio_rmw(wl, 0x0e5 + co, 0x0071, 0x0060);
	b67_radio_rmw(wl, 0x0e5 + co, 0x7800, 0x6000);
	b67_radio_rmw(wl, 0x0e6 + co, 0x0058, 0x0040);
	b67_radio_rmw(wl, 0x0e6 + co, 0x5800, 0x4000);
	b67_radio_rewrite(wl, 0x0e7 + co);
	b67_radio_rewrite(wl, 0x0e8 + co);
	b67_radio_rewrite(wl, 0x0e8 + co);
	b67_radio_rewrite(wl, 0x0e9 + co);
	b67_radio_set(wl, 0x0ee + co, 0x0140);
	b67_radio_set(wl, 0x0ee + co, 0x3000);
	b67_radio_set(wl, 0x0ee + co, 0x0600);
	b67_radio_set(wl, 0x0f2 + co, 0x0400);
	b67_radio_rewrite(wl, 0x0ee + co);
	b67_radio_rewrite(wl, 0x0ea + co);
	b67_radio_rmw(wl, 0x0e1 + co, 0x0077, 0x0040);
	b67_radio_set(wl, 0x0e1 + co, 0x0280);
	b67_radio_rmw(wl, 0x0e2 + co, 0x007f, 0x0047);
	b67_radio_rmw(wl, 0x0e2 + co, 0x3f80, 0x2480);
	b67_radio_rmw(wl, 0x0e3 + co, 0x003f, 0x003e);
	b67_radio_rmw(wl, 0x0e3 + co, 0x3f00, 0x2700);
	b67_radio_set(wl, 0x0e4 + co, 0x0031);
	b67_radio_rmw(wl, 0x0e4 + co, 0x0fc0, 0x0100);
	b67_radio_clear(wl, 0x0e7 + co, 0x01bc);
}

/*
 * Each core's filters of the bandwidth of @mhz, which an up sets once: those
 * of 80 MHz are other registers than those of 20 and 40
 */
void b67_radio_20693_lpf(struct b67_wl *wl,
			 const struct b67_radio_20693_bw *rbw,
			 const struct b67_ac_bw_2g *g, unsigned int mhz)
{
	static const u16 regs_0e0[] = { 0x0e0, 0x0e0, 0x0eb };
	u16 co;

	for_each_core(co) {
		b67_radio_rewrite_list(wl, co, regs_0e0, ARRAY_SIZE(regs_0e0));
		b67_radio_set(wl, 0x0e0 + co, 0x0020);
		b67_radio_rewrite(wl, 0x0e9 + co);
		if (mhz == 80)
			b67_radio_20693_lpf_80(wl, co);
		else
			b67_radio_20693_lpf_20_40(wl, rbw, g, mhz, co);
		b67_radio_write_run(wl, 0x0fb + co, rbw->radio_0fb, 82);
	}
}
