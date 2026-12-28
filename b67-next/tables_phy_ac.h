/* SPDX-License-Identifier: GPL-2.0 */
#ifndef B67_TABLES_PHY_AC_H_
#define B67_TABLES_PHY_AC_H_

#include <linux/types.h>

struct b67_wl;

#define B67_ACTAB_RFSEQ			0x07	/* As b43's */
#define B67_ACTAB_FEMCTRL		0x0a	/* As b43's */
#define B67_ACTAB_RPCAL			0x11	/* b43's rpcal fill */

/*
 * The tables of each RF core, at a stride of 0x20: b43's IDs on the AC-PHY
 * rev 1, and by inference the coefficients' between them and the RX gains'
 * after them, which the AX-PHY's code loads as these
 */
#define B67_ACTAB_CORE_STRIDE		0x20
#define B67_ACTAB_ESTPWR(core)		(0x40 + B67_ACTAB_CORE_STRIDE * (core))
#define B67_ACTAB_IQCOEFF(core)		(0x41 + B67_ACTAB_CORE_STRIDE * (core))
#define B67_ACTAB_LOFT(core)		(0x42 + B67_ACTAB_CORE_STRIDE * (core))
#define B67_ACTAB_GAIN(core)		(0x44 + B67_ACTAB_CORE_STRIDE * (core))
#define B67_ACTAB_GAINBITS(core)	(0x45 + B67_ACTAB_CORE_STRIDE * (core))
/*
 * Inference: a bank of each core's RX gain tables, 0x144 to 0x148 of core 0,
 * which the AGC's first setting is copied to (phy_ac.c, b67_phy_ac_agc_copy())
 */
#define B67_ACTAB_GAIN_BANK(core)	(0x145 + B67_ACTAB_CORE_STRIDE * (core))

/*
 * What each chanspec has of its own, and the tables the steps write: from
 * test/b67_phy_ac/gen.py
 */
/* gen.py: begin */
struct b67_phy_ac_chan {
	u16 chanspec;
	u16 phy_0324;
	u16 phy_0910;
	u16 phy_0910_2;
	u16 phy_1640;
	u16 phy_1840;
	const u16 *tab_11_000;
	const u16 *tab_11_001;
	u16 shm_061e;
	u16 shm_056e;
	u16 shm_05c6;
	u16 shm_05dc;
	u16 shm_05f2;
	u16 shm_0608;
	u16 phy_0646;
	const u32 *tab_40_000;
	const u32 *tab_60_000;
	const u32 *tab_80_000;
	const u32 *tab_a0_000;
	const u32 *tab_30_e90;
	const u32 *tab_30_e98;
	const u32 *tab_30_ea0;
	const u32 *tab_30_ea8;
	const u32 *tab_30_eb0;
	const u32 *tab_30_eb8;
	const u32 *tab_30_ec0;
	const u32 *tab_30_ec8;
	const u32 *tab_30_ed0;
	const u32 *tab_30_ed8;
	const u32 *tab_30_ee0;
	const u32 *tab_30_ee8;
	const u32 *tab_30_ef0;
	const u32 *tab_30_ef8;
	const u32 *tab_30_f00;
	u16 shm_0384;
};

struct b67_phy_ac_bw {
	u16 phy_0076;
	u16 phy_0140;
	u16 phy_0164;
	u16 phy_0180;
	u16 phy_1141;
	u16 phy_1142;
	u16 phy_1143;
	u16 phy_1144;
	u16 phy_1144_2;
	u16 phy_1145;
	u16 phy_1145_2;
	u16 phy_1159;
	u16 phy_1159_2;
	u16 phy_1643;
	u16 phy_1644;
	u16 phy_1645;
	u16 phy_01ae;
	u16 phy_01ae_2;
	u16 phy_0271;
	u16 phy_1249;
	u16 phy_124a;
	u16 phy_1259;
	u16 phy_1259_2;
	u16 phy_01b5;
	u16 phy_0250;
	u16 phy_0262;
	u16 phy_0312;
	u16 phy_0313;
	u16 phy_06ed;
	u16 phy_06ef;
	u16 phy_06ef_2;
	u16 phy_0176;
	u16 phy_06ef_3;
	u16 phy_0171;
	u16 phy_016e;
	u16 phy_016e_2;
	u16 phy_0197;
	u16 phy_0198;
	u16 phy_02e0;
	u16 phy_1637;
	u16 phy_06ee;
	u16 phy_1141_2;
	u16 phy_1142_2;
	u16 phy_1143_2;
	u16 phy_1144_3;
	u16 phy_1144_4;
	u16 phy_1145_3;
	u16 phy_1145_4;
	u16 phy_1082;
	u16 phy_1083;
	u16 phy_1084;
	u16 phy_1085;
	u16 phy_1088;
	u16 phy_108c;
	u32 tab_0d_044;
};

extern const u16 b67_actab_01_000[128];
extern const u16 b67_actab_02_000[38];
extern const u32 b67_actab_19_000[256];
extern const u32 b67_actab_05_000[22];
extern const u32 b67_actab_06_000[18];
extern const u16 b67_actab_40_000[256];
extern const u32 b67_actab_25_000[48];
extern const u16 b67_actab_04_000[256];
extern const u32 b67_actab_03_000[256];
extern const u32 b67_actab_41_000[128];
extern const u16 b67_actab_42_000[128];
extern const u16 b67_actab_0a_000[32];
extern const u16 b67_actab_07_020[16];
extern const u16 b67_actab_07_090[16];
extern const u16 b67_actab_07_000[16];
extern const u16 b67_actab_07_070[16];
extern const u16 b67_actab_07_010[16];
extern const u16 b67_actab_07_080[16];
extern const u32 b67_actab_19_000_2[64];
extern const u16 b67_actab_14_004[3];
extern const u16 b67_actab_14_005[3];
extern const u16 b67_actab_14_000[3];
extern const u16 b67_actab_14_001[3];
extern const u16 b67_actab_14_003[3];
extern const u32 b67_actab_30_1000[3];
extern const u32 b67_actab_30_1003[5];
extern const u32 b67_actab_30_1008[12];
extern const u32 b67_actab_30_1014[12];
extern const u32 b67_actab_30_1020[12];
extern const u32 b67_actab_30_102c[12];
extern const u32 b67_actab_30_1038[12];
extern const u32 b67_actab_30_1044[12];
extern const u32 b67_actab_30_1050[12];
extern const u32 b67_actab_30_105c[12];
extern const u32 b67_actab_30_1068[12];
extern const u32 b67_actab_30_1074[12];
extern const u32 b67_actab_30_1080[12];
extern const u32 b67_actab_30_108c[12];
extern const u32 b67_actab_30_1098[12];
extern const u32 b67_actab_30_10a4[12];
extern const u32 b67_actab_30_10b0[12];
extern const u32 b67_actab_30_10bc[12];
extern const u32 b67_actab_30_12a8[3];
extern const u32 b67_actab_30_12b0[8];
extern const u32 b67_actab_30_12b8[8];
extern const u32 b67_actab_30_12c0[8];
extern const u32 b67_actab_30_12c8[8];
extern const u32 b67_actab_30_12d0[8];
extern const u32 b67_actab_30_12d8[8];
extern const u32 b67_actab_30_12e0[8];
extern const u32 b67_actab_30_12e8[8];
extern const u32 b67_actab_30_12f0[8];
extern const u32 b67_actab_30_12f8[8];
extern const u32 b67_actab_30_1300[8];
extern const u32 b67_actab_30_1308[8];
extern const u32 b67_actab_30_1310[8];
extern const u32 b67_actab_30_1318[8];
extern const u32 b67_actab_30_1320[8];
extern const u32 b67_actab_30_1328[8];
extern const u32 b67_actab_30_1470[3];
extern const u32 b67_actab_30_1478[6];
extern const u32 b67_actab_30_147e[6];
extern const u32 b67_actab_30_1484[6];
extern const u32 b67_actab_30_148a[6];
extern const u32 b67_actab_30_1490[6];
extern const u32 b67_actab_30_1496[6];
extern const u32 b67_actab_30_149c[6];
extern const u32 b67_actab_30_14a2[6];
extern const u32 b67_actab_30_14a8[6];
extern const u32 b67_actab_30_14ae[6];
extern const u32 b67_actab_30_14b4[6];
extern const u32 b67_actab_30_14ba[6];
extern const u32 b67_actab_30_14c0[6];
extern const u32 b67_actab_30_14c6[6];
extern const u32 b67_actab_30_14cc[6];
extern const u32 b67_actab_30_14d2[6];
extern const u32 b67_actab_10_1030[2];
extern const u16 b67_actab_70_000[384];
extern const u16 b67_actab_32_060[2];
extern const u16 b67_actab_07_030[8];
extern const u16 b67_actab_07_0a0[8];
extern const u16 b67_actab_07_040[8];
extern const u16 b67_actab_07_0b0[8];
extern const u16 b67_actab_07_050[8];
extern const u16 b67_actab_07_0c0[8];
extern const u16 b67_actab_07_0b0_2[8];
extern const u16 b67_actab_5e_010[7];
extern const u16 b67_actab_5e_020[13];
extern const u16 b67_actab_15_008[6];
extern const u16 b67_actab_44_008[6];
extern const u16 b67_actab_45_008[6];
extern const u16 b67_actab_44_010[7];
extern const u16 b67_actab_45_010[7];
extern const u16 b67_actab_44_000[2];
extern const u16 b67_actab_15_010[7];
extern const u16 b67_actab_44_020[13];
extern const u16 b67_actab_45_020[13];
extern const u16 b67_actab_44_070[3];
extern const u16 b67_actab_45_070[3];
extern const u16 b67_actab_5e_070[3];
extern const u16 b67_actab_44_010_2[7];
extern const u16 b67_actab_45_010_2[7];
extern const u16 b67_actab_44_020_2[13];
extern const u16 b67_actab_45_020_2[13];
extern const u16 b67_actab_39_000[7];
extern const u16 b67_actab_39_008[7];
extern const u16 b67_actab_39_018[7];
extern const u16 b67_actab_39_030[7];
extern const u16 b67_actab_39_048[7];
extern const u16 b67_actab_145_000[119];
extern const u16 b67_actab_165_000[119];
extern const u16 b67_actab_185_000[119];
extern const u16 b67_actab_1a5_000[119];
extern const u16 b67_actab_146_000[119];
extern const u16 b67_actab_144_000[105];
extern const u32 b67_actab_147_000[22];
extern const u32 b67_actab_167_000[22];
extern const u32 b67_actab_187_000[22];
extern const u32 b67_actab_1a7_000[22];
extern const u32 b67_actab_148_000[9];
extern const u16 b67_actab_45_020_3[13];
extern const u16 b67_actab_44_020_3[13];
extern const u32 b67_actab_71_000[40];
extern const u16 b67_actab_11_000[3];
extern const u16 b67_actab_11_001[3];
extern const u32 b67_actab_40_000_2[128];
extern const u32 b67_actab_60_000[128];
extern const u32 b67_actab_80_000[128];
extern const u32 b67_actab_a0_000[128];
extern const u32 b67_actab_30_e90[8];
extern const u32 b67_actab_30_e98[8];
extern const u32 b67_actab_30_ea8[8];
extern const u32 b67_actab_30_eb8[8];
extern const u16 b67_actab_11_001_2[3];
extern const u32 b67_actab_40_000_3[128];
extern const u32 b67_actab_60_000_2[128];
extern const u32 b67_actab_80_000_2[128];
extern const u32 b67_actab_a0_000_2[128];
extern const u32 b67_actab_30_e90_2[8];
extern const u32 b67_actab_30_ea0[8];
extern const u32 b67_actab_30_ea8_2[8];
extern const u32 b67_actab_30_e90_3[8];
extern const u32 b67_actab_30_ea0_2[8];
extern const u32 b67_actab_30_ea8_3[8];
extern const u16 b67_actab_11_000_2[3];
extern const u16 b67_actab_11_001_3[3];
extern const u32 b67_actab_40_000_4[128];
extern const u32 b67_actab_60_000_3[128];
extern const u32 b67_actab_80_000_3[128];
extern const u32 b67_actab_a0_000_3[128];
extern const u32 b67_actab_40_000_5[128];
extern const u32 b67_actab_60_000_4[128];
extern const u32 b67_actab_80_000_4[128];
extern const u32 b67_actab_a0_000_4[128];
extern const u32 b67_actab_30_e90_4[8];
extern const u32 b67_actab_30_ea0_3[8];
extern const u32 b67_actab_30_ea8_4[8];
extern const u16 b67_actab_11_000_3[3];
extern const u16 b67_actab_11_001_4[3];
extern const u32 b67_actab_40_000_6[128];
extern const u32 b67_actab_60_000_5[128];
extern const u32 b67_actab_80_000_5[128];
extern const u32 b67_actab_a0_000_5[128];
extern const u32 b67_actab_30_e90_5[8];
extern const u32 b67_actab_30_e98_2[8];
extern const u32 b67_actab_30_ea0_4[8];
extern const u32 b67_actab_30_ea8_5[8];
extern const u32 b67_actab_30_eb0[8];
extern const u32 b67_actab_40_000_7[128];
extern const u32 b67_actab_60_000_6[128];
extern const u32 b67_actab_80_000_6[128];
extern const u32 b67_actab_a0_000_6[128];
extern const u32 b67_actab_30_e90_6[8];
extern const u32 b67_actab_30_e98_3[8];
extern const u32 b67_actab_30_ea8_6[8];
extern const u32 b67_actab_40_000_8[128];
extern const u32 b67_actab_60_000_7[128];
extern const u32 b67_actab_80_000_7[128];
extern const u32 b67_actab_a0_000_7[128];
extern const u32 b67_actab_30_e90_7[8];
extern const u32 b67_actab_30_e98_4[8];
extern const u32 b67_actab_30_ea0_5[8];
extern const u32 b67_actab_30_ea8_7[8];
extern const u32 b67_actab_30_eb0_2[8];
extern const u32 b67_actab_30_eb8_2[8];
extern const u32 b67_actab_30_ec0[8];
extern const u32 b67_actab_30_ec8[8];
extern const u32 b67_actab_30_ed0[8];
extern const u32 b67_actab_40_000_9[128];
extern const u32 b67_actab_60_000_8[128];
extern const u32 b67_actab_80_000_8[128];
extern const u32 b67_actab_a0_000_8[128];
extern const u32 b67_actab_30_e90_8[8];
extern const u32 b67_actab_30_e98_5[8];
extern const u32 b67_actab_30_ea8_8[8];
extern const u32 b67_actab_40_000_10[128];
extern const u32 b67_actab_60_000_9[128];
extern const u32 b67_actab_80_000_9[128];
extern const u32 b67_actab_a0_000_9[128];
extern const u32 b67_actab_30_e90_9[8];
extern const u32 b67_actab_30_e98_6[8];
extern const u32 b67_actab_30_ea0_6[8];
extern const u32 b67_actab_30_ea8_9[8];
extern const u32 b67_actab_30_eb0_3[8];
extern const u32 b67_actab_30_eb8_3[8];
extern const u32 b67_actab_30_ec0_2[8];
extern const u32 b67_actab_30_ec8_2[8];
extern const u32 b67_actab_30_ed0_2[8];
extern const u32 b67_actab_30_ee0[8];
extern const u32 b67_actab_30_ee8[8];
extern const u32 b67_actab_30_ef0[8];
extern const u32 b67_actab_30_ef8[8];
extern const u32 b67_actab_40_000_11[128];
extern const u32 b67_actab_60_000_10[128];
extern const u32 b67_actab_80_000_10[128];
extern const u32 b67_actab_a0_000_10[128];
extern const u32 b67_actab_30_e90_10[8];
extern const u32 b67_actab_30_ea0_7[8];
extern const u32 b67_actab_30_ea8_10[8];
extern const u32 b67_actab_40_000_12[128];
extern const u32 b67_actab_60_000_11[128];
extern const u32 b67_actab_80_000_11[128];
extern const u32 b67_actab_a0_000_11[128];
extern const u32 b67_actab_30_e90_11[8];
extern const u32 b67_actab_30_e98_7[8];
extern const u32 b67_actab_30_ea0_8[8];
extern const u32 b67_actab_30_ea8_11[8];
extern const u32 b67_actab_30_eb0_4[8];
extern const u32 b67_actab_30_eb8_4[8];
extern const u32 b67_actab_30_ec0_3[8];
extern const u32 b67_actab_30_ec8_3[8];
extern const u32 b67_actab_30_ed0_3[8];
extern const u32 b67_actab_30_ee0_2[8];
extern const u32 b67_actab_40_000_13[128];
extern const u32 b67_actab_60_000_12[128];
extern const u32 b67_actab_80_000_12[128];
extern const u32 b67_actab_a0_000_12[128];
extern const u32 b67_actab_30_e90_12[8];
extern const u32 b67_actab_30_e98_8[8];
extern const u32 b67_actab_30_ea0_9[8];
extern const u32 b67_actab_30_ea8_12[8];
extern const u32 b67_actab_30_eb0_5[8];
extern const u32 b67_actab_30_ec0_4[8];
extern const u32 b67_actab_30_ed0_4[8];
extern const u32 b67_actab_30_ee0_3[8];
/* gen.py: end */

extern const struct b67_phy_ac_chan b67_phy_ac_chans[];
extern const unsigned int b67_phy_ac_n_chans;
extern const struct b67_phy_ac_chan b67_phy_ac_chans_dfs40[2];
extern const struct b67_phy_ac_bw b67_phy_ac_bws[];

/*
 * The gate of the tables, B67_PHY_AC_TBL_GATE, as b43's on the AC-PHY rev 1:
 * a lock gives the gate as it was, which a nested one puts back with
 * _restore() (the gate stays held), and the outermost releases with
 * _unlock(). A burst of a run (_locked) reads nothing before it; any other
 * burst reads the gate first, also with the gate held.
 */
u16 b67_phy_ac_tbl_lock(struct b67_wl *wl);
void b67_phy_ac_tbl_unlock(struct b67_wl *wl);
void b67_phy_ac_tbl_restore(struct b67_wl *wl, u16 gate);

/*
 * The cells are u16 for a 16-bit table, u32 for a 32-bit one, and three u16
 * words in bus order for a 48-bit one. The offset moves on by one per cell.
 * _cells: a burst per cell; a peek drops what it reads.
 */
void b67_actab_write_bulk_locked(struct b67_wl *wl, u16 id, u16 offset,
				 u8 width, size_t len, const void *data);
void b67_actab_write_bulk(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			  size_t len, const void *data);
void b67_actab_write_locked(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			    u32 value);
void b67_actab_write(struct b67_wl *wl, u16 id, u16 offset, u8 width,
		     u32 value);
void b67_actab_write_cells(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			   size_t len, const void *data);
void b67_actab_write_cells_locked(struct b67_wl *wl, u16 id, u16 offset,
				  u8 width, size_t len, const void *data);
void b67_actab_read_bulk_locked(struct b67_wl *wl, u16 id, u16 offset,
				u8 width, size_t len, void *data);
void b67_actab_read_bulk(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			 size_t len, void *data);
void b67_actab_peek_locked(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			   size_t len);
void b67_actab_peek(struct b67_wl *wl, u16 id, u16 offset, u8 width,
		    size_t len);

#endif /* B67_TABLES_PHY_AC_H_ */
