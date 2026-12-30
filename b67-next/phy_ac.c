// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The AC-PHY of the BCM4366c0
 *
 * The init of an up on 5 GHz at 20, 40 and 80 MHz, and the channel switch
 * at 20 MHz, for the chanspecs of b67_phy_ac_chans[]: 36 to 64, 100 to 144
 * and 149 to 165 at 20 MHz, those of the ups at 40 and 80 MHz. They follow
 * the accesses of the chip's own firmware one by one, in its order
 * (b43-next-traces bcm43664-rev4/askey-rtv1907: traces/efw-full, a scan at
 * 20 MHz, and the ups of traces/efw-sweep and efw-sweep-dfs20). The init on
 * 2.4 GHz, of 1 to 12 at 20 MHz and the centres 3 to 10 at 40, follows the
 * ups of traces A and D of the AP-344's own firmware 10.28.2, where they
 * differ by the band; their rows are in tables_phy_ac_2g.c, those of 12 and
 * the centre 10 from trace G2 of the RT-AC86U's firmware 10.10.122.20. Its
 * switch at 20 MHz follows trace E's switch back to channel 1 after a scan.
 *
 * The switches from 20 to 160 MHz on 36 to 64 and back follow traces I and T1
 * of the firmware 10.28.2 as a station, on the RT-AC86U and the AP-344. The
 * chip has two 80 MHz channels there: PLL 0 with RF cores 0 and 1 on the lower
 * one, PLL 1 with 2 and 3 on the upper one. So the values are the rows of 36/80
 * and 52/80, each for its own half, and few are of 160 MHz alone.
 *
 * The sequence is the firmware's, op for op, against its captures
 * (test/b67_phy_ac). Its phases are named after b43's AC-PHY rev 1 and the
 * AX-PHY's in phy_ax.c, where the capture's accesses match them;
 * "Inference" marks a name the capture alone does not prove. A value is a
 * constant where every chanspec has the same, the bandwidth's
 * (b67_phy_ac_bws[]) where each bandwidth has one, otherwise a field of the
 * chanspec's row; where the init has its own, it is b67_phy_ac_sel()'s. The
 * mask of a read-modify-write has the bits that some capture changes; a
 * rewrite is one that changes none anywhere. Where the meaning of a register
 * or a value is not known, it stays a number.
 *
 * The radio's own steps are radio_20693.c's; the calibration that follows,
 * with the MAC suspended, is phy_ac_cal.c's b67_phy_ac_calibrate().
 *
 * Not here:
 *
 * - what the firmware does on chipcommon and the PMU meanwhile: the captures
 *   watched the 802.11 core's window alone;
 * - where the second write of each core's TX power loop start index comes
 *   from: it is the estimate's, as the first one, where on 6 of the 25
 *   switches of the capture the firmware writes another index;
 * - a switch to or from 40 or 80 MHz, which no capture has;
 * - at 160 MHz bit 15 of 0x01b0 and bit 12 of 0x01ce, which 10.28.2 sets there
 *   and clears at the other widths: b67's init leaves them set, as 10.10;
 *   table 0x05 copied to 0x0b, which has the same cells since the init;
 * - the start index of each core's TX power loop that an init of another
 *   chanspec than the last one writes when it turns the loop on, before its
 *   own: the loop's estimate at the down before, which the captures do not
 *   show;
 * - the values that the firmware measures as the AP runs and an init writes
 *   (0x0324 to 0x0336, 0x0910 to 0x0d13 and 0x1640 to 0x1c48, the radio's
 *   0x0e2 and 0x0e3): the row's are those of the scan.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/unaligned.h>

#include "b67.h"
#include "lmac.h"
#include "main.h"
#include "phy_ac.h"
#include "radio_20693.h"
#include "tables_phy_ac.h"
#include "tables_phy_ac_2g.h"

#define B67_PHY_AC_POLL_LIMIT	1000
#define B67_PHY_AC_ESTPWR_CELLS	128
#define B67_PHY_AC_CHANSPEC_13	0x100d	/* 2.4 GHz, 13 at 20 MHz */

/* The microcode 1128.17924 has 16 blocks in the PSM-X's shared memory */
#define B67_AC_UCODE_PATCH_16	17924

/* The interface's address in the template RAM */
#define B67_AC_RAM_ADDR		0x48

/* The channel an init or a channel switch is for */
struct b67_phy_ac_tune {
	const struct b67_phy_ac_chan *c;
	const struct b67_phy_ac_bw *bw;
	const struct b67_radio_20693_chan *rc;
	const struct b67_radio_20693_bw *rbw;
	/* Of 2.4 GHz in place of c and rc, else NULL */
	const struct b67_ac_chan_2g *g;
	const struct b67_ac_bw_2g *bw2g;
	/*
	 * At 160 MHz the chip runs two 80 MHz channels: PLL 0 and RF cores 0
	 * and 1 the lower one, which c, rc, freq and mhz are of, PLL 1 and RF
	 * cores 2 and 3 the upper one, of rc2 and freq2. Else rc2 is NULL.
	 */
	const struct b67_radio_20693_chan *rc2;
	unsigned int freq;	/* The centre, MHz */
	unsigned int freq2;
	unsigned int mhz;
	bool is_2g;
	u16 chanspec;	/* The row's, or of another primary channel */
	bool sw;	/* a channel switch: no init went before */
	bool width;	/* an init, or a switch to or from 160 MHz */
	bool changed;	/* another chanspec than the last one programmed */
	/* The VCO calibration's results, for the shared memory */
	u16 radio_94d[3];
	/* Each core's B67_PHY_AC_TPC_EST, for the loop's start */
	u16 tpc_est[B67_PHY_AC_CORES];
};

bool b67_phy_ac_160(u16 chanspec)
{
	return FIELD_GET(B67_CHANSPEC_BW, chanspec) == B67_CHANSPEC_BW_160;
}

/*
 * The chanspec of the lower 80 MHz of a 160 MHz one, or with @upper of the
 * upper, their primary channel the lowest one
 */
static u16 b67_phy_ac_half(u16 chanspec, bool upper)
{
	return B67_CHANSPEC_BAND_5G |
	       FIELD_PREP(B67_CHANSPEC_BW, B67_CHANSPEC_BW_80) |
	       ((chanspec & B67_CHANSPEC_CHAN) + (upper ? 8 : -8));
}

/* The 20 MHz chanspec of the primary channel of a 160 MHz one */
static u16 b67_phy_ac_primary(u16 chanspec)
{
	return B67_CHANSPEC_BAND_5G |
	       FIELD_PREP(B67_CHANSPEC_BW, B67_CHANSPEC_BW_20) |
	       ((chanspec & B67_CHANSPEC_CHAN) - 14 +
		4 * FIELD_GET(B67_CHANSPEC_SB, chanspec));
}

/* The centre frequency of a chanspec, MHz */
static unsigned int b67_phy_ac_freq(u16 chanspec)
{
	unsigned int chan = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);

	return b67_chanspec_2g(chanspec) ? 2407 + 5 * chan : 5000 + 5 * chan;
}

/* The centre of the channel of the RF core at offset @co, MHz */
static unsigned int b67_phy_ac_core_freq(const struct b67_phy_ac_tune *t, u16 co)
{
	return t->rc2 && co >= 2 * B67_PHY_AC_CORE_STRIDE ? t->freq2 : t->freq;
}

/* The value of the init, or of a switch */
#define b67_phy_ac_sel(t, at_init, at_switch) \
	((t)->sw ? (at_switch) : (at_init))

static int __b67_phy_ac_poll(struct b67_wl *wl, const char *space,
			     u16 (*read)(struct b67_wl *wl, u16 reg),
			     u16 reg, u16 mask, u16 val)
{
	unsigned int n;
	u16 v = 0;

	for (n = 0; n < B67_PHY_AC_POLL_LIMIT; n++) {
		v = read(wl, reg);
		if ((v & mask) == val)
			return 0;
		udelay(10);
	}
	dev_err(&wl->core->dev, "%s 0x%04x still 0x%04x after %u reads (until 0x%04x under 0x%04x)\n",
		space, reg, v, B67_PHY_AC_POLL_LIMIT, val, mask);
	wl->ac.timeouts++;
	return -ETIMEDOUT;
}

int b67_phy_ac_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val)
{
	return __b67_phy_ac_poll(wl, "PHY", b67_phy_read, reg, mask, val);
}

int b67_phy_ac_radio_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val)
{
	return __b67_phy_ac_poll(wl, "radio", b67_radio_read, reg, mask, val);
}

/*
 * The firmware reads MACCTL before each step that needs the MAC suspended:
 * so does this, and says when it is not.
 */
void b67_phy_ac_mac_check(struct b67_wl *wl)
{
	if (b67_read32(wl, B67_MMIO_MACCTL) & B67_MACCTL_ENABLED)
		dev_warn_once(&wl->core->dev, "AC-PHY: programmed with the MAC enabled\n");
}

/*
 * The CCA's reset, with the PHY's clock forced on from the MAC's side: as
 * b43's on the AC-PHY rev 1 and b67_phy_ax_reset_cca(), whose forced gated
 * clock of the core is outside the window the capture watched. The RF
 * sequencer's mode is read back and written with @rfseq_clear cleared.
 */
static void __b67_phy_ac_reset_cca(struct b67_wl *wl, u16 rfseq_clear)
{
	b67_maskset16(wl, B67_MMIO_PSM_PHY_HDR,
		      (u16)~(B67_PSM_PHY_HDR_UNK_8000 |
			     B67_PSM_PHY_HDR_FORCE_CLK),
		      B67_PSM_PHY_HDR_FORCE_CLK);
	b67_phy_set(wl, B67_PHY_AC_BBCFG, B67_PHY_AC_BBCFG_RSTCCA);
	b67_phy_clear(wl, B67_PHY_AC_BBCFG, B67_PHY_AC_BBCFG_RSTCCA);
	b67_write16(wl, B67_MMIO_PSM_PHY_HDR, B67_PSM_PHY_HDR_CLOCK_EN);
	b67_write16(wl, B67_MMIO_PSM_PHY_HDR,
		    B67_PSM_PHY_HDR_UNK_8000 | B67_PSM_PHY_HDR_CLOCK_EN);
	b67_phy_clear(wl, B67_PHY_AC_RFSEQ_MODE, rfseq_clear);
}

void b67_phy_ac_reset_cca(struct b67_wl *wl)
{
	__b67_phy_ac_reset_cca(wl, 0);
}

/*
 * One RF sequence of @trigger, forced with the sequencer's overrides and bit
 * 0 of the table gate, both put back as they were: b43's
 * b43_phy_ac_force_rf_sequence() on the AC-PHY rev 1.
 */
int b67_phy_ac_rfseq(struct b67_wl *wl, u16 trigger)
{
	u16 mode = b67_phy_read(wl, B67_PHY_AC_RFSEQ_MODE);
	u16 gate = b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	int err;

	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_MODE, B67_PHY_AC_RFSEQ_MODE_CORES |
		    B67_PHY_AC_RFSEQ_MODE_TROVER);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_TRIGGER, trigger);
	err = b67_phy_ac_poll(wl, B67_PHY_AC_RFSEQ_STATUS, trigger, 0);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_MODE, mode);
	b67_phy_write(wl, B67_PHY_AC_TBL_GATE, gate);

	return err;
}

/*
 * The index a core's TX power loop starts from: that of its estimate, at an
 * init its own
 */
static u16 b67_phy_ac_tpc_start(const struct b67_phy_ac_tune *t,
				unsigned int core)
{
	return B67_PHY_AC_TPC_START_SET |
	       FIELD_PREP(B67_PHY_AC_TPC_START_INDEX,
			  b67_phy_ac_sel(t, B67_PHY_AC_TPC_START_INIT,
					 FIELD_GET(B67_PHY_AC_TPC_EST_INDEX,
						   t->tpc_est[core])));
}

/*
 * The radio's reset through the PHY's RF control, as the AX-PHY's in
 * b67_phy_ax_afe_up() and b43's in b43_radio_2069_init(): both hold the
 * command at 7 for about a millisecond, which the capture, without times,
 * cannot say of this chip.
 */
static void b67_phy_ac_radio_reset(struct b67_wl *wl)
{
	b67_phy_ac_mac_check(wl);
	b67_write16(wl, B67_MMIO_PHY0, 0x0000);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0728, 0x0000);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0720, 0x03ff);
	b67_phy_write(wl, 0x0415, 0x0000);
	b67_phy_write(wl, 0x040e, 0x0000);
	b67_phy_write(wl, 0x040c, 0x2000);
	b67_phy_write(wl, B67_PHY_AC_RFCTL_CMD, 0x0000);
	b67_phy_write(wl, 0x0417, 0x0000);
	b67_phy_write(wl, 0x0416, 0x000d);
	b67_phy_write(wl, B67_PHY_AC_RFCTL_CMD, 0x0007);
	fsleep(1000);
	b67_phy_write(wl, B67_PHY_AC_RFCTL_CMD, 0x0006);
}

/*
 * The radio from its reset to its calibrations, as the AX-PHY's
 * b67_radio_20704_init()
 */
static void b67_phy_ac_radio_init(struct b67_wl *wl)
{
	b67_phy_ac_radio_reset(wl);
	b67_radio_20693_defaults(wl);
	/* The RF control back to the sequencer, as after the AX's radio init */
	b67_phy_write(wl, 0x0417, 0x000d);
	b67_phy_write(wl, B67_PHY_AC_RFCTL_CMD, 0x0002);
	b67_phy_write(wl, 0x0728, 0x0180);
	b67_phy_write(wl, 0x0417, 0x0004);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0728, 0x0080);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0720, 0x0180);
	b67_radio_20693_cals(wl);
}

/*
 * The RF controls' overrides off, as the AX-PHY's b67_phy_ax_override_init(),
 * after a look at the PHY's state
 */
static void b67_phy_ac_override_init(struct b67_wl *wl)
{
	static const u16 regs[][2] = {
		{ 0x073e, 0x0000 }, { 0x0725, 0x0000 }, { 0x0722, 0x0000 },
		{ 0x0723, 0x0000 }, { 0x0724, 0x0000 }, { 0x0725, 0x0000 },
		{ 0x0726, 0x0000 }, { 0x0727, 0x0000 }, { 0x0750, 0x0000 },
		{ 0x0728, 0x0080 }, { 0x0720, 0x0180 }, { 0x0729, 0x0000 },
		{ 0x0721, 0x5000 },
	};

	b67_shm_read16(wl, B67_SHM_SHARED, 0x008a);
	b67_phy_rewrite(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_rewrite(wl, 0x01b0);
	b67_phy_read(wl, 0x0000);
	b67_phy_write(wl, 0x0410, 0x0077);
	b67_phy_write_list(wl, B67_PHY_AC_ALL_CORES, regs, ARRAY_SIZE(regs));
	b67_phy_read(wl, 0x073a);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x073a, 0x0100);
	b67_phy_read(wl, 0x0725);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0725, 0x0400);
}

/* The PHY's tables that an up loads once, the same for every chanspec */
static void b67_phy_ac_tables_init(struct b67_wl *wl)
{
	unsigned int core;

	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, 0x01, 0x000, 16, 128, b67_actab_01_000);
	b67_actab_write_bulk_locked(wl, 0x02, 0x000, 16, 38, b67_actab_02_000);
	b67_actab_write_bulk_locked(wl, 0x19, 0x000, 32, 256, b67_actab_19_000);
	b67_actab_write_bulk_locked(wl, 0x05, 0x000, 32, 22, b67_actab_05_000);
	b67_actab_write_bulk_locked(wl, 0x06, 0x000, 32, 18, b67_actab_06_000);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_actab_write_bulk_locked(wl, B67_ACTAB_ESTPWR(core), 0x000,
					    16, 256, b67_actab_40_000);
	b67_actab_write_bulk_locked(wl, 0x25, 0x000, 32, 48, b67_actab_25_000);
	b67_actab_write_bulk_locked(wl, 0x0b, 0x000, 32, 22, b67_actab_05_000);
	b67_actab_write_cells(wl, 0x04, 0x000, 16, 256, b67_actab_04_000);
	b67_actab_write_cells(wl, 0x03, 0x000, 32, 256, b67_actab_03_000);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_actab_write_cells(wl, B67_ACTAB_IQCOEFF(core), 0x000, 32,
				      128, b67_actab_41_000);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_actab_write_cells(wl, B67_ACTAB_LOFT(core), 0x000, 16, 128,
				      b67_actab_42_000);
	b67_phy_ac_tbl_unlock(wl);
}

/* What only the init of an up has, before the chanspec */
static void b67_phy_ac_init(struct b67_wl *wl)
{
	u16 co;

	b67_phy_ac_radio_init(wl);
	b67_phy_ac_override_init(wl);
	b67_phy_ac_tables_init(wl);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x0645, 0x025c);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x064c, 0x025c);
	b67_phy_write(wl, B67_PHY_AC_ALL_CORES | 0x06b6, 0x025c);
	for_each_core(co) {
		b67_phy_rewrite(wl, 0x0729 + co);
		b67_phy_set(wl, 0x0721 + co, 0x0001);
	}
}

/* Each core's 0x1688 to 0x1697, which an init writes before and after */
static void b67_phy_ac_1688_write(struct b67_wl *wl)
{
	static const u16 regs[][2] = {
		{ 0x1688, 0x043f }, { 0x1689, 0x043f }, { 0x168a, 0x043f },
		{ 0x168b, 0x043f }, { 0x168c, 0x043f }, { 0x168d, 0x043f },
		{ 0x168e, 0x043f }, { 0x168f, 0x043f }, { 0x1690, 0x03bf },
		{ 0x1691, 0x03bf }, { 0x1692, 0x03bf }, { 0x1693, 0x03bf },
		{ 0x1694, 0x03bf }, { 0x1695, 0x03bf }, { 0x1696, 0x03bf },
		{ 0x1697, 0x03bf },
	};
	u16 co;

	for_each_core(co)
		b67_phy_write_list(wl, co, regs, ARRAY_SIZE(regs));
}

static void b67_phy_ac_1688_init(struct b67_wl *wl)
{
	b67_phy_set(wl, 0x040a, 0x0200);
	b67_phy_ac_1688_write(wl);
}

/*
 * boardflags4: the RX cores come from the NVRAM's sw_rxchain_mask too, and
 * the TX chains from sw_txchain_mask (traced on the RT-AC86U, router-batch1 A)
 */
#define B67_BFL4_SW_CHAINS	BIT(8)

/*
 * The board's RX cores: rxchain, all four when it is not set. The TX power
 * loops, the TSSI and the calibrations skip the other cores too (router-batch1
 * A, R4 and R8: rxchain 0xb, txchain 0xf; whether txchain counts as well is
 * not traced).
 */
u8 b67_phy_ac_rxchain(struct b67_wl *wl)
{
	return wl->core->bus->sprom.rxchain & 0xf ? : 0xf;
}

/*
 * The RX cores that the firmware uses outside the calibrations: rxchain,
 * and with B67_BFL4_SW_CHAINS sw_rxchain_mask (none without the key). No
 * trace has both masks other than 0xf: the AND is an inference.
 */
u8 b67_phy_ac_rxcores(struct b67_wl *wl)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;

	if (!(sprom->boardflags4 & B67_BFL4_SW_CHAINS))
		return b67_phy_ac_rxchain(wl);
	return b67_phy_ac_rxchain(wl) & sprom->sw_rxchain_mask;
}

/*
 * The number of TX chains: 4, and with B67_BFL4_SW_CHAINS those of
 * sw_txchain_mask; mask 0 or no key gives 4 (traced with 0xf, 0xb, 0x7,
 * 0x3, 0 and no key).
 */
unsigned int b67_phy_ac_txchains(struct b67_wl *wl)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;

	if ((sprom->boardflags4 & B67_BFL4_SW_CHAINS) &&
	    (sprom->sw_txchain_mask & 0xf))
		return hweight8(sprom->sw_txchain_mask & 0xf);
	return B67_PHY_AC_CORES;
}

/*
 * The RF controls' overrides of each core cleared, and their counterparts
 * set, around a channel's setup: b67_phy_ac_override_set() puts them back.
 * The AX-PHY's b67_phy_ax_override_clear() has the same bits of 0x0601 and
 * 0x0173.
 */
void b67_phy_ac_override_clear(struct b67_wl *wl)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;
	u16 co;

	b67_phy_ac_mac_check(wl);
	/*
	 * With B67_BFL4_SW_CHAINS the firmware clears 0x0725 only when
	 * sw_txchain_mask is 0xf (traced with 0xf, 0xb, 0x7, 0x3, 0 and no key)
	 */
	if (!(sprom->boardflags4 & B67_BFL4_SW_CHAINS) ||
	    sprom->sw_txchain_mask == 0xf) {
		for_each_core(co) {
			b67_phy_clear(wl, 0x0725 + co, 0x0001);
			b67_phy_clear(wl, 0x0725 + co, 0x0200);
			b67_phy_clear(wl, 0x0725 + co, 0x0040);
		}
	}
	for_each_core(co) {
		b67_phy_clear(wl, 0x0601 + co, 0x0100);
		b67_phy_clear(wl, 0x0601 + co, 0x0400);
		b67_phy_clear(wl, 0x0601 + co, 0x0800);
	}
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0010);
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0020);
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0080);
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0400);
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0200);
	b67_phy_rewrite(wl, B67_PHY_AC_UNK_173);
	for_each_core(co)
		b67_phy_set(wl, 0x0601 + co, 0x1000);
	b67_phy_clear(wl, B67_PHY_AC_UNK_173, 0x0040);
	b67_phy_set(wl, 0x046a, 0x001e);
}

void b67_phy_ac_override_set(struct b67_wl *wl)
{
	u16 co;

	b67_phy_ac_mac_check(wl);
	for_each_core(co) {
		b67_phy_set(wl, 0x0739 + co, 0x0001);
		/* Changes 0x073a only on a core that b67_phy_ac_rfseq_bw_init() skips */
		b67_phy_set(wl, 0x073a + co, 0x0080);
		b67_phy_set(wl, 0x073a + co, 0x0008);
		b67_phy_set(wl, 0x0725 + co, 0x0001);
		b67_phy_set(wl, 0x0725 + co, 0x0200);
		b67_phy_set(wl, 0x0725 + co, 0x0040);
	}
	for_each_core(co) {
		b67_phy_set(wl, 0x0601 + co, 0x0100);
		b67_phy_set(wl, 0x0601 + co, 0x0400);
		b67_phy_set(wl, 0x0601 + co, 0x0800);
	}
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0010);
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0020);
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0080);
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0400);
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0200);
	b67_phy_rewrite(wl, B67_PHY_AC_UNK_173);
	for_each_core(co)
		b67_phy_clear(wl, 0x0601 + co, 0x1000);
	b67_phy_set(wl, B67_PHY_AC_UNK_173, 0x0040);
}

/*
 * The carrier search of the classifier and of each core, the clip
 * detection and the CCA, as the AX-PHY's b67_phy_ax_carrier_search(): the
 * classifier's CCK and OFDM off, then OFDM alone on
 */
void b67_phy_ac_carrier_search(struct b67_wl *wl, bool on)
{
	static const u16 regs[] = { 0x167d, 0x167c, 0x167f, 0x167e };
	unsigned int i;
	u16 co;

	if (on && wl->ac.band_2g)
		b67_phy_set(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_CCKEN |
			    B67_PHY_AC_CLASSCTL_OFDMEN);
	else if (on)
		b67_phy_set(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_OFDMEN);
	else
		b67_phy_clear(wl, B67_PHY_AC_CLASSCTL,
			      B67_PHY_AC_CLASSCTL_CCKEN |
			      B67_PHY_AC_CLASSCTL_OFDMEN);
	for_each_core(co)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			b67_phy_rmw(wl, regs[i] + co, 0x0010, on ? 0x0010 : 0);
	for_each_core(co)
		b67_phy_rmw(wl, 0x06d4 + co, B67_PHY_AC_CLIP_OFF,
			    on ? 0 : B67_PHY_AC_CLIP_OFF);
	b67_phy_write(wl, B67_PHY_AC_CCA_OFF, on ? 0x0fff : 0);
}

/*
 * B67_PHY_AC_TPC_EST of the core at @co. Before its loop has seen a frame
 * the index there is not the start's: this gives the start's then.
 */
static u16 b67_phy_ac_tpc_est(struct b67_wl *wl, u16 co)
{
	u16 est = b67_phy_read(wl, B67_PHY_AC_TPC_EST + co);

	if (est & (B67_PHY_AC_TPC_EST_VALID | B67_PHY_AC_TPC_EST_POWER))
		return est;
	return FIELD_PREP(B67_PHY_AC_TPC_EST_INDEX,
			  FIELD_GET(B67_PHY_AC_TPC_START_INDEX,
				    b67_phy_read(wl, B67_PHY_AC_TPC_START + co)));
}

/* What a switch keeps of the TX power loops, for their start */
static void b67_phy_ac_tpc_save(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	unsigned int core;
	u16 co;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		t->tpc_est[core] = b67_phy_ac_tpc_est(wl, co);
		b67_phy_read(wl, B67_PHY_AC_TPC_TARGET + co);
	}
	b67_phy_rewrite(wl, 0x0071);
	b67_phy_rewrite(wl, 0x0074);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x00e0);
}

/*
 * The chanspec for the microcode and the RX stopped, up to the PLL. Bit 0
 * of the table gate is set until the PLL is tuned.
 */
static void b67_phy_ac_chanspec_begin(struct b67_wl *wl,
				      struct b67_phy_ac_tune *t)
{
	if (t->sw)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN,
				t->chanspec);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0024, 0xffff);
	b67_phy_read(wl, B67_PHY_AC_CORECAP);
	if (!t->sw)
		b67_phy_ac_1688_init(wl);
	b67_phy_ac_override_clear(wl);
	b67_phy_ac_tbl_lock(wl);
	__b67_phy_ac_reset_cca(wl, B67_PHY_AC_RFSEQ_MODE_TROVER);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	/* An init has it since the core's reset, or from ac.c */
	if (t->sw && t->width)
		b67_ioctl_maskset(wl->core, ~B67_BCMA_IOCTL_PHY_BW,
				  t->rc2 ? B67_BCMA_IOCTL_PHY_BW_80MHZ :
					   B67_BCMA_IOCTL_PHY_BW_20MHZ);
	b67_phy_rmw(wl, B67_PHY_AC_BANDCTL, B67_PHY_AC_BANDCTL_5GHZ,
		    t->is_2g ? 0 : B67_PHY_AC_BANDCTL_5GHZ);
	b67_phy_ac_carrier_search(wl, false);
	b67_phy_ac_reset_cca(wl);
	if (t->sw)
		b67_phy_ac_tpc_save(wl, t);
	b67_phy_set(wl, B67_PHY_AC_TPC, 0x1000);
	b67_phy_clear(wl, B67_PHY_AC_TPC, 0x1000);
	if (t->rc2 && t->width)
		b67_radio_20693_pll1_on(wl);
	if (!t->sw && t->is_2g) {
		b67_radio_set(wl, 0x890, 0x0001);
		b67_radio_set(wl, 0xa91, 0x0001);
		b67_radio_clear(wl, 0x890, 0x0001);
		b67_radio_clear(wl, 0xa91, 0x0001);
	} else if (!t->sw) {
		b67_radio_20693_8a5_pulse(wl);
	}
}

/*
 * The radio's PLL to the channel, its VCO calibrated, whose results the
 * microcode is given, and the LOs; then bit 0 of the table gate, set by
 * b67_phy_ac_chanspec_begin(), cleared
 */
static void b67_phy_ac_radio_tune(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	u16 block;

	b67_radio_20693_pll_tune(wl, t->rc, t->g, t->freq, t->rc2, t->freq2,
				 t->sw && t->width);
	b67_radio_20693_vcocal(wl, t->rc2 ? B67_RADIO_20693_PLLS : 1,
			       t->radio_94d);
	/* A pointer, in halfwords: where the block is depends on the microcode */
	block = b67_shm_read16(wl, B67_SHM_SHARED, 0x0180) * 2;
	b67_shm_write16(wl, B67_SHM_SHARED, block + 0x1c, 0x1000 | t->radio_94d[0]);
	b67_shm_write16(wl, B67_SHM_SHARED, block + 0x24, 0x1000 | t->radio_94d[1]);
	b67_shm_write16(wl, B67_SHM_SHARED, block + 0x2c, 0x1000 | t->radio_94d[2]);
	b67_shm_write16(wl, B67_SHM_SHARED, block + 0x34, 0x1000 | t->radio_94d[2]);
	b67_radio_20693_lo_on(wl, t->width, t->rc2);
	b67_phy_clear(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
}

/*
 * Inference: bits of the table gate, which a switch leaves as they are, and
 * the RF sequence from reset to RX
 */
static void b67_phy_ac_gate_init(struct b67_wl *wl,
				 const struct b67_phy_ac_tune *t)
{
	/*
	 * A bit of each core, set once for each RX core in this order. An
	 * inference: it fits the RX cores 0xf, 0xb, 0x7 and 0 of the traces.
	 */
	static const u8 order[] = { 2, 3, 0, 1 };
	static const u16 bits[B67_PHY_AC_CORES] = {
		0x0040, 0x0080, 0x0100, 0x0400,
	};
	u8 rxcores = b67_phy_ac_rxcores(wl);
	unsigned int i;
	u16 co;

	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0040, 0x0040);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0080, 0x0080);
	for (i = 0; i < ARRAY_SIZE(order); i++)
		if (rxcores & BIT(order[i]))
			b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, bits[order[i]],
				    bits[order[i]]);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0100, 0x0100);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0400, 0x0400);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x0600 + co, 0x0008, 0x0008);
	}
	if (t->is_2g)
		b67_phy_write(wl, 0x03c4, 0x0668);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0200, 0x0200);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0010, 0x0010);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0001, 0x0001);
	b67_phy_rmw(wl, B67_PHY_AC_TBL_GATE, 0x0001, 0x0000);
	b67_phy_write(wl, 0x01f2, 0x00c8);
	b67_phy_write(wl, 0x0025, 0x0030);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RESET2RX);
}

/* The registers that an up sets once, before its tables (b43's
 * b43_phy_ac_set_reg_on_reset() has 0x02d1, 0x02d2 and 0x0358 to 0x035a)
 */
static void b67_phy_ac_regs_on_reset(struct b67_wl *wl)
{
	static const u16 regs[] = {
		0x0401, 0x0401, 0x0401, 0x0401, 0x0160, 0x0160, 0x01b0,
	};
	u16 co;

	b67_phy_rewrite(wl, 0x040f);
	b67_phy_rmw(wl, 0x0298, 0x2e00, 0x2600);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x167c + co, 0x0020, 0x0000);
		b67_phy_rmw(wl, 0x167d + co, 0x0020, 0x0000);
		b67_phy_rmw(wl, 0x167e + co, 0x0020, 0x0000);
		b67_phy_rmw(wl, 0x167f + co, 0x0020, 0x0000);
		b67_phy_rmw(wl, 0x1668 + co, 0x0018, 0x0010);
		b67_phy_rmw(wl, 0x1669 + co, 0x0018, 0x0010);
		b67_phy_rmw(wl, 0x166a + co, 0x0018, 0x0010);
		b67_phy_rmw(wl, 0x166b + co, 0x0018, 0x0010);
		b67_phy_rmw(wl, 0x1674 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1675 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1676 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1677 + co, 0x0d00, 0x0500);
		b67_phy_rewrite(wl, 0x0690 + co);
		b67_phy_rewrite(wl, 0x0690 + co);
		b67_radio_rmw(wl, 0x0df + co, 0x8000, 0x8000);
		b67_radio_rmw(wl, 0x0de + co, 0x0001, 0x0001);
		b67_phy_rmw(wl, 0x06e8 + co, 0x5300, 0x4000);
		b67_phy_rmw(wl, 0x06fe + co, 0x5300, 0x4000);
		b67_phy_rmw(wl, 0x06f7 + co, 0x0100, 0x0100);
	}
	b67_phy_rmw(wl, 0x02e3, 0x0c00, 0x0000);
	b67_phy_rmw(wl, 0x02e3, 0x000c, 0x0000);
	b67_phy_rmw(wl, 0x01ce, 0x0200, 0x0200);
	b67_phy_rewrite(wl, 0x0176);
	b67_phy_rewrite(wl, 0x0176);
	b67_phy_rmw(wl, 0x0364, 0x00ff, 0x0000);
	b67_phy_rmw(wl, 0x0176, 0x0040, 0x0040);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x07, 0x0e8, 16, 0x2b);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x07, 0x0e7, 16, 0x28);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_write(wl, 0x01f7, 0x1020);
	b67_phy_write(wl, 0x02e0, 0x07aa);
	b67_phy_rmw(wl, 0x0177, 0x0004, 0x0000);
	b67_phy_rmw(wl, 0x01a9, 0x3800, 0x1800);
	b67_phy_rmw(wl, 0x01a9, 0x4000, 0x0000);
	b67_phy_rmw(wl, 0x03a9, 0x0100, 0x0000);
	b67_phy_rmw(wl, 0x0174, 0x0400, 0x0400);
	b67_phy_write(wl, 0x0443, 0x001f);
	b67_phy_rmw(wl, 0x10f7, 0x0002, 0x0002);
	b67_phy_rewrite_list(wl, 0, regs, ARRAY_SIZE(regs));
	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_TRIGGER, 0x8000, 0x0000);
	b67_phy_rmw(wl, 0x001c, 0x0001, 0x0000);
	b67_phy_rmw(wl, 0x029e, 0x0002, 0x0002);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_MODE, 0x0000);
	b67_phy_rewrite(wl, 0x01ca);
	b67_phy_ac_reset_cca(wl);
	b67_phy_rmw(wl, 0x0072, 0x0004, 0x0004);
	b67_phy_rmw(wl, 0x01b0, 0x0020, 0x0000);
	b67_phy_rewrite(wl, 0x01b1);
	b67_phy_rmw(wl, 0x01b6, 0x8000, 0x0000);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x0690 + co, 0x0200, 0x0200);
		b67_phy_rmw(wl, 0x0690 + co, 0x0400, 0x0400);
	}
	b67_phy_write(wl, 0x01e6, 0x0030);
	b67_phy_write(wl, 0x0020, 0x0012);
	b67_phy_write(wl, 0x0027, 0x02a8);
	b67_phy_rewrite(wl, 0x02d1);
	b67_phy_rmw(wl, 0x02d1, 0x0060, 0x0040);
	b67_phy_rmw(wl, 0x02d1, 0x0400, 0x0400);
	b67_phy_rewrite(wl, 0x02d1);
	b67_phy_rewrite(wl, 0x02d2);
	b67_phy_rmw(wl, 0x02d2, 0x0060, 0x0040);
	b67_phy_rmw(wl, 0x02d2, 0x0600, 0x0400);
	b67_phy_rewrite(wl, 0x02d2);
	for_each_core(co) {
		b67_phy_rewrite(wl, 0x0728 + co);
		b67_phy_rewrite(wl, 0x0721 + co);
	}
	b67_phy_rewrite(wl, 0x03a9);
	b67_phy_write(wl, 0x0358, 0xc07f);
	b67_phy_write(wl, 0x0359, 0x0064);
	b67_phy_rmw(wl, 0x035a, 0x0324, 0x0024);
	b67_phy_rewrite(wl, B67_PHY_AC_RXCORES);
	b67_phy_rewrite(wl, B67_PHY_AC_RXCORES);
	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_MODE, 0x0200, 0x0200);
	b67_phy_write(wl, 0x01eb, 0x0208);
	b67_phy_rmw(wl, 0x01ce, 0x0800, 0x0800);
	b67_phy_rmw(wl, 0x01ce, 0x0400, 0x0000);
	b67_phy_write(wl, 0x02dc, 0x0000);
	b67_phy_rmw(wl, 0x1128, 0x8000, 0x8000);
	b67_phy_rmw(wl, 0x112a, 0x0002, 0x0002);
	b67_phy_rmw(wl, 0x112a, 0x0001, 0x0001);
	b67_phy_rmw(wl, 0x112a, 0x0020, 0x0020);
}

#define B67_FEM_IDLE	4	/* RX bypass with swctrlmap4_cfg bit 2, else misc */

/*
 * The state of each of the 16 cells of a band's half of a core's FEM control
 * table, as the firmware fills it from the NVRAM's swctrlmap4 values: read
 * from the traces of two boards (AP-344, RT-AC86U), both bands.
 */
static const u8 b67_fem_cell_state[16] = {
	B67_FEM_IDLE, SSBN_SWCTRLMAP4_MISC, SSBN_SWCTRLMAP4_RX, SSBN_SWCTRLMAP4_RXBYP,
	B67_FEM_IDLE, SSBN_SWCTRLMAP4_MISC, SSBN_SWCTRLMAP4_RX, SSBN_SWCTRLMAP4_RXBYP,
	B67_FEM_IDLE, SSBN_SWCTRLMAP4_TX, B67_FEM_IDLE, SSBN_SWCTRLMAP4_TX,
	B67_FEM_IDLE, SSBN_SWCTRLMAP4_TX, B67_FEM_IDLE, SSBN_SWCTRLMAP4_TX,
};

/* A core's 32 cells: 2.4 GHz first, then 5 GHz */
static void b67_phy_ac_femctrl_cells(const struct ssbn_sprom *sprom,
				     unsigned int core, u16 *cells)
{
	u8 idle = (sprom->swctrlmap4_cfg & 0x4) ? SSBN_SWCTRLMAP4_RXBYP :
						   SSBN_SWCTRLMAP4_MISC;
	unsigned int i;

	for (i = 0; i < 16; i++) {
		u8 s = b67_fem_cell_state[i] == B67_FEM_IDLE ? idle :
			b67_fem_cell_state[i];

		/* One nibble a core: an inference, the boards seen have all four equal */
		cells[i] = (sprom->swctrlmap4_2g[s] >> (4 * core)) & 0xf;
		cells[16 + i] = (sprom->swctrlmap4_5g[s] >> (4 * core)) & 0xf;
	}
}

/*
 * Each core's FEM control table, at its own 0x100 of table 0x0a: from the
 * board's NVRAM when it has the swctrlmap4 values, else the table of the
 * board it was read from
 */
static void b67_phy_ac_femctrl_init(struct b67_wl *wl,
				    const struct b67_phy_ac_tune *t)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;
	const u16 *fixed = t->is_2g ? b67_actab2g_0a_000 : b67_actab_0a_000;
	bool board = sprom->revision == 13 && sprom->swctrlmap4_cfg != 0xffff;
	unsigned int core;
	u16 cells[32];
	u16 gate;

	gate = b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (board)
			b67_phy_ac_femctrl_cells(sprom, core, cells);
		b67_actab_write_bulk(wl, B67_ACTAB_FEMCTRL, core * 0x100, 16, 32,
				     board ? cells : fixed);
	}
	b67_phy_ac_tbl_restore(wl, gate);
}

/*
 * The RF sequencer's table: five words of each core's block patched, each
 * read before it is written, then the commands and delays of its reset to
 * RX, RX to TX and TX to RX sequences (b43's offsets on the AC-PHY rev 1).
 */
static void b67_phy_ac_rfseq_init(struct b67_wl *wl)
{
	static const u16 blocks[B67_PHY_AC_CORES] = {
		0x3fa, 0x06a, 0x0da, 0x57a,
	};
	static const u8 words[] = { 1, 2, 4, 5 };
	u8 rxcores = b67_phy_ac_rxcores(wl);
	unsigned int core, i;
	u16 gate, off;

	gate = b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		/* The firmware skips the block of a core that does not receive */
		if (!(rxcores & BIT(core)))
			continue;
		for (i = 0; i < ARRAY_SIZE(words); i++) {
			off = blocks[core] + words[i];
			b67_actab_peek(wl, B67_ACTAB_RFSEQ, off, 16, 1);
			b67_actab_write(wl, B67_ACTAB_RFSEQ, off, 16, 0xb38);
			b67_actab_peek(wl, B67_ACTAB_RFSEQ, off, 16, 1);
			b67_actab_write(wl, B67_ACTAB_RFSEQ, off, 16, 0xe38);
		}
		b67_actab_peek(wl, B67_ACTAB_RFSEQ, blocks[core], 16, 1);
		b67_actab_write(wl, B67_ACTAB_RFSEQ, blocks[core], 16, 0x38);
	}
	b67_phy_ac_tbl_restore(wl, gate);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x020, 16, 16, b67_actab_07_020);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x090, 16, 16, b67_actab_07_090);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x000, 16, 16, b67_actab_07_000);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x070, 16, 16, b67_actab_07_070);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x010, 16, 16, b67_actab_07_010);
	b67_actab_write_bulk(wl, B67_ACTAB_RFSEQ, 0x080, 16, 16, b67_actab_07_080);
}

/*
 * Table 0x30 from 0x1000: three sections, of rows of 12, 8 and 6 cells, each
 * after a head of 3 cells and 5 cells the same in all three. Each section's
 * 56 rows are of its own 16, which it takes in the same order as the others.
 */
static const u8 b67_phy_ac_tab30_order[56] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15,
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
	0, 1, 2, 3, 4, 5, 6, 7, 8,
};

static const struct b67_phy_ac_tab30_sect {
	const u32 *head;
	unsigned int width;
	const u32 *rows[16];
} b67_phy_ac_tab30_sects[] = {
	{
		.head = b67_actab_30_1000,
		.width = 12,
		.rows = {
			b67_actab_30_1008, b67_actab_30_1014,
			b67_actab_30_1020, b67_actab_30_102c,
			b67_actab_30_1038, b67_actab_30_1044,
			b67_actab_30_1050, b67_actab_30_105c,
			b67_actab_30_1068, b67_actab_30_1074,
			b67_actab_30_1080, b67_actab_30_108c,
			b67_actab_30_1098, b67_actab_30_10a4,
			b67_actab_30_10b0, b67_actab_30_10bc,
		},
	},
	{
		.head = b67_actab_30_12a8,
		.width = 8,
		.rows = {
			b67_actab_30_12b0, b67_actab_30_12b8,
			b67_actab_30_12c0, b67_actab_30_12c8,
			b67_actab_30_12d0, b67_actab_30_12d8,
			b67_actab_30_12e0, b67_actab_30_12e8,
			b67_actab_30_12f0, b67_actab_30_12f8,
			b67_actab_30_1300, b67_actab_30_1308,
			b67_actab_30_1310, b67_actab_30_1318,
			b67_actab_30_1320, b67_actab_30_1328,
		},
	},
	{
		.head = b67_actab_30_1470,
		.width = 6,
		.rows = {
			b67_actab_30_1478, b67_actab_30_147e,
			b67_actab_30_1484, b67_actab_30_148a,
			b67_actab_30_1490, b67_actab_30_1496,
			b67_actab_30_149c, b67_actab_30_14a2,
			b67_actab_30_14a8, b67_actab_30_14ae,
			b67_actab_30_14b4, b67_actab_30_14ba,
			b67_actab_30_14c0, b67_actab_30_14c6,
			b67_actab_30_14cc, b67_actab_30_14d2,
		},
	},
};

static void b67_phy_ac_tab30_init(struct b67_wl *wl)
{
	const struct b67_phy_ac_tab30_sect *sect;
	unsigned int i, k;
	u16 off = 0x1000;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_tab30_sects); i++) {
		sect = &b67_phy_ac_tab30_sects[i];
		b67_actab_write_bulk(wl, 0x30, off, 32, 3, sect->head);
		off += 3;
		b67_actab_write_bulk(wl, 0x30, off, 32, 5, b67_actab_30_1003);
		off += 5;
		for (k = 0; k < ARRAY_SIZE(b67_phy_ac_tab30_order); k++) {
			b67_actab_write_bulk(wl, 0x30, off, 32, sect->width,
					     sect->rows[b67_phy_ac_tab30_order[k]]);
			off += sect->width;
		}
	}
}

/* Tables 0x19, 0x14, 0x30 and 0x10, after the RF sequencer's */
static void b67_phy_ac_tables_on_reset(struct b67_wl *wl)
{
	b67_actab_write_bulk(wl, 0x19, 0x000, 32, 64, b67_actab_19_000_2);
	b67_actab_write(wl, B67_ACTAB_RFSEQ, 0x0e8, 16, 0x2b);
	b67_actab_write(wl, B67_ACTAB_RFSEQ, 0x0e7, 16, 0x28);
	b67_actab_write(wl, B67_ACTAB_RFSEQ, 0x14b, 16, 0x82c0);
	b67_actab_write_bulk(wl, 0x14, 0x004, 48, 1, b67_actab_14_004);
	b67_actab_write_bulk(wl, 0x14, 0x005, 48, 1, b67_actab_14_005);
	b67_actab_write_bulk(wl, 0x14, 0x000, 48, 1, b67_actab_14_000);
	b67_actab_write_bulk(wl, 0x14, 0x001, 48, 1, b67_actab_14_001);
	b67_actab_write_bulk(wl, 0x14, 0x002, 48, 1, b67_actab_14_000);
	b67_actab_write_bulk(wl, 0x14, 0x003, 48, 1, b67_actab_14_003);
	b67_actab_write(wl, 0x30, 0x8000, 32, 0x4);
	b67_phy_ac_tab30_init(wl);
	b67_actab_write_bulk(wl, 0x10, 0x1030, 32, 2, b67_actab_10_1030);
}

/*
 * Inference: table 0x70 is the TX gain table, 128 cells of 48 bits as b43's
 * on the AC-PHY rev 1, loaded once a core; then each core's table 0x32
 * cells 0x60 to 0x62 and 0x06a0 and 0x06a1
 */
static void b67_phy_ac_txgain_init(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t)
{
	/* As b67_radio_20693_pll_tune() writes them, in the band's order */
	static const u16 radio_890[] = {
		0x890, 0x891, 0x891, 0x89c, 0x89c, 0x89e, 0x89e, 0x896, 0x896,
	};
	static const u16 radio_89c[] = {
		0x89c, 0x8a1, 0x89c, 0x8a2, 0x8a2, 0x8a1, 0x8a2, 0x8a3, 0x8a4,
		0x8a3, 0x8a3, 0x8a4, 0x8a4, 0x8a7, 0x8a9, 0x8ab, 0x8ad, 0x89c,
		0x89c,
	};
	u8 rxcores = b67_phy_ac_rxcores(wl);
	unsigned int core;
	u16 co;

	b67_phy_ac_tbl_lock(wl);
	if (t->is_2g)
		b67_phy_set(wl, 0x02e4, 0x0b00);
	else
		b67_phy_rmw(wl, 0x02e4, 0x0c00, 0x0800);
	b67_phy_write(wl, 0x01ec, t->is_2g ? 0x0002 : 0x9c40);
	b67_phy_rmw(wl, 0x029e, 0x0001, 0x0001);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_actab_write_bulk(wl, 0x70, 0x000, 48, 128,
				     t->is_2g ? b67_actab2g_70_000 :
						b67_actab_70_000);
	b67_phy_rewrite(wl, 0x0419);
	b67_phy_rewrite(wl, 0x0419);
	if (!t->is_2g)
		b67_radio_rewrite_list(wl, 0, radio_890, ARRAY_SIZE(radio_890));
	b67_radio_rewrite_list(wl, 0, radio_89c, ARRAY_SIZE(radio_89c));
	if (t->is_2g)
		b67_radio_rewrite_list(wl, 0, radio_890, ARRAY_SIZE(radio_890));
	for_each_core(co) {
		b67_phy_rewrite(wl, 0x0728 + co);
		b67_phy_rewrite(wl, 0x0721 + co);
	}
	for_each_core(co) {
		b67_phy_rewrite(wl, 0x0729 + co);
		b67_phy_rewrite(wl, 0x0721 + co);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f2, t->is_2g ? 0x01d5 : 0x05d7);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f4, t->is_2g ? 0x01d5 : 0x0457);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		/* Skipped for a core that does not receive, as in the traces */
		if (!(rxcores & BIT(core)))
			continue;
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_actab_write_bulk(wl, 0x32, 0x060 + 4 * core, 16, 2,
				     b67_actab_32_060);
		b67_actab_write(wl, 0x32, 0x062 + 4 * core, 16, 0x0);
		b67_phy_write(wl, 0x06a0 + co, 0x0000);
		b67_phy_write(wl, 0x06a1 + co, 0x0000);
	}
	b67_phy_ac_tbl_unlock(wl);
}

/*
 * The registers of the bandwidth, and the sequencer's second commands and
 * delays, at 0x030 to 0x0c0
 */
static void b67_phy_ac_rfseq_bw_init(struct b67_wl *wl,
				     const struct b67_phy_ac_tune *t)
{
	const struct b67_phy_ac_bw *bw = t->bw;
	u8 rxcores = b67_phy_ac_rxcores(wl);
	unsigned int core;
	u16 co;

	b67_phy_ac_tbl_lock(wl);
	b67_phy_rmw(wl, 0x0076, 0x0010, 0x0010);
	b67_phy_rmw(wl, 0x0076, 0x0003, bw->phy_0076);
	b67_phy_rmw(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_BW20,
		    bw->phy_0140);
	b67_phy_rmw(wl, 0x0164, 0x0010, bw->phy_0164);
	b67_phy_rmw(wl, 0x0180, 0x001e, bw->phy_0180);
	b67_phy_rmw(wl, 0x1141, 0x03ff, bw->phy_1141);
	b67_phy_rmw(wl, 0x1142, 0x0ebf, bw->phy_1142);
	b67_phy_rmw(wl, 0x1143, 0x003d, bw->phy_1143);
	b67_phy_rmw(wl, 0x1144, 0x0037, bw->phy_1144);
	b67_phy_rmw(wl, 0x1144, 0x3f00, bw->phy_1144_2);
	b67_phy_rmw(wl, 0x1145, 0x003b, bw->phy_1145);
	b67_phy_rmw(wl, 0x1145, 0x1b00, bw->phy_1145_2);
	b67_phy_rmw(wl, 0x1146, 0x0037, bw->phy_1144);
	b67_phy_rmw(wl, 0x1146, 0x3f00, bw->phy_1144_2);
	b67_phy_rmw(wl, 0x1147, 0x003b, bw->phy_1145);
	b67_phy_rmw(wl, 0x1147, 0x1b00, bw->phy_1145_2);
	b67_phy_rmw(wl, 0x1159, 0x0060, bw->phy_1159);
	b67_phy_rmw(wl, 0x1159, 0xec00, bw->phy_1159_2);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x1643 + co, 0x0010, bw->phy_1643);
		b67_phy_rmw(wl, 0x1644 + co, 0x1000, bw->phy_1644);
	}
	for_each_core(co)
		b67_phy_rmw(wl, 0x1645 + co, 0x00cb, bw->phy_1645);
	b67_phy_rmw(wl, 0x01ae, 0x00dc, bw->phy_01ae);
	b67_phy_rmw(wl, 0x01ae, 0x7800, bw->phy_01ae_2);
	b67_phy_rmw(wl, 0x0271, 0x003c, bw->phy_0271);
	b67_phy_rmw(wl, 0x1249, 0x012c, bw->phy_1249);
	b67_phy_rmw(wl, 0x124a, 0x01f3, bw->phy_124a);
	b67_phy_rmw(wl, 0x1259, 0x0007, bw->phy_1259);
	b67_phy_rmw(wl, 0x1259, 0x0040, bw->phy_1259_2);
	b67_phy_rmw(wl, 0x01b5, 0x001c, bw->phy_01b5);
	/* The radar detector's, of 5 GHz only */
	if (!t->is_2g) {
		b67_phy_rmw(wl, 0x0250, 0x002b, bw->phy_0250);
		b67_phy_rmw(wl, 0x0261, 0x003c, bw->phy_0271);
		b67_phy_rmw(wl, 0x0262, 0x0fff, bw->phy_0262 | 0x0080);
		b67_phy_rmw(wl, 0x0263, 0x002b, bw->phy_0250);
	}
	b67_phy_rmw(wl, 0x0312, 0x001a, bw->phy_0312);
	b67_phy_rmw(wl, 0x0313, 0x1a00, bw->phy_0313);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x06ed + co, 0x001e, bw->phy_06ed);
		b67_phy_rmw(wl, 0x06ef + co, 0x007f, bw->phy_06ef);
		b67_phy_rmw(wl, 0x06ef + co, 0x3a00, bw->phy_06ef_2);
	}
	b67_phy_rmw(wl, 0x0176, 0x0020, bw->phy_0176);
	for_each_core(co)
		b67_phy_rmw(wl, 0x06ef + co, 0x007c, bw->phy_06ef_3);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		/* Skipped for a core that does not receive, as in the traces */
		if (!(rxcores & BIT(core)))
			continue;
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_phy_rmw(wl, 0x073a + co, 0x0080, 0x0080);
		b67_phy_rmw(wl, 0x0725 + co, 0x0200, 0x0200);
	}
	b67_actab_write_bulk(wl, 0x07, 0x030, 16, 8, b67_actab_07_030);
	b67_actab_write_bulk(wl, 0x07, 0x0a0, 16, 8, b67_actab_07_0a0);
	b67_actab_write_bulk(wl, 0x07, 0x040, 16, 8, b67_actab_07_040);
	b67_actab_write_bulk(wl, 0x07, 0x0b0, 16, 8, b67_actab_07_0b0);
	b67_actab_write_bulk(wl, 0x07, 0x050, 16, 8, b67_actab_07_050);
	b67_actab_write_bulk(wl, 0x07, 0x0c0, 16, 8, b67_actab_07_0c0);
	b67_actab_write_bulk(wl, 0x07, 0x0b0, 16, 8, b67_actab_07_0b0_2);
	b67_phy_write(wl, 0x0171, bw->phy_0171);
	b67_phy_rmw(wl, 0x016e, 0x0008, bw->phy_016e);
	b67_phy_rmw(wl, 0x016e, 0x0004, bw->phy_016e_2);
	b67_phy_write(wl, 0x0197, bw->phy_0197);
	b67_phy_write(wl, 0x0198, bw->phy_0198);
	b67_phy_rewrite(wl, 0x0176);
	if (t->sw)
		b67_ioctl_maskset(wl->core, ~B67_IOCTL_BW_160,
				  t->rc2 ? B67_IOCTL_BW_160 : 0);
	if (t->mhz == 20) {
		b67_phy_write(wl, 0x5669, 0x2055);
		b67_phy_write(wl, 0x5668, 0x2055);
		b67_phy_rmw(wl, 0x0014, 0x0008, 0x0008);
	}
	b67_phy_rmw(wl, 0x02e0, 0x0400, bw->phy_02e0);
	b67_phy_ac_tbl_unlock(wl);
}

static void b67_phy_ac_rxcore_setstate(struct b67_wl *wl, u8 rxcores);

/* The PHY's registers and tables that an up sets once, after the PLL */
static void b67_phy_ac_phy_init(struct b67_wl *wl,
				const struct b67_phy_ac_tune *t)
{
	u8 rxcores = b67_phy_ac_rxcores(wl);

	b67_phy_ac_gate_init(wl, t);
	b67_phy_ac_regs_on_reset(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_femctrl_init(wl, t);
	b67_phy_ac_rfseq_init(wl);
	b67_phy_ac_tables_on_reset(wl);
	b67_phy_ac_tbl_unlock(wl);
	/* The traces have this only when some core does not receive */
	if (rxcores != 0xf)
		b67_phy_ac_rxcore_setstate(wl, rxcores);
	b67_phy_ac_txgain_init(wl, t);
	b67_phy_ac_rfseq_bw_init(wl, t);
}

/*
 * The resamplers of the channel's centre frequency f, exact on every chanspec
 * of the captures (test/b67_phy_ac/gen.py checks them on each):
 *
 * - the SFO (the AX-PHY's b67_phy_ax_bw_setup()): the band's edges and its
 *   centre in 2.5 MHz, and their reciprocals in 10 / 2^18;
 * - the Farrow resampler's deltaphase, both pairs of every core: round(N *
 *   2^30 / f), N being 45 at 80 MHz, 30 at 40 MHz and at 20 MHz from 5500
 *   MHz, 22.5 at 20 MHz below. b43's AC-PHY rev 1 has 30 and 45 alone;
 * - each core's 0x1636 and 0x1637, f * 4 / 45 in 16.16, of a meaning not
 *   known.
 */
static void b67_phy_ac_sfo_setup(struct b67_wl *wl, unsigned int f)
{
	b67_phy_write(wl, B67_PHY_AC_BW1A, DIV_ROUND_CLOSEST(4 * (f + 10), 10));
	b67_phy_write(wl, B67_PHY_AC_BW2, DIV_ROUND_CLOSEST(4 * f, 10));
	b67_phy_write(wl, B67_PHY_AC_BW3, DIV_ROUND_CLOSEST(4 * (f - 10), 10));
	b67_phy_write(wl, B67_PHY_AC_BW4, DIV_ROUND_CLOSEST(10 << 18, f + 10));
	b67_phy_write(wl, B67_PHY_AC_BW5, DIV_ROUND_CLOSEST(10 << 18, f));
	b67_phy_write(wl, B67_PHY_AC_BW6, DIV_ROUND_CLOSEST(10 << 18, f - 10));
}

/* The same six of the 80 MHz channel of each core, at 160 MHz */
static void b67_phy_ac_sfo_setup_160(struct b67_wl *wl,
				     const struct b67_phy_ac_tune *t)
{
	static const s8 edges[] = { 10, 0, -10 };
	unsigned int i;
	u16 co;

	for (i = 0; i < ARRAY_SIZE(edges); i++)
		for_each_core(co)
			b67_phy_write(wl, B67_PHY_AC_CORE_BW1A + i + co,
				      DIV_ROUND_CLOSEST(4 * (b67_phy_ac_core_freq(t, co) +
							     edges[i]), 10));
	for (i = 0; i < ARRAY_SIZE(edges); i++)
		for_each_core(co)
			b67_phy_write(wl, B67_PHY_AC_CORE_BW4 + i + co,
				      DIV_ROUND_CLOSEST(10 << 18,
							b67_phy_ac_core_freq(t, co) +
							edges[i]));
}

static u32 b67_phy_ac_farrow_dphase(const struct b67_phy_ac_tune *t,
				    unsigned int freq)
{
	/* 2 N */
	u32 n2 = t->mhz == 80 ? 90 : t->mhz == 20 && freq < 5500 ? 45 : 60;

	if (t->is_2g)
		return DIV_ROUND_CLOSEST_ULL((u64)80 << 29, 3 * freq);
	return DIV_ROUND_CLOSEST_ULL((u64)n2 << 29, freq);
}

/* Of the core at @co, or of every one with B67_PHY_AC_ALL_CORES */
static void b67_phy_ac_farrow_write(struct b67_wl *wl, u16 co, u32 dphase)
{
	b67_phy_write(wl, co + B67_PHY_AC_FARROW_DPHASE_LO, dphase & 0xffff);
	b67_phy_write(wl, co + B67_PHY_AC_FARROW_DPHASE_HI, dphase >> 16);
	b67_phy_write(wl, co + B67_PHY_AC_FARROW_DPHASE2_LO, dphase & 0xffff);
	b67_phy_write(wl, co + B67_PHY_AC_FARROW_DPHASE2_HI, dphase >> 16);
}

static void b67_phy_ac_farrow_setup(struct b67_wl *wl,
				    const struct b67_phy_ac_tune *t)
{
	u16 co;

	if (!t->rc2) {
		b67_phy_ac_farrow_write(wl, B67_PHY_AC_ALL_CORES,
					b67_phy_ac_farrow_dphase(t, t->freq));
		return;
	}
	for_each_core(co)
		b67_phy_ac_farrow_write(wl, co,
			b67_phy_ac_farrow_dphase(t, b67_phy_ac_core_freq(t, co)));
}

static u32 b67_phy_ac_1636(const struct b67_phy_ac_tune *t, u16 co)
{
	const unsigned int freq = b67_phy_ac_core_freq(t, co);

	return t->is_2g ? (freq << 16) / 5 : (freq * 4 << 16) / 45;
}

static void b67_phy_ac_1636_setup(struct b67_wl *wl,
				  const struct b67_phy_ac_tune *t)
{
	u16 co;

	for_each_core(co)
		b67_phy_rmw(wl, 0x1636 + co, 0xffff,
			    b67_phy_ac_1636(t, co) & 0xffff);
	for_each_core(co)
		b67_phy_rmw(wl, 0x1637 + co, 0x03ff, b67_phy_ac_1636(t, co) >> 16);
}

/*
 * The channel's registers: the resamplers', the row's, an RX to TX and a TX
 * to RX sequence with each core's 0x062, 0x05c and 0x073e forced, and
 * patches of the RF sequencer's table
 */
static void b67_phy_ac_chan_regs(struct b67_wl *wl,
				 const struct b67_phy_ac_tune *t)
{
	/* Inference: of the CCK receiver, which only 2.4 GHz writes */
	static const u16 regs_cck[][2] = {
		{ 0x034d, 0x0000 }, { 0x034e, 0x0000 }, { 0x034f, 0x0000 },
		{ 0x0350, 0x009f }, { 0x0351, 0x0000 }, { 0x0352, 0x0000 },
		{ 0x0353, 0x0000 },
	};
	/* Of each core; a core outside rxchain is skipped (R4, R8) */
	static const u16 rfseq_cells[B67_PHY_AC_CORES] = {
		0x3cd, 0x3dd, 0x3ed, 0x56d,
	};
	const unsigned int sb = FIELD_GET(B67_CHANSPEC_SB, t->chanspec);
	const u16 rfseq = t->is_2g ? 0x372 : 0x442;
	unsigned int core;
	u16 co;

	b67_phy_ac_mac_check(wl);
	b67_radio_rmw(wl, 0xc3d, 0x0004, 0x0004);
	/* Bit 8 is of 80 MHz, already there after an init */
	if (t->is_2g)
		b67_radio_rmw(wl, 0xc3c, 0x0e00, t->bw2g->radio_c3c);
	else
		b67_radio_rmw(wl, 0xc3c, 0x0f00, t->rc->radio_c3c |
			      (t->mhz == 80 ? 0x0100 : 0));
	b67_phy_ac_farrow_setup(wl, t);
	for_each_core(co) {
		b67_radio_read(wl, 0x062 + co);
		b67_radio_read(wl, 0x05c + co);
		b67_phy_read(wl, 0x073e + co);
		b67_phy_read(wl, 0x073e + co);
		b67_radio_rmw(wl, 0x062 + co, 0x4000, 0x4000);
		b67_radio_rewrite(wl, 0x05c + co);
		b67_phy_rmw(wl, 0x073e + co, 0x1000, 0x1000);
		b67_phy_rewrite(wl, 0x073e + co);
	}
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RX2TX);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_TX2RX);
	for_each_core(co) {
		b67_radio_rmw(wl, 0x062 + co, 0x4000, 0x0000);
		b67_radio_rewrite(wl, 0x05c + co);
		b67_phy_rewrite(wl, 0x073e + co);
		b67_phy_rmw(wl, 0x073e + co, 0x1000, 0x0000);
	}
	b67_phy_ac_reset_cca(wl);
	b67_phy_ac_1636_setup(wl, t);
	for_each_core(co)
		b67_phy_rmw(wl, 0x1637 + co, 0x4000, t->bw->phy_1637);
	b67_phy_rewrite(wl, 0x0601);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(b67_phy_ac_rxchain(wl) & BIT(core)))
			continue;
		b67_actab_peek(wl, 0x07, rfseq_cells[core], 16, 1);
		b67_actab_write(wl, 0x07, rfseq_cells[core], 16, rfseq);
	}
	b67_phy_ac_tbl_unlock(wl);
	if (t->rc2)
		b67_phy_ac_sfo_setup_160(wl, t);
	else
		b67_phy_ac_sfo_setup(wl, t->freq);
	if (t->mhz != 80)
		b67_phy_rmw(wl, 0x0164, 0x0010, sb ? 0x0010 : 0x0000);
	b67_phy_rmw(wl, B67_PHY_AC_SUBBAND, B67_PHY_AC_SUBBAND_PRIMARY,
		    FIELD_PREP(B67_PHY_AC_SUBBAND_PRIMARY, sb));
	for_each_core(co) {
		b67_phy_write(wl, 0x1660 + co, 0x01ff);
		b67_phy_write(wl, 0x1661 + co, 0x01ff);
		b67_phy_write(wl, 0x1662 + co, 0x01ff);
		b67_phy_write(wl, 0x1663 + co, 0x01ff);
	}
	b67_phy_rewrite(wl, 0x0164);
	if (t->is_2g)
		b67_phy_write_list(wl, 0, regs_cck, ARRAY_SIZE(regs_cck));
	b67_phy_read(wl, B67_PHY_AC_RFSEQ_CORES);
}

/*
 * The RX cores @rxcores, and the RF sequencer's TX cores, none and then all
 * four, with an RX to TX and a TX to RX sequence: as b43's
 * b43_phy_ac_rxcore_setstate() on the AC-PHY rev 1. The classifier's CCK
 * and OFDM are off meanwhile (as b67_phy_ac_cal_rxtx()); the CCA is reset.
 */
static void b67_phy_ac_rxcore_setstate(struct b67_wl *wl, u8 rxcores)
{
	u16 classctl, mode;

	b67_phy_ac_mac_check(wl);
	b67_phy_read(wl, B67_PHY_AC_RXCORES);
	classctl = b67_phy_read(wl, B67_PHY_AC_CLASSCTL);
	/* Before a calibration they are on: 0x0df7 to 0x0df4 (RT-AC86U) */
	b67_phy_clear(wl, B67_PHY_AC_CLASSCTL, B67_PHY_AC_CLASSCTL_CCKEN |
		      B67_PHY_AC_CLASSCTL_OFDMEN);
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	b67_phy_read(wl, B67_PHY_AC_RFSEQ_CORES);
	mode = b67_phy_read(wl, B67_PHY_AC_RFSEQ_MODE);
	b67_phy_rmw(wl, B67_PHY_AC_RXCORES, 0x000f, rxcores);
	/* Bits 7:4 are rxchain, also when @rxcores is less (R4, R8 vs A0) */
	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_CORES, 0x00f0,
		    b67_phy_ac_rxchain(wl) << 4);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_clear(wl, B67_PHY_AC_RFSEQ_CORES, B67_PHY_AC_RFSEQ_CORES_TX);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_MODE, B67_PHY_AC_RFSEQ_MODE_CORES);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_RX2TX);
	b67_phy_ac_rfseq(wl, B67_PHY_AC_RFSEQ_TX2RX);
	b67_phy_set(wl, B67_PHY_AC_RFSEQ_CORES, B67_PHY_AC_RFSEQ_CORES_TX);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_write(wl, B67_PHY_AC_RFSEQ_MODE, mode);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_clear(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_BIT0);
	b67_phy_write(wl, B67_PHY_AC_CLASSCTL, classctl);
	b67_phy_ac_reset_cca(wl);
}

/*
 * All the cores of rxchain, which the firmware sets in a MAC suspend of
 * their own before each calibration, also when they are the RX cores
 * already (every RT-AC86U run: 0x0160 = 0x8f, 0x8b with rxchain 0xb)
 */
void b67_phy_ac_cal_rxcores(struct b67_wl *wl)
{
	b67_phy_ac_rxcore_setstate(wl, b67_phy_ac_rxchain(wl));
}

/* 0x0321 to 0x0336, in the firmware's order */
static const u16 b67_phy_ac_crs_regs[] = {
	0x0324, 0x0330, 0x0321, 0x032d, 0x032a, 0x0336, 0x0327, 0x0333,
};

/*
 * Banks of the RX: 0x0321 to 0x0336, each core's 0x0710 to 0x0713 (b43's
 * CRS minimum power bank on the AC-PHY rev 1), core 0's cleared, and 0x1640
 * to 0x1648, of the row and, at an init, of its own
 */
static void b67_phy_ac_rx_banks(struct b67_wl *wl,
				const struct b67_phy_ac_tune *t)
{
	static const u16 regs_071x[][2] = {
		{ 0x0710, 0x0300 }, { 0x0710, 0x0003 }, { 0x0712, 0x0300 },
		{ 0x0712, 0x0003 }, { 0x0711, 0x0003 }, { 0x0711, 0x0300 },
		{ 0x0713, 0x0003 }, { 0x0713, 0x0300 },
	};
	u8 rxchain = b67_phy_ac_rxchain(wl);
	unsigned int i;
	u16 co, mask, val;

	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_read(wl, 0x06dd + co);
	if (t->is_2g)
		return;
	b67_phy_ac_mac_check(wl);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_crs_regs); i++)
		b67_phy_rmw(wl, b67_phy_ac_crs_regs[i], 0x007e, t->c->phy_0324);
	for (i = 0; i < ARRAY_SIZE(regs_071x); i++)
		b67_phy_clear(wl, regs_071x[i][0], regs_071x[i][1]);
	for (co = B67_PHY_AC_CORE_STRIDE;
	     co < B67_PHY_AC_CORES * B67_PHY_AC_CORE_STRIDE;
	     co += B67_PHY_AC_CORE_STRIDE) {
		b67_phy_rmw(wl, 0x0710 + co, 0x0800, t->c->phy_0910);
		b67_phy_rmw(wl, 0x0710 + co, 0x0008, t->c->phy_0910_2);
		b67_phy_rmw(wl, 0x0712 + co, 0x0800, t->c->phy_0910);
		b67_phy_rmw(wl, 0x0712 + co, 0x0008, t->c->phy_0910_2);
		b67_phy_rmw(wl, 0x0711 + co, 0x0008, t->c->phy_0910_2);
		b67_phy_rmw(wl, 0x0711 + co, 0x0800, t->c->phy_0910);
		b67_phy_rmw(wl, 0x0713 + co, 0x0008, t->c->phy_0910_2);
		b67_phy_rmw(wl, 0x0713 + co, 0x0800, t->c->phy_0910);
	}
	for_each_core(co) {
		mask = co ? 0x0056 : 0x0076;
		val = co ? b67_phy_ac_sel(t, 0x0016, t->c->phy_1840) :
			   b67_phy_ac_sel(t, 0x0020, t->c->phy_1640);
		b67_phy_rmw(wl, 0x1640 + co, mask, val);
		b67_phy_rmw(wl, 0x1646 + co, mask, val);
		b67_phy_rmw(wl, 0x1647 + co, mask, val);
		b67_phy_rmw(wl, 0x1648 + co, mask, val);
	}
}

/*
 * Inference: the RP calibration's coefficients, as b43's of table 0x11 on
 * the AC-PHY rev 1 (b43_phy_ac_rpcal_coeff()): each cell holds the
 * rotations of two bytes, one pair of cells per 5 GHz sub-band here. Where
 * the bytes come from is not known: the board's SROM rev 13 maps have other
 * rpcal words, or none.
 */
static void b67_phy_ac_rpcal_load(struct b67_wl *wl,
				  const struct b67_phy_ac_tune *t)
{
	/* 2.4 GHz's cells are trace A's */
	const u16 *c0 = t->is_2g ? b67_actab2g_11_000 : t->c->tab_11_000;
	const u16 *c1 = t->is_2g ? b67_actab2g_11_001 : t->c->tab_11_001;
	unsigned int k;

	for (k = 0; k < 0x100; k += 2) {
		b67_actab_write_bulk(wl, B67_ACTAB_RPCAL, k, 48, 1, c0);
		b67_actab_write_bulk(wl, B67_ACTAB_RPCAL, k + 1, 48, 1, c1);
		b67_actab_write_bulk(wl, B67_ACTAB_RPCAL, k + 0x40, 48, 1, c0);
		b67_actab_write_bulk(wl, B67_ACTAB_RPCAL, k + 0x41, 48, 1, c1);
	}
}

/*
 * The channel's tables: b43's chan_tables() on the AC-PHY rev 1 has the
 * same coefficients at 0x00ec to 0x00f5 before table 0x11
 */
static void b67_phy_ac_chan_tables(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t)
{
	static const u16 regs[][2] = {
		{ 0x00ec, 0x0edb }, { 0x00ed, 0x01ab }, { 0x00ee, 0x0003 },
		{ 0x00ef, 0x0d1d }, { 0x00f0, 0x0172 }, { 0x00f1, 0x0003 },
		{ 0x00f2, 0x0c77 }, { 0x00f3, 0x00a9 }, { 0x00f4, 0x0003 },
		{ 0x00f5, 0x0082 },
	};
	/*
	 * Inference: the OFDM frames' low-pass filter for the band's upper
	 * edge. Read as three (a1, a2) pairs in 1/1024 at 40 MHz, it is flat
	 * over a 20 MHz channel's tones and 20 dB down at 11 MHz.
	 */
	static const u16 edge[][2] = {
		{ 0x00b0, 0x0f6b }, { 0x00b1, 0x0339 }, { 0x00b2, 0x0002 },
		{ 0x00b3, 0x0e29 }, { 0x00b4, 0x01e5 }, { 0x00b5, 0x0003 },
		{ 0x00b6, 0x0cb2 }, { 0x00b7, 0x00f0 }, { 0x00b8, 0x0003 },
		{ 0x00b9, 0x0054 },
	};

	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_CORES);
	b67_phy_rewrite(wl, 0x03a9);
	b67_phy_write_list(wl, 0, regs, ARRAY_SIZE(regs));
	if (t->chanspec == B67_PHY_AC_CHANSPEC_13)
		b67_phy_write_list(wl, 0, edge, ARRAY_SIZE(edge));
	b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_rpcal_load(wl, t);
	b67_phy_ac_tbl_unlock(wl);
	b67_radio_rewrite(wl, 0xcbd);
	b67_radio_rewrite(wl, 0xcb3);
	b67_radio_rewrite(wl, 0xccc);
	b67_radio_rewrite(wl, 0xcc0);
}

/* The channel's PHY; an up reads the TSF after it, a switch later */
static void b67_phy_ac_chan_setup(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	if (!t->sw)
		b67_phy_ac_phy_init(wl, t);
	else if (t->width)
		b67_phy_ac_rfseq_bw_init(wl, t);
	b67_phy_ac_chan_regs(wl, t);
	/* rxchain's cores for the banks, then the RX cores (as the traces) */
	b67_phy_ac_rxcore_setstate(wl, b67_phy_ac_rxchain(wl));
	b67_phy_ac_rx_banks(wl, t);
	b67_phy_ac_rxcore_setstate(wl, b67_phy_ac_rxcores(wl));
	b67_phy_ac_chan_tables(wl, t);
	if (!t->sw) {
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);
	}
}

/*
 * What the RX gain tables of a band have of their own: the band's row of
 * table 0x15 in each core's 0x18 cells, its cells and the seventh one; table
 * 0x44's cells at 0x008 and at 0x010 of the gain limits; the bank's copies
 */
struct b67_phy_ac_rxgain {
	u16 tab15;
	const u16 *tab15_cells;
	u16 tab15_7;
	const u16 *gain_008, *gain_010;
	const u16 *const *tab39;
	const u16 *const *bank_gains;
	const u32 *const *bank_147;
};

static const u16 *const b67_phy_ac_tab39[12] = {
	b67_actab_39_000, b67_actab_39_008, b67_actab_15_010,
	b67_actab_39_018, b67_actab_39_008, b67_actab_15_010,
	b67_actab_39_030, b67_actab_39_008, b67_actab_15_010,
	b67_actab_39_048, b67_actab_39_008, b67_actab_15_010,
};

static const u16 *const b67_phy_ac_bank_gains[B67_PHY_AC_CORES] = {
	b67_actab_145_000, b67_actab_165_000, b67_actab_185_000,
	b67_actab_1a5_000,
};

static const u32 *const b67_phy_ac_bank_147[B67_PHY_AC_CORES] = {
	b67_actab_147_000, b67_actab_167_000, b67_actab_187_000,
	b67_actab_1a7_000,
};

static const u16 *const b67_phy_ac_tab39_2g[12] = {
	b67_actab2g_39_000, b67_actab2g_39_008, b67_actab_15_010,
	b67_actab2g_39_018, b67_actab2g_39_020, b67_actab_15_010,
	b67_actab2g_39_030, b67_actab2g_39_038, b67_actab_15_010,
	b67_actab2g_39_048, b67_actab2g_39_050, b67_actab_15_010,
};

static const u16 *const b67_phy_ac_bank_gains_2g[B67_PHY_AC_CORES] = {
	b67_actab2g_145_000, b67_actab2g_165_000, b67_actab2g_185_000,
	b67_actab2g_1a5_000,
};

static const u32 *const b67_phy_ac_bank_147_2g[B67_PHY_AC_CORES] = {
	b67_actab2g_147_000, b67_actab2g_167_000, b67_actab2g_187_000,
	b67_actab2g_1a7_000,
};

/* Of 5 GHz and of 2.4 GHz */
static const struct b67_phy_ac_rxgain b67_phy_ac_rxgains[2] = {
	{
		.tab15 = 0x008, .tab15_cells = b67_actab_15_008, .tab15_7 = 0x6,
		.gain_008 = b67_actab_44_008, .gain_010 = b67_actab_44_010,
		.tab39 = b67_phy_ac_tab39, .bank_gains = b67_phy_ac_bank_gains,
		.bank_147 = b67_phy_ac_bank_147,
	}, {
		.tab15 = 0x000, .tab15_cells = b67_actab2g_15_000,
		.tab15_7 = 0x4e,
		.gain_008 = b67_actab2g_44_008, .gain_010 = b67_actab2g_44_010,
		.tab39 = b67_phy_ac_tab39_2g,
		.bank_gains = b67_phy_ac_bank_gains_2g,
		.bank_147 = b67_phy_ac_bank_147_2g,
	},
};

static const struct b67_phy_ac_rxgain *b67_phy_ac_rxgain(struct b67_wl *wl)
{
	return &b67_phy_ac_rxgains[wl->ac.band_2g];
}

/* Table 0x15's cells of the band in each core's block, and its 0x0730 */
static void b67_phy_ac_tab15_load(struct b67_wl *wl)
{
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_write_cells(wl, 0x15, rg->tab15 + core * 0x18, 16, 6,
				      rg->tab15_cells);
		b67_phy_rewrite(wl, 0x0730 + core * B67_PHY_AC_CORE_STRIDE);
	}
}

/* Table 0x5e of a core, at 0x010 to 0x060 */
static void b67_phy_ac_tab5e_load(struct b67_wl *wl, unsigned int core)
{
	u16 id = 0x5e + core * B67_ACTAB_CORE_STRIDE;

	b67_actab_write_bulk(wl, id, 0x010, 16, 7, b67_actab_5e_010);
	b67_actab_write_bulk(wl, id, 0x050, 16, 7, b67_actab_5e_010);
	b67_actab_write_bulk(wl, id, 0x020, 16, 13, b67_actab_5e_020);
	b67_actab_write_bulk(wl, id, 0x060, 16, 13, b67_actab_5e_020);
}

/*
 * Every core's gains of table 0x5e and its gain tables at 0x008 and 0x010,
 * and with @mixers at 0x020: as the AX-PHY's b67_phy_ax_gainlimits()
 */
static void b67_phy_ac_gainlimits(struct b67_wl *wl, bool mixers)
{
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	unsigned int core, pass;
	u16 gate;

	for (pass = 0; pass < 2; pass++)
		for (core = 0; core < B67_PHY_AC_CORES; core++)
			b67_phy_ac_tab5e_load(wl, core);
	gate = b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_tab15_load(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x008, 16, 6,
				     rg->gain_008);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x008, 16, 6,
				     b67_actab_45_008);
	}
	b67_phy_ac_tbl_restore(wl, gate);
	gate = b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_tab15_load(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x010, 16, 7,
				     rg->gain_010);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x010, 16, 7,
				     b67_actab_45_010);
	}
	b67_phy_ac_tbl_restore(wl, gate);
	if (!mixers)
		return;
	gate = b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		u16 id = 0x5e + core * B67_ACTAB_CORE_STRIDE;

		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x020, 16, 13,
				     b67_actab_44_020);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x020, 16, 13,
				     b67_actab_45_020);
		b67_actab_write_bulk(wl, id, 0x020, 16, 13, b67_actab_5e_020);
		b67_actab_write_bulk(wl, id, 0x060, 16, 13, b67_actab_5e_020);
	}
	b67_phy_ac_tbl_restore(wl, gate);
}

/* An entry of the board's rx gains that is erased (7, 15, 1) or not there */
static bool
b67_phy_ac_board_rxgains_unset(const struct ssbn_sprom_rxgains *rx,
			       unsigned int core)
{
	return (rx->absent & BIT(core)) ||
	       (rx->elnagain[core] == 7 && rx->triso[core] == 15 &&
		rx->trelnabyp[core] == 1);
}

/*
 * The rx gain entry that the firmware takes for core @core: rxgains2g on
 * 2.4 GHz, rxgains5g below channel 100, and from 100 rxgains5gh, or 5gm in
 * its place when that core's 5gh entry is unset, or 5g when 5gm is unset
 * too. Traced on the RT-AC86U with NVRAM variants (scans of 36-64 and
 * 100-140). This is not b43_phy_ac_rxgains(), which falls back to 5g.
 */
static const struct ssbn_sprom_rxgains *
b67_phy_ac_board_rxgains(struct b67_wl *wl, const struct b67_phy_ac_tune *t,
			 unsigned int core)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;

	if (t->is_2g)
		return &sprom->rxgains_2g;
	if (FIELD_GET(B67_CHANSPEC_CHAN, t->chanspec) < 100)
		return &sprom->rxgains_5gl;
	if (!b67_phy_ac_board_rxgains_unset(&sprom->rxgains_5gh, core))
		return &sprom->rxgains_5gh;
	if (!b67_phy_ac_board_rxgains_unset(&sprom->rxgains_5gm, core))
		return &sprom->rxgains_5gm;
	return &sprom->rxgains_5gl;
}

/*
 * The board's TR switch isolation (trisoa) of core @core, plus 4, in bits
 * 13:9 of 0x06f9: the firmware writes it at each up (traced on the
 * RT-AC86U with each value 0 to 15, on 2.4 and 5 GHz). Without the board's
 * data, the AP-344's values (7 and 5).
 */
static void b67_phy_ac_triso(struct b67_wl *wl, const struct b67_phy_ac_tune *t,
			     unsigned int core)
{
	u16 co = core * B67_PHY_AC_CORE_STRIDE;

	if (wl->core->bus->sprom.revision < 11) {
		b67_phy_rmw(wl, 0x06f9 + co, 0x0d00, t->is_2g ? 0x0400 : 0);
		return;
	}
	b67_phy_rmw(wl, 0x06f9 + co, 0x3f00,
		    (b67_phy_ac_board_rxgains(wl, t, core)->triso[core] + 4) << 9);
}

/*
 * A core's gain tables, with every core's again in between; an init then
 * reads some of them back. As the AX-PHY's b67_phy_ax_gaintbl_setup().
 */
static void b67_phy_ac_gaintbl_core(struct b67_wl *wl,
				    const struct b67_phy_ac_tune *t,
				    unsigned int core)
{
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	u16 gain = B67_ACTAB_GAIN(core), bits = B67_ACTAB_GAINBITS(core);
	u16 id = 0x5e + core * B67_ACTAB_CORE_STRIDE;

	b67_phy_ac_triso(wl, t, core);
	b67_phy_rewrite(wl, 0x06f9 + co);
	b67_actab_write_bulk(wl, gain, 0x000, 16, 2, b67_actab_44_000);
	b67_actab_write_bulk(wl, gain, 0x000, 16, 2, b67_actab_44_000);
	b67_actab_write_bulk(wl, bits, 0x000, 16, 2, b67_actab_32_060);
	b67_actab_write_bulk(wl, id, 0x000, 16, 2, b67_actab_32_060);
	b67_actab_write_bulk(wl, id, 0x040, 16, 2, b67_actab_32_060);
	b67_actab_write_bulk(wl, 0x15, 0x010 + core * 0x18, 16, 7,
			     b67_actab_15_010);
	b67_phy_ac_gainlimits(wl, true);
	b67_actab_write_bulk(wl, gain, 0x070, 16, 3, b67_actab_44_070);
	b67_actab_write_bulk(wl, bits, 0x070, 16, 3, b67_actab_45_070);
	b67_actab_write_bulk(wl, id, 0x070, 16, 3, b67_actab_5e_070);
	b67_actab_write_bulk(wl, id, 0x0b0, 16, 3, b67_actab_5e_070);
	b67_phy_write(wl, 0x06fa + co, wl->ac.band_2g ? 0x0fad : 0x001d);
	b67_phy_rewrite(wl, 0x040f);
	b67_actab_write(wl, 0x15, rg->tab15 + 6 + core * 0x18, 16, rg->tab15_7);
	b67_actab_write(wl, bits, 0x006, 16, 0x6);
	if (t->sw)
		return;
	b67_actab_peek(wl, bits, 0x000, 16, 1);
	b67_actab_peek(wl, bits, 0x020, 16, 10);
	b67_actab_peek(wl, gain, 0x060, 16, 8);
	b67_actab_peek(wl, gain, 0x070, 16, 8);
	b67_actab_peek(wl, bits, 0x060, 16, 8);
	b67_actab_peek(wl, bits, 0x070, 16, 8);
}

/* The RX gain tables. A switch then reads the TSF, as an init earlier. */
static void b67_phy_ac_gain_tables(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	unsigned int core;
	u16 saved;

	b67_phy_ac_tbl_lock(wl);
	saved = b67_phy_read(wl, B67_PHY_AC_UNK_16C);
	b67_phy_set(wl, B67_PHY_AC_UNK_16C, 0x0040);
	b67_phy_ac_gainlimits(wl, false);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_gaintbl_core(wl, t, core);
	b67_phy_write(wl, B67_PHY_AC_UNK_16C, saved);
	b67_phy_ac_tbl_unlock(wl);
	if (t->sw) {
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);
	}
}

/*
 * Inference: the AGC's two settings, which an up and a switch load one after
 * the other, with the RX gain tables and each core's clip thresholds of
 * each (the AX-PHY's b67_phy_ax_06dc_setup() is alike)
 */
struct b67_phy_ac_agc {
	u16 r0730;
	const u16 *gain_010, *bits_010, *gain_020, *bits_020;
	const u16 *core_gain_020, *core_bits_020;
	u16 r06dc, r06dd;
	u16 rfseq_f9, rfseq_f6;
	u16 r06de, r06df, r06e0, r06e4, r06e2;
	/* Of 2.4 GHz, at 20 and 40 MHz: radio 0x0c3, in place of 5 GHz's 0x0b6 */
	u16 radio_0c3[2];
	/* 0x06e2 and 0x06e4 from the board's rx gains, see b67_phy_ac_agc_clip() */
	bool clip_board;
};

static const struct b67_phy_ac_agc b67_phy_ac_agcs[2][2] = {
	{
	{
		.r0730 = 0x0008,
		.gain_010 = b67_actab_44_010_2, .bits_010 = b67_actab_45_010_2,
		.gain_020 = b67_actab_44_020_2, .bits_020 = b67_actab_45_020_2,
		.core_gain_020 = b67_actab_44_020_2,
		.core_bits_020 = b67_actab_45_020_2,
		.r06dc = 0x0398, .r06dd = 0x3204,
		.rfseq_f9 = 0x41cc, .rfseq_f6 = 0x0063,
		.r06de = 0x0386, .r06df = 0x0204, .r06e0 = 0x0382,
		.r06e4 = 0x0384, .r06e2 = 0x0384,
	}, {
		.r0730 = 0x0010,
		.gain_010 = b67_actab_44_010, .bits_010 = b67_actab_45_010,
		.gain_020 = b67_actab_44_020, .bits_020 = b67_actab_45_020,
		.core_gain_020 = b67_actab_44_020_3,
		.core_bits_020 = b67_actab_45_020_3,
		.r06dc = 0x03a8, .r06dd = 0x1204,
		.rfseq_f9 = 0x41d4, .rfseq_f6 = 0x0061,
		.r06de = 0x00a8, .r06df = 0x0204, .r06e0 = 0x00a4,
		.r06e4 = 0x0028, .r06e2 = 0x0028, .clip_board = true,
	},
	}, {
	{
		.r0730 = 0x0008,
		.gain_010 = b67_actab2g_44_010_2, .bits_010 = b67_actab_45_010_2,
		.gain_020 = b67_actab_44_020_2, .bits_020 = b67_actab_45_020_2,
		.core_gain_020 = b67_actab_44_020_2,
		.core_bits_020 = b67_actab_45_020_2,
		.r06dc = 0x0398, .r06dd = 0x4204,
		.rfseq_f9 = 0x41cc, .rfseq_f6 = 0x0064,
		.r06de = 0x0386, .r06df = 0x1204, .r06e0 = 0x0382,
		.r06e4 = 0x0386, .r06e2 = 0x0386,
		.radio_0c3 = { 0x0000, 0x0002 },
	}, {
		.r0730 = 0x0010,
		.gain_010 = b67_actab2g_44_010, .bits_010 = b67_actab_45_010,
		.gain_020 = b67_actab_44_020, .bits_020 = b67_actab_45_020,
		.core_gain_020 = b67_actab_44_020_3,
		.core_bits_020 = b67_actab_45_020_3,
		.r06dc = 0x03a8, .r06dd = 0x2204,
		.rfseq_f9 = 0x41d4, .rfseq_f6 = 0x0062,
		.r06de = 0x0128, .r06df = 0x0204, .r06e0 = 0x00a4,
		.r06e4 = 0x00a8, .r06e2 = 0x00a8,
		.radio_0c3 = { 0x0006, 0x0000 },
		.clip_board = true,
	},
	},
};

/* The AGC's two settings of the band */
static const struct b67_phy_ac_agc *b67_phy_ac_agc_settings(struct b67_wl *wl)
{
	return b67_phy_ac_agcs[wl->ac.band_2g];
}

/* The RF sequencer's words of each core: core 3's are elsewhere */
static const u16 b67_phy_ac_rfseq_f9[B67_PHY_AC_CORES] = {
	0x0f9, 0x0fa, 0x0fb, 0x509,
};

static const u16 b67_phy_ac_rfseq_f6[B67_PHY_AC_CORES] = {
	0x0f6, 0x0f7, 0x0f8, 0x506,
};

/* A table write under its own lock */
static void b67_phy_ac_agc_tab(struct b67_wl *wl, u16 id, u16 offset,
			       size_t len, const u16 *cells)
{
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_bulk_locked(wl, id, offset, 16, len, cells);
	b67_phy_ac_tbl_unlock(wl);
}

/* Table 0x5e of every core, twice, each write under its own lock */
static void b67_phy_ac_agc_tab5e(struct b67_wl *wl)
{
	unsigned int core, pass;
	u16 id;

	for (pass = 0; pass < 2; pass++) {
		for (core = 0; core < B67_PHY_AC_CORES; core++) {
			id = 0x5e + core * B67_ACTAB_CORE_STRIDE;
			b67_phy_ac_agc_tab(wl, id, 0x010, 7, b67_actab_5e_010);
			b67_phy_ac_agc_tab(wl, id, 0x050, 7, b67_actab_5e_010);
			b67_phy_ac_agc_tab(wl, id, 0x020, 13, b67_actab_5e_020);
			b67_phy_ac_agc_tab(wl, id, 0x060, 13, b67_actab_5e_020);
		}
	}
}

/* Every core's RX gains of a setting */
static void b67_phy_ac_agc_gains(struct b67_wl *wl,
				 const struct b67_phy_ac_agc *p)
{
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	unsigned int core;
	u16 co, id;

	b67_phy_ac_mac_check(wl);
	b67_phy_ac_agc_tab5e(wl);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		co = core * B67_PHY_AC_CORE_STRIDE;
		b67_actab_write_cells(wl, 0x15, rg->tab15 + core * 0x18, 16, 6,
				      rg->tab15_cells);
		b67_phy_rmw(wl, 0x0730 + co, 0x0018, p->r0730);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x008, 16, 6,
				     rg->gain_008);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x008, 16, 6,
				     b67_actab_45_008);
	}
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_ac_tab15_load(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x010, 16, 7,
				     p->gain_010);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x010, 16, 7,
				     p->bits_010);
	}
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		id = 0x5e + core * B67_ACTAB_CORE_STRIDE;
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN(core), 0x020, 16, 13,
				     p->gain_020);
		b67_actab_write_bulk(wl, B67_ACTAB_GAINBITS(core), 0x020, 16, 13,
				     p->bits_020);
		b67_actab_write_bulk(wl, id, 0x020, 16, 13, b67_actab_5e_020);
		b67_actab_write_bulk(wl, id, 0x060, 16, 13, b67_actab_5e_020);
	}
	b67_phy_ac_tbl_unlock(wl);
}

/* A core's RX gains of a setting, each write under its own lock */
static void b67_phy_ac_agc_core_gains(struct b67_wl *wl,
				      const struct b67_phy_ac_agc *p,
				      unsigned int core)
{
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	u16 gain = B67_ACTAB_GAIN(core), bits = B67_ACTAB_GAINBITS(core);

	b67_phy_ac_agc_tab(wl, bits, 0x008, 6, b67_actab_45_008);
	b67_phy_ac_agc_tab(wl, gain, 0x008, 6, rg->gain_008);
	b67_phy_ac_agc_tab(wl, bits, 0x010, 7, p->bits_010);
	b67_phy_ac_agc_tab(wl, gain, 0x010, 7, p->gain_010);
	b67_phy_ac_agc_tab(wl, bits, 0x020, 13, p->core_bits_020);
	b67_phy_ac_agc_tab(wl, gain, 0x020, 13, p->core_gain_020);
}

/*
 * A core's gains and clip thresholds of a setting, with its bandwidth's bit
 * 2 of 0x06ee and the radio's 0x0b6. The second time a setting is loaded its
 * read-modify-writes change nothing.
 */
/*
 * A core's 0x06e2 and 0x06e4 of the second AGC setting, from the core's rx
 * gains: bits 3:1 A and bits 9:7 B, with X = 2 * (trisoa - elnagain) + 7.
 * A is the largest of 2, 3, 4 whose step g(A) is not above X, and B is
 * (X - g(A)) / 3. g(A) is 0, 7, 11 on 5 GHz and 0, 6, 12 on 2.4 GHz. Fitted
 * to the firmware's values (router-batch1 C): 5 GHz trisoa 0-15 and
 * elnagain 0-7, 2.4 GHz trisoa 0-15 with elnagain 3. Without SROM rev 11+
 * data, the old fixed value.
 */
static u16 b67_phy_ac_agc_clip(struct b67_wl *wl,
			       const struct b67_phy_ac_tune *t,
			       unsigned int core, u16 fixed)
{
	static const u8 steps_5g[3] = { 0, 7, 11 };
	static const u8 steps_2g[3] = { 0, 6, 12 };
	const u8 *g = t->is_2g ? steps_2g : steps_5g;
	const struct ssbn_sprom_rxgains *rx;
	unsigned int a;
	int x;

	if (wl->core->bus->sprom.revision < 11)
		return fixed;
	rx = b67_phy_ac_board_rxgains(wl, t, core);
	/* The traces have X from 1 to 31; the clamp keeps A and B in range */
	x = clamp(2 * (rx->triso[core] - rx->elnagain[core]) + 7, 0, 31);
	if (x >= g[2])
		a = 4;
	else if (x >= g[1])
		a = 3;
	else
		a = 2;
	return 0x0020 | (x - g[a - 2]) / 3 << 7 | a << 1;
}

/*
 * A core's 0x06e2 and 0x06e4 of the first AGC setting, from the core's rx
 * gains: by k = trisoa - elnagain + 3. A table, no rule found. It fits the
 * firmware's values in 495 windows of 93 runs on the RT-AC86U (router-batch1
 * B and C: k 0-15 with elnagain 3, k 2-9 with elnagain 0-7 at trisoa 6 on
 * 5 GHz). 40 and 80 MHz have the same values; the 2.4 GHz 40 MHz up (0x1803)
 * has those of 20 MHz. Without SROM rev 11+ data, the old fixed value.
 */
static u16 b67_phy_ac_agc_clip1(struct b67_wl *wl,
				const struct b67_phy_ac_tune *t,
				unsigned int core, u16 fixed)
{
	static const u16 clip_2g[16] = {
		0x0380, 0x0382, 0x0382, 0x0382, 0x0384, 0x0384, 0x0384, 0x0386,
		0x0386, 0x0386, 0x0388, 0x0388, 0x0388, 0x0398, 0x0398, 0x0398,
	};
	static const u16 clip_5g[16] = {
		0x0380, 0x0382, 0x0382, 0x0382, 0x0384, 0x0384, 0x0384, 0x0394,
		0x0386, 0x0386, 0x0388, 0x0388, 0x0388, 0x0398, 0x0398, 0x0398,
	};
	static const u16 clip_5g_wide[16] = {
		0x0204, 0x0284, 0x0284, 0x0206, 0x0206, 0x0208, 0x0208, 0x0288,
		0x0218, 0x0218, 0x0298, 0x0318, 0x0318, 0x0398, 0x0398, 0x0398,
	};
	const struct ssbn_sprom_rxgains *rx;
	int k;

	if (wl->core->bus->sprom.revision < 11)
		return fixed;
	rx = b67_phy_ac_board_rxgains(wl, t, core);
	/* Not traced outside 0-15 */
	k = clamp(rx->triso[core] - rx->elnagain[core] + 3, 0, 15);
	if (t->is_2g)
		return clip_2g[k];
	return t->mhz == 20 ? clip_5g[k] : clip_5g_wide[k];
}

static void b67_phy_ac_agc_core(struct b67_wl *wl,
				const struct b67_phy_ac_tune *t,
				const struct b67_phy_ac_agc *p,
				unsigned int core, u16 r06ee, u16 radio_0b6)
{
	u16 co = core * B67_PHY_AC_CORE_STRIDE;
	u16 r06e4 = p->clip_board ? b67_phy_ac_agc_clip(wl, t, core, p->r06e4) :
				    b67_phy_ac_agc_clip1(wl, t, core, p->r06e4);
	u16 r06e2 = p->clip_board ? b67_phy_ac_agc_clip(wl, t, core, p->r06e2) :
				    b67_phy_ac_agc_clip1(wl, t, core, p->r06e2);
	const u16 regs[][2] = {
		{ 0x06de + co, p->r06de }, { 0x06df + co, p->r06df },
		{ 0x06e0 + co, p->r06e0 }, { 0x06e1 + co, 0x0204 },
		{ 0x06e4 + co, r06e4 }, { 0x06e5 + co, 0x0208 },
		{ 0x06e2 + co, r06e2 }, { 0x06e3 + co, 0x0208 },
	};
	unsigned int i;

	b67_phy_ac_agc_core_gains(wl, p, core);
	b67_phy_write(wl, 0x06dc + co, p->r06dc);
	b67_phy_write(wl, 0x06dd + co, p->r06dd);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, B67_ACTAB_RFSEQ, b67_phy_ac_rfseq_f9[core],
			       16, p->rfseq_f9);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_peek_locked(wl, 0x15, b67_phy_ac_rxgain(wl)->tab15 + 4 +
			      core * 0x18, 16, 1);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, B67_ACTAB_RFSEQ, b67_phy_ac_rfseq_f6[core],
			       16, p->rfseq_f6);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_write_list(wl, 0, regs, ARRAY_SIZE(regs));
	for (i = 0; i < 5; i++)
		b67_phy_read(wl, 0x06dc + co);
	b67_phy_rmw(wl, 0x06ee + co, 0x0003, 0x0002);
	b67_phy_set(wl, 0x06ee + co, 0x0010);
	b67_radio_set(wl, 0x0db + core * B67_RADIO_20693_CORE_STRIDE, 0x0200);
	b67_phy_read(wl, 0x06dc + co);
	b67_phy_rmw(wl, 0x06ee + co, 0x0004, r06ee);
	if (wl->ac.band_2g)
		b67_radio_rmw(wl, 0x0c3 + core * B67_RADIO_20693_CORE_STRIDE,
			      0x0006, p->radio_0c3[t->mhz == 40]);
	else
		b67_radio_rmw(wl, 0x0b6 + core * B67_RADIO_20693_CORE_STRIDE,
			      0x0030, radio_0b6);
}

/*
 * A setting loaded twice into every core, then 0x0321 to 0x125a, those of
 * the bandwidth's
 */
static void b67_phy_ac_agc_setting(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t,
				   const struct b67_phy_ac_agc *p,
				   u16 r06ee, u16 radio_0b6)
{
	const struct b67_phy_ac_bw *bw = t->bw;
	unsigned int core, pass, i;

	for (pass = 0; pass < 2; pass++) {
		b67_phy_rewrite(wl, 0x01aa);
		b67_phy_read(wl, 0x06e8);
		for (core = 0; core < B67_PHY_AC_CORES; core++)
			b67_phy_ac_agc_core(wl, t, p, core, r06ee, radio_0b6);
		b67_phy_read(wl, 0x06dc);
		b67_phy_read(wl, 0x06dd);
	}
	b67_phy_ac_mac_check(wl);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_crs_regs); i++)
		b67_phy_rmw(wl, b67_phy_ac_crs_regs[i], 0x1600, 0x0000);
	if (t->is_2g) {
		b67_phy_rewrite(wl, 0x0299);
		b67_phy_write(wl, 0x03c1, 0x0010);
	}
	b67_phy_rmw(wl, 0x1140, 0x0002, 0x0002);
	b67_phy_rmw(wl, 0x1140, 0x0001, 0x0001);
	b67_phy_rmw(wl, 0x1156, 0x00c0, 0x0080);
	b67_phy_rmw(wl, 0x1141, 0x028c, bw->phy_1141_2);
	b67_phy_rmw(wl, 0x1142, 0x0ff3, bw->phy_1142_2);
	b67_phy_rmw(wl, 0x1143, 0x0028, bw->phy_1143_2);
	b67_phy_rmw(wl, 0x1144, 0x007f, bw->phy_1144_3);
	b67_phy_rmw(wl, 0x1144, 0x3f00, bw->phy_1144_4);
	b67_phy_rmw(wl, 0x1145, 0x000f, bw->phy_1145_3);
	b67_phy_rmw(wl, 0x1145, 0x3f00, bw->phy_1145_4);
	b67_phy_rmw(wl, 0x1146, 0x007f, bw->phy_1144_3);
	b67_phy_rmw(wl, 0x1146, 0x3f00, bw->phy_1144_4);
	b67_phy_rmw(wl, 0x1147, 0x000f, bw->phy_1145_3);
	b67_phy_rmw(wl, 0x1147, 0x3f00, bw->phy_1145_4);
	b67_phy_rewrite(wl, 0x1159);
	b67_phy_rmw(wl, 0x1153, 0x001a, 0x001a);
	b67_phy_rmw(wl, 0x125a, 0x0019, 0x0011);
	b67_phy_write(wl, 0x1244, 0x3344);
	b67_phy_write(wl, 0x1245, 0x262a);
}

/*
 * 0x1246 and 0x1247, after b67_phy_ac_agc_setting(); then at 160 MHz bits 1:0
 * of 0x1140 off, which are on at the other widths. Their meaning is not known.
 */
static void b67_phy_ac_1246_write(struct b67_wl *wl,
				  const struct b67_phy_ac_tune *t)
{
	b67_phy_write(wl, 0x1246, 0x3344);
	b67_phy_write(wl, 0x1247, 0x262a);
	if (t->rc2) {
		b67_phy_clear(wl, 0x1140, 0x0002);
		b67_phy_clear(wl, 0x1140, 0x0001);
	}
}

/*
 * Each core's AGC registers copied to its bank at 0x1720 (the AX-PHY's
 * b67_phy_ax_1720_copy()), between the two settings, and its RX gain tables
 * read, then written to their bank from table 0x144 of core 0 on: as the
 * capture has them, not as they were read
 */
static void b67_phy_ac_agc_copy(struct b67_wl *wl,
				const struct b67_phy_ac_tune *t)
{
	static const u16 list1[] = {
		0x02d1, 0x02d1, 0x02d1, 0x02d1, 0x02d2, 0x02d2, 0x02d2, 0x02d2,
	};
	static const u16 regs[] = {
		0x06ed, 0x06ef, 0x06ee, 0x06dc, 0x06dd, 0x06de, 0x06df, 0x06e0,
		0x06e1, 0x06e2, 0x06e3, 0x06e4, 0x06e5, 0x079b, 0x06fe, 0x06e8,
		0x06d0, 0x06d1, 0x06d3, 0x06d7, 0x06ea, 0x06f2, 0x06f0, 0x06e6,
	};
	const struct b67_phy_ac_rxgain *rg = b67_phy_ac_rxgain(wl);
	unsigned int i, core;
	u16 co, id;

	b67_phy_ac_1246_write(wl, t);
	b67_phy_rewrite_list(wl, 0, list1, ARRAY_SIZE(list1));
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_ac_mac_check(wl);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
	for_each_core(co)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			b67_phy_write(wl, 0x1720 + i + co,
				      b67_phy_read(wl, regs[i] + co));
	/* Table 0x39 by 8 cells, after reads of table 0x15 at each */
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_tab39); i++) {
		b67_actab_peek(wl, 0x15, 8 * i, 16, 7);
		b67_actab_write_bulk(wl, 0x39, 8 * i, 16, 7, rg->tab39[i]);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_peek(wl, B67_ACTAB_GAIN(core), 0x000, 16, 119);
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN_BANK(core), 0x000, 16,
				     119, rg->bank_gains[core]);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		b67_actab_peek(wl, B67_ACTAB_GAINBITS(core), 0x000, 16, 119);
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN_BANK(core) + 1, 0x000, 16,
				     119, b67_actab_146_000);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		id = core * B67_ACTAB_CORE_STRIDE;
		b67_actab_peek(wl, 0x5e + id, 0x000, 16, 105);
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN_BANK(core) - 1, 0x000, 16,
				     105, b67_actab_144_000);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		id = core * B67_ACTAB_CORE_STRIDE;
		b67_actab_peek(wl, 0x46 + id, 0x000, 32, 22);
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN_BANK(core) + 2, 0x000, 32,
				     22, rg->bank_147[core]);
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		id = core * B67_ACTAB_CORE_STRIDE;
		b67_actab_peek(wl, 0x7f + id, 0x000, 32, 9);
		b67_actab_write_bulk(wl, B67_ACTAB_GAIN_BANK(core) + 3, 0x000, 32,
				     9, b67_actab_148_000);
	}
	b67_phy_ac_tbl_unlock(wl);
}

static void b67_phy_ac_agc_end(struct b67_wl *wl,
			       const struct b67_phy_ac_tune *t)
{
	static const u16 list1[] = {
		0x02d1, 0x02d1, 0x02d1, 0x02d1, 0x02d2, 0x02d2, 0x02d2, 0x02d2,
	};
	static const u16 list2[] = {
		0x03c, 0x8ae, 0x8ae, 0x23c, 0x8ae, 0x8ae, 0x43c, 0x8ae, 0x8ae,
		0x63c, 0x8ae, 0x8ae, 0x803,
	};

	b67_phy_ac_1246_write(wl, t);
	b67_phy_rewrite_list(wl, 0, list1, ARRAY_SIZE(list1));
	b67_phy_read(wl, B67_PHY_AC_TBL_GATE);
	b67_phy_ac_mac_check(wl);
	b67_phy_set(wl, B67_PHY_AC_TBL_GATE, B67_PHY_AC_TBL_GATE_LOCK);
	b67_phy_ac_tbl_unlock(wl);
	b67_radio_read(wl, 0x94e);
	if (t->rc2)
		b67_radio_read(wl, 0x94e + B67_RADIO_20693_CORE_STRIDE);
	b67_radio_rewrite(wl, 0x96a);
	if (t->rc2)
		b67_radio_rewrite(wl, 0x96a + B67_RADIO_20693_CORE_STRIDE);
	b67_radio_rewrite_list(wl, 0, list2, ARRAY_SIZE(list2));
}

/*
 * The AGC's first setting, kept in each core's bank, then the second; an up
 * and a switch alike
 */
static void b67_phy_ac_agc(struct b67_wl *wl, const struct b67_phy_ac_tune *t)
{
	const struct b67_phy_ac_agc *p = b67_phy_ac_agc_settings(wl);

	b67_phy_ac_agc_gains(wl, &p[0]);
	b67_phy_ac_agc_setting(wl, t, &p[0],
			       t->is_2g ? 0x0004 /*G*/ : t->bw->phy_06ee,
			       t->rbw->radio_0b6);
	b67_phy_ac_agc_copy(wl, t);
	b67_phy_ac_agc_gains(wl, &p[1]);
	b67_phy_ac_agc_setting(wl, t, &p[1],
			       t->is_2g && t->mhz == 40 ? 0x0004 : 0,
			       t->rbw->radio_0b6_2);
	b67_phy_ac_agc_end(wl, t);
}

/*
 * Inference: the TX gains, each core's radio TX path and the RF sequencer's
 * gain words (the AX-PHY's b67_phy_ax_txgain() writes the same words of
 * table 0x07). A switch's are those of table 0x70's nominal entry of the
 * subband programmed before; an init's are its own, after a read of its
 * subband's entry: so in every capture. At 80 MHz 0x00c4 to 0x00cb too:
 * the first up at 80 MHz after 40 MHz writes others.
 */
static void b67_phy_ac_txgain(struct b67_wl *wl,
			      const struct b67_phy_ac_tune *t)
{
	static const u16 regs_80[][2] = {
		{ 0x00c4, 0x0f93 }, { 0x00c5, 0x036e }, { 0x00c7, 0x0df7 },
		{ 0x00c8, 0x0257 }, { 0x00ca, 0x0be2 }, { 0x00cb, 0x016c },
	};
	/* An init's, at either subband: entry 0x30's of table 0x70 */
	static const struct b67_phy_ac_gain init_gain = {
		.rf = { 0xff07, 0x400f, 0x0000 },
		.bbmult = 0x002f,
	};
	unsigned int core;
	u16 index;
	u16 co;

	const struct b67_ac_bw_2g *g = t->bw2g;

	for_each_core(co) {
		if (g) {
			b67_radio_rmw(wl, 0x034 + co, 0x1bff, g->radio_034);
			b67_radio_rmw(wl, 0x038 + co, 0x0bff, g->radio_038);
			b67_radio_rmw(wl, 0x035 + co, 0x1fff, g->radio_035);
			b67_radio_rmw(wl, 0x036 + co, 0x0dff, g->radio_036);
			b67_radio_rmw(wl, 0x037 + co, 0x00ff, g->radio_037);
			b67_radio_rmw(wl, 0x039 + co, 0x00f0, g->radio_039);
			continue;
		}
		b67_radio_rmw(wl, 0x034 + co, 0x197c, 0x091c);
		b67_radio_rmw(wl, 0x038 + co, 0x0118, 0x0118);
		b67_radio_rmw(wl, 0x035 + co, 0x1d33, 0x1002);
		b67_radio_rmw(wl, 0x036 + co, 0x0dcf, 0x04cf);
		b67_radio_rmw(wl, 0x037 + co, 0x0058, 0x0018);
		b67_radio_rmw(wl, 0x039 + co, 0x00e0, 0x0060);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0190, g ? g->shm_0190 : 0x0099);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0192, g ? g->shm_0192 : 0x0066);
	if (t->mhz == 80 && !t->rc2)
		b67_phy_write_list(wl, 0, regs_80, ARRAY_SIZE(regs_80));
	for_each_core(co) {
		b67_radio_rewrite(wl, 0x031 + co);
		b67_radio_rmw(wl, 0x03e + co, 0x0008, 0x0008);
		b67_radio_rmw(wl, 0x031 + co, 0x0018, 0x0018);
		b67_radio_rmw(wl, 0x03e + co, 0x0002, 0x0002);
	}
	b67_phy_rewrite(wl, 0x040a);
	index = b67_phy_ac_txgain_nominal(t->sw ? wl->ac.chanspec :
						  t->chanspec);
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(b67_phy_ac_rxchain(wl) & BIT(core)))
			continue;
		b67_phy_ac_tbl_lock(wl);
		/* 2.4 GHz's init takes the entry's own gain */
		if (t->sw || t->is_2g)
			b67_phy_ac_txgain_load(wl, core, index);
		else
			b67_phy_ac_txgain_set(wl, core, index, &init_gain);
		b67_phy_ac_tbl_unlock(wl);
		b67_phy_ac_tbl_lock(wl);
		b67_phy_ac_tbl_unlock(wl);
	}
	wl->ac.txgain_index = index;
	b67_phy_read(wl, B67_PHY_AC_TPC);
}

static void b67_phy_ac_tpc_est_read(struct b67_wl *wl,
				    struct b67_phy_ac_tune *t)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++)
		t->tpc_est[core] = b67_phy_ac_tpc_est(wl, core *
						      B67_PHY_AC_CORE_STRIDE);
}

static void b67_phy_ac_tpc_start_write(struct b67_wl *wl,
				       const struct b67_phy_ac_tune *t)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_rmw(wl, B67_PHY_AC_TPC_START +
			    core * B67_PHY_AC_CORE_STRIDE,
			    B67_PHY_AC_TPC_START_SET |
			    B67_PHY_AC_TPC_START_INDEX,
			    b67_phy_ac_tpc_start(t, core));
}

/*
 * A TX pulse with the TSSI path of the core at @co, which sets its bit 2 of
 * 0x0727 or reads it back
 */
static void b67_phy_ac_tssi_pulse(struct b67_wl *wl, u16 co, bool set)
{
	b67_phy_rewrite(wl, 0x0072);
	b67_phy_rmw(wl, 0x01a5, 0x0004, 0x0004);
	b67_phy_rewrite(wl, 0x0168);
	b67_phy_rmw(wl, 0x01a5, 0x0004, 0x0000);
	if (set)
		b67_phy_rmw(wl, 0x0727 + co, 0x0004, 0x0004);
	else
		b67_phy_rewrite(wl, 0x0727 + co);
	b67_phy_rewrite(wl, 0x073c + co);
}

/*
 * The hardware TX power loop off, each core's TSSI path in the radio and a
 * TX pulse of each core (the AX-PHY's __b67_phy_ax_tx_pulse()), the loop on
 * again. A switch keeps each core's estimate and restarts its loop there.
 */
static void b67_phy_ac_tssi_setup(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	u8 rxchain = b67_phy_ac_rxchain(wl);
	u16 co;

	if (t->sw)
		b67_phy_ac_tpc_est_read(wl, t);
	b67_phy_clear(wl, B67_PHY_AC_TPC, B67_PHY_AC_TPC_ON);
	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co) {
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_rmw(wl, 0x0678 + co, 0x0004, 0x0004);
	}
	b67_phy_write(wl, 0x4641, 0x7f80);
	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_ac_tssi_pulse(wl, co, true);
	b67_radio_rmw(wl, 0x06f, 0x0001, 0x0001);
	b67_radio_rewrite(wl, 0x06d);
	b67_radio_rewrite(wl, 0x06e);
	b67_radio_rewrite(wl, 0x06d);
	b67_radio_rewrite(wl, 0x06e);
	for_each_core(co) {
		if (!(rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE)))
			continue;
		b67_radio_rmw(wl, 0x08c + co, 0x0020, t->is_2g ? 0 : 0x0020);
		b67_radio_rewrite(wl, 0x08c + co);
		b67_radio_rmw(wl, 0x08c + co, 0x0002, 0x0002);
		b67_radio_rewrite(wl, 0x0d8 + co);
		b67_radio_rewrite(wl, 0x0d4 + co);
		b67_radio_rmw(wl, 0x06a + co, 0x0002, 0x0002);
		b67_radio_rmw(wl, 0x068 + co, 0x0001, 0x0001);
		b67_radio_rmw(wl, 0x06a + co, 0x0008, 0x0008);
		b67_radio_rmw(wl, 0x068 + co, 0x0004, 0x0004);
	}
	b67_phy_rmw(wl, B67_PHY_AC_TPC, 0xe000, 0xe000);
	if (t->sw)
		b67_phy_ac_tpc_start_write(wl, t);
	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_clear(wl, 0x0678 + co, 0x0004);
}

/*
 * What an up sets once after the TSSI: 0x0402, 0x06ba, 0x1081 to 0x108c,
 * those of the bandwidth's
 */
static void b67_phy_ac_1081_init(struct b67_wl *wl,
				 const struct b67_phy_ac_tune *t)
{
	const struct b67_phy_ac_bw *bw = t->bw;
	u16 co;

	b67_phy_rmw(wl, B67_PHY_AC_RFSEQ_TRIGGER, 0x8000, 0x8000);
	b67_phy_rmw(wl, 0x0001, 0x0080, 0x0000);
	b67_phy_rmw(wl, 0x0001, 0x001a, 0x000a);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_TRIGGER);
	for_each_core(co) {
		b67_radio_rewrite(wl, 0x0df + co);
		b67_radio_rewrite(wl, 0x0df + co);
		b67_radio_rmw(wl, 0x0df + co, 0x8000, 0x0000);
		b67_radio_rewrite(wl, 0x0df + co);
		b67_radio_rmw(wl, 0x0d7 + co, 0x0080, 0x0080);
		if (t->is_2g)
			b67_radio_rmw(wl, 0x0d7 + co, 0x0018, 0x0018);
		else
			b67_radio_rmw(wl, 0x0d7 + co, 0x0008, 0x0008);
	}
	b67_phy_rmw(wl, 0x06ba, 0x000c, 0x0008);
	b67_phy_rmw(wl, 0x06ba, 0x0001, 0x0001);
	b67_phy_rewrite(wl, 0x06ba);
	b67_phy_rewrite(wl, 0x06ba);
	b67_phy_rmw(wl, 0x08ba, 0x0001, 0x0001);
	b67_phy_rewrite(wl, 0x08ba);
	b67_phy_rmw(wl, 0x08ba, 0x000c, 0x0008);
	b67_phy_rmw(wl, 0x0aba, 0x0001, 0x0001);
	b67_phy_rewrite(wl, 0x0aba);
	b67_phy_rmw(wl, 0x0aba, 0x000c, 0x0008);
	b67_phy_rmw(wl, 0x0cba, 0x0001, 0x0001);
	b67_phy_rewrite(wl, 0x0cba);
	b67_phy_rmw(wl, 0x0cba, 0x000c, 0x0008);
	b67_phy_rmw(wl, 0x1081, 0x000d, 0x000d);
	b67_phy_rmw(wl, 0x1082, 0x0007, bw->phy_1082);
	b67_phy_rmw(wl, 0x1083, 0x0003, bw->phy_1083);
	b67_phy_rmw(wl, 0x1084, 0x000f, bw->phy_1084);
	b67_phy_rmw(wl, 0x1085, 0x000f, bw->phy_1085);
	b67_phy_rmw(wl, 0x1086, 0x0007, bw->phy_1083);
	b67_phy_rmw(wl, 0x1087, 0x00fe, 0x0000);
	b67_phy_rmw(wl, 0x1088, 0x00ff, bw->phy_1088);
	b67_phy_rmw(wl, 0x1089, 0x00ff, bw->phy_1088);
	b67_phy_rmw(wl, 0x108a, 0x00ff, bw->phy_1088);
	b67_phy_rmw(wl, 0x108b, 0x00ff, bw->phy_1088);
	b67_phy_rmw(wl, 0x108c, 0x007c, bw->phy_108c);
}

/* Every core's RX gains again, as the AGC's second setting has them */
static void b67_phy_ac_gain_reload(struct b67_wl *wl)
{
	static const u16 list1[] = {
		0x1140, 0x1140, 0x1156, 0x1141, 0x1142, 0x1143, 0x1144, 0x1144,
		0x1145, 0x1145, 0x1146, 0x1146, 0x1147, 0x1147, 0x1159, 0x1153,
		0x125a,
	};
	unsigned int core;

	b67_phy_ac_reset_cca(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_agc_core_gains(wl, &b67_phy_ac_agc_settings(wl)[1],
					  core);
	b67_phy_rewrite_list(wl, 0, list1, ARRAY_SIZE(list1));
	b67_phy_write(wl, 0x1244, 0x3344);
	b67_phy_write(wl, 0x1245, 0x262a);
	b67_phy_write(wl, 0x1246, 0x3344);
	b67_phy_write(wl, 0x1247, 0x262a);
}

static void b67_phy_ac_02a0_init(struct b67_wl *wl)
{
	static const u16 list1[] = {
		0x02d8, 0x02d8, 0x02d7, 0x02d7, 0x02d7, 0x02d7, 0x02d6, 0x02d6,
		0x02d6, 0x02d6,
	};

	b67_phy_rewrite_list(wl, 0, list1, ARRAY_SIZE(list1));
	b67_phy_write(wl, 0x02a0, 0x037f);
	b67_phy_write(wl, 0x02a1, 0x5ec0);
}

/* A cell of table 0x0d under its own lock */
static void b67_phy_ac_tab0d_write(struct b67_wl *wl, u16 off, u32 val)
{
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x0d, off, 32, val);
	b67_phy_ac_tbl_unlock(wl);
}

/*
 * Each core's 0x0660 and table 0x0d, of which the meaning is not known: 0x001
 * to 0x003 cleared with 0x041 to 0x043, 0x004 to 0x021, then 0x044 to 0x05f,
 * ten of which are the bandwidth's, and six cells more
 */
static void b67_phy_ac_tab0d_setup(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t)
{
	static const u16 list1[][2] = {
		{ 0x0081, 0x0006 }, { 0x0082, 0x012b }, { 0x0083, 0x0256 },
		{ 0x0084, 0x012b }, { 0x0085, 0x01c2 }, { 0x0086, 0x005c },
		{ 0x0087, 0x01a8 }, { 0x0088, 0x034f }, { 0x0089, 0x01a8 },
		{ 0x008a, 0x018d }, { 0x008b, 0x0029 }, { 0x008c, 0x0006 },
		{ 0x008d, 0x0042 }, { 0x008e, 0x0083 }, { 0x008f, 0x0042 },
		{ 0x0090, 0x0134 }, { 0x0091, 0x006f }, { 0x0092, 0x004a },
		{ 0x0093, 0x0095 }, { 0x0094, 0x004a }, { 0x0095, 0x0132 },
		{ 0x0096, 0x0058 }, { 0x0097, 0x0006 }, { 0x0098, 0x0011 },
		{ 0x0099, 0x0023 }, { 0x009a, 0x0011 }, { 0x009b, 0x0112 },
		{ 0x009c, 0x0077 }, { 0x009d, 0x0014 }, { 0x009e, 0x0028 },
		{ 0x009f, 0x0014 }, { 0x00a0, 0x0118 }, { 0x00a1, 0x006a },
	};
	/* 0x044 on; 0: the bandwidth's */
	static const u32 cells_044[] = {
		0, 0, 0, 0, 0x89844c, 0x89844c, 0x89844c, 0x89844c,
		0, 0, 0, 0x89844c, 0x89844c, 0x89844c, 0x89844c, 0x89844c,
		0, 0, 0, 0x89844c, 0x89844c, 0x89844c, 0x89844c, 0x89844c,
		0x9604b0, 0x9604b0, 0x9604b0, 0x9604b0,
	};
	unsigned int i;
	u16 co, off;

	b67_phy_rmw(wl, 0x0080, 0x0008, 0x0008);
	b67_phy_rewrite(wl, 0x0080);
	b67_phy_rewrite(wl, 0x0080);
	b67_phy_rmw(wl, 0x0080, 0x0001, 0x0000);
	for_each_core(co)
		b67_phy_rmw(wl, 0x0660 + co, 0x0080, 0x0080);
	b67_phy_write_list(wl, 0, list1, ARRAY_SIZE(list1));
	for (off = 0x001; off <= 0x003; off++) {
		b67_phy_ac_tab0d_write(wl, off, 0);
		b67_phy_ac_tab0d_write(wl, off + 0x040, 0);
	}
	for (off = 0x004; off <= 0x021; off++)
		b67_phy_ac_tab0d_write(wl, off, 0x80);
	for (i = 0; i < ARRAY_SIZE(cells_044); i++)
		b67_phy_ac_tab0d_write(wl, 0x044 + i,
				       cells_044[i] ?: t->bw->tab_0d_044);
	b67_phy_ac_tab0d_write(wl, 0x060, 0);
	b67_phy_ac_tab0d_write(wl, 0x020, 0x80);
	b67_phy_ac_tab0d_write(wl, 0x061, 0xc8064);
	b67_phy_ac_tab0d_write(wl, 0x021, 0x80);
	b67_phy_ac_tab0d_write(wl, 0x040, 0x12c096);
	b67_phy_ac_tab0d_write(wl, 0x000, 0x80);
}

/* A pulse of bit 5 of each core's 0x06ba */
void b67_phy_ac_06ba_pulse(struct b67_wl *wl)
{
	u16 co;

	for_each_core(co) {
		b67_phy_rewrite(wl, 0x06ba + co);
		b67_phy_set(wl, 0x06ba + co, 0x0020);
		b67_phy_clear(wl, 0x06ba + co, 0x0020);
		b67_phy_rewrite(wl, 0x06ba + co);
	}
}

/* The LPFs, the TX gains and the TSSI, and table 0x0d */
static void b67_phy_ac_tx_setup(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	if (t->width) {
		b67_phy_ac_reset_cca(wl);
		b67_radio_20693_lpf(wl, t->rbw, t->bw2g, t->mhz);
	}
	b67_phy_ac_txgain(wl, t);
	b67_phy_ac_tssi_setup(wl, t);
	if (t->width)
		b67_phy_ac_1081_init(wl, t);
	/* 2.4 GHz has the reset of the CCA without the gains' pass */
	if (t->is_2g)
		b67_phy_ac_reset_cca(wl);
	else
		b67_phy_ac_gain_reload(wl);
	if (t->width)
		b67_phy_ac_02a0_init(wl);
	if (!t->is_2g)
		b67_phy_ac_tab0d_setup(wl, t);
}

/* The carrier search, the clip detection and the CCA on again */
static void b67_phy_ac_rx_on(struct b67_wl *wl)
{
	b67_phy_ac_carrier_search(wl, true);
	b67_phy_ac_06ba_pulse(wl);
}

/*
 * 0x1040 to 0x1043 and each core's 0x07d0 bank, as the AX-PHY's
 * b67_phy_ax_07d0_setup(); the second time the modifies change nothing
 */
static void b67_phy_ac_07d0_setup(struct b67_wl *wl, bool again)
{
	static const u16 regs[][2] = {
		{ 0x07d0, 0xae00 }, { 0x07d1, 0x4d00 }, { 0x07d2, 0x001e },
		{ 0x07d3, 0x0010 }, { 0x07d6, 0x001a }, { 0x07d7, 0x001c },
		{ 0x07d8, 0x001e }, { 0x07d9, 0x000a }, { 0x173a, 0x2400 },
		{ 0x1738, 0xffff }, { 0x1739, 0xffff }, { 0x07d0, 0x5300 },
		{ 0x07d1, 0x3e00 }, { 0x07dc, 0x0019 },
	};
	u16 co;

	b67_phy_write(wl, 0x1040, 0xf041);
	for_each_core(co) {
		if (again)
			b67_phy_rewrite(wl, 0x06f8 + co);
		else
			b67_phy_rmw(wl, 0x06f8 + co, 0x03c0, 0x01c0);
	}
	b67_phy_write(wl, 0x0141, 0x0a00);
	b67_phy_write(wl, 0x1041, 0x2bbf);
	b67_phy_write(wl, 0x015e, 0x3840);
	b67_phy_write(wl, 0x1043, 0x0018);
	if (wl->ac.band_2g)
		for_each_core(co)
			b67_phy_write(wl, 0x06db + co, 0xb8b8);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_write_list(wl, B67_PHY_AC_ALL_CORES, regs, ARRAY_SIZE(regs));
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0188, 0x0019);
	b67_phy_ac_tbl_unlock(wl);
}

/* Whether a 20 MHz channel of @chanspec is one of 52 to 144 */
static bool b67_phy_ac_dfs(u16 chanspec)
{
	unsigned int chan = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);
	unsigned int half = (2 << b67_chanspec_bw(chanspec)) - 2;

	return b67_chanspec_5g(chanspec) && chan + half >= 52 &&
	       chan - half <= 144;
}

/*
 * The radar detector of each width, its second one (0x1160 on) and table
 * 0x10, as b43's b43_phy_ac_radar_block[] on the AC-PHY rev 1. Inference:
 * 0x025c is on from the first init on a chanspec with a DFS channel, also
 * in the ups after it on others (efw-sweep from 52/80 on)
 */
static void b67_phy_ac_radar_5g(struct b67_wl *wl, unsigned int k,
				u16 chanspec);

static void b67_phy_ac_radar_setup(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t)
{
	static const u32 tab_10_1000[] = {
		0x12001000, 0x16001400, 0x1a001800, 0x1e001c00,
	};
	static const u32 tab_10_1040[] = {
		0x019003af, 0x019003af, 0x01d10390, 0x008f03f6,
		0x012b03d3, 0x008f03f6, 0x00e603e6, 0x011a03d8,
		0x02d402d4, 0x02d402d4, 0x02d402d4, 0x02d402d4,
		0x00000400, 0x00000400, 0x00000400, 0x00000400,
		0x019003af, 0x019003af, 0x01d10390, 0x008f03f6,
		0x012b03d3, 0x008f03f6, 0x00e603e6, 0x011a03d8,
		0x02d402d4, 0x02d402d4, 0x02d402d4, 0x02d402d4,
		0x00000400, 0x00000400, 0x00000400, 0x00000400,
		0x018003b5, 0x018003b5, 0x01a003a7, 0x00b203f0,
		0x00f803e2, 0x008f03f6, 0x00c303ed, 0x00e603e6,
		0x02d402d4, 0x02d402d4, 0x02d402d4, 0x02d402d4,
		0x00000400, 0x00000400, 0x00000400, 0x00000400,
		0x01d10390, 0x01d10390, 0x02d402d4, 0x00000400,
		0x023d0351, 0x012b03d3, 0x01f00380, 0x022e035b,
		0x02d402d4, 0x02d402d4, 0x02d402d4, 0x02d402d4,
		0x00000400, 0x00000400, 0x00000400, 0x00000400,
	};
	unsigned int k = t->mhz / 20;
	u16 block;

	b67_phy_ac_tbl_lock(wl);
	b67_phy_write(wl, 0x10f8, 0x1000);
	b67_phy_write(wl, 0x10fa, 0x1000);
	b67_phy_write(wl, 0x1121, 0x1000);
	b67_phy_write(wl, 0x10f9, 0x2000);
	b67_phy_write(wl, 0x10fb, 0x2000);
	b67_phy_write(wl, 0x1122, 0x2000);
	b67_phy_set(wl, 0x10f7, 0x0010);
	b67_phy_set(wl, 0x1120, 0x0004);
	b67_phy_set(wl, 0x10f0, 0x0008);
	b67_phy_set(wl, 0x10f0, 0x0010);
	b67_actab_write_bulk(wl, 0x10, 0x1000, 32, ARRAY_SIZE(tab_10_1000),
			     tab_10_1000);
	b67_actab_write_bulk(wl, 0x10, 0x1040, 32, ARRAY_SIZE(tab_10_1040),
			     tab_10_1040);
	b67_actab_write(wl, 0x10, 0x1020, 32, 0x0e000c00);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_rewrite(wl, B67_PHY_AC_RFSEQ_MODE);
	if (!t->is_2g) {
		if (b67_phy_ac_dfs(t->c->chanspec))
			wl->ac.radar = true;
		b67_phy_ac_radar_5g(wl, k, t->c->chanspec);
	}
	b67_phy_ac_mac_check(wl);
	block = b67_shm_read16(wl, B67_SHM_SHARED, 0x0038) * 2;
	b67_shm_write16(wl, B67_SHM_SHARED, block + 0x40, 0x0000);
}

/*
 * The radar thresholds of the firmware 10.10 on the DFS chanspecs of the
 * askey-rtv1907 traces: thresh0 (0x0255, 0x0266) and thresh1 (0x0256,
 * 0x0267, SHM 0x0066). No trace has the others. 64/20 and 40 MHz were chosen by
 * measurement on 36 of the AP-344, with pulses of its other radio. 100-140 at
 * 20 MHz are missing (thresh1 is 0x0024 at 52-60 and 0x0020 at 144), and 40 MHz
 * from 100 on.
 */
static const struct b67_phy_ac_radar_th {
	u16 chanspec;
	u16 thresh0;
	u16 thresh1;
} b67_phy_ac_radar_ths[] = {
	{ 0xd034, 0x06ac, 0x0024 },	/* 52/20: efw-sweep-dfs20 00 */
	{ 0xd038, 0x06ac, 0x0024 },	/* 56/20: efw-sweep-dfs20 01 */
	{ 0xd03c, 0x06ac, 0x0024 },	/* 60/20: efw-sweep-dfs20 02 */
	{ 0xd040, 0x06ac, 0x0024 },	/* 64/20: measured on 36/20 */
	{ 0xd090, 0x06ac, 0x0020 },	/* 144/20: efw-sweep 16 */
	{ 0xd836, 0x06ac, 0x0024 },	/* 52/40: measured on 36/40 */
	{ 0xd83e, 0x06ac, 0x0024 },	/* 60/40: as 52/40 */
	{ 0xe03a, 0x06b4, 0x0030 },	/* 52/80: efw-sweep 09 */
	{ 0xe06a, 0x06b4, 0x0030 },	/* 100/80: efw-sweep 10 */
	{ 0xe08a, 0x06b4, 0x0030 },	/* 132/80: efw-sweep 11 */
};

/*
 * The thresholds of @chanspec, with B43_NEXT_B67_DFS, or NULL. The traces
 * have the lowest primary channel of each width only; the other sidebands
 * take its values, as they take its rows (inference).
 */
static const struct b67_phy_ac_radar_th *b67_phy_ac_radar_th(u16 chanspec)
{
	unsigned int i;

	if (!IS_ENABLED(CONFIG_B43_NEXT_B67_DFS))
		return NULL;
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_radar_ths); i++)
		if (b67_phy_ac_radar_ths[i].chanspec ==
		    (chanspec & ~B67_CHANSPEC_SB))
			return &b67_phy_ac_radar_ths[i];
	return NULL;
}

/*
 * Whether an init on @chanspec arms a radar detector. At 160 MHz the second one
 * has the upper half, 52 to 64, with the values of 80 MHz there:
 * b67_phy_ac_radar_160().
 */
bool b67_phy_ac_radar_known(u16 chanspec)
{
	if (b67_phy_ac_160(chanspec))
		chanspec = b67_phy_ac_half(chanspec, 1);
	return b67_phy_ac_radar_th(chanspec);
}

/*
 * The radar detector's thresholds, of 5 GHz only. On a DFS chanspec with
 * known thresholds the detector is armed as the firmware's up arms it
 * (efw-sweep 09, seq 0x1b5956 to 0x1b5976): the thresholds, 0x025d, 0x0259,
 * 0x025f and SHM 0x0066 first, then 0x025c = 1 with 0x0260 = 0x3206 and
 * 0x0264. The scan's switches to 52-144 arm nothing (efw-full).
 *
 * The firmware also sets HOSTF1 bit 13 (b43's B43_HF_RADARW), b67 does not:
 * with it the microcode sets thresh1 to 0x00e0 around each frame exchange
 * and back to SHM 0x0066 after it. The detector is then nearly blind
 * (inference: with 0x0060 it left 29 records of 800 pulses, with 0x0030
 * 1075). Without the flag our own frames leave records too; they matched no
 * radar in 3 hours of traffic.
 */
static void b67_phy_ac_radar_5g(struct b67_wl *wl, unsigned int k,
				u16 chanspec)
{
	const struct b67_phy_ac_radar_th *th = b67_phy_ac_radar_th(chanspec);
	u16 thresh = k == 4 ? 0x001f : 0x0008 * k;

	if (th) {
		b67_phy_write(wl, 0x0255, th->thresh0);
		b67_phy_write(wl, 0x0256, th->thresh1);
		b67_phy_write(wl, 0x0266, th->thresh0);
		b67_phy_write(wl, 0x0267, th->thresh1);
		b67_phy_write(wl, 0x025d, 0x0000);
		b67_phy_write(wl, 0x0259, 0x7f09);
		b67_phy_write(wl, 0x025f, 0x5f88);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_RADAR,
				th->thresh1);
		b67_phy_write(wl, 0x025c, 0x0001);
		b67_phy_write(wl, 0x0260, 0x3206);
		b67_phy_write(wl, 0x0264, 0x0141);
	} else {
		b67_phy_write(wl, 0x025c, wl->ac.radar);
	}
	b67_phy_write(wl, 0x025e, 0x34a3);
	b67_phy_write(wl, 0x0260, 0x3237);
	b67_phy_write(wl, 0x0261, 0x0014);
	b67_phy_write(wl, 0x025b, thresh);
	b67_phy_write(wl, 0x0262, 200 * k);
	b67_phy_write(wl, 0x0263, 25 * k);
	b67_phy_write(wl, 0x0250, 0xac00 | 25 * k);
	b67_phy_write(wl, 0x0262, 600 * k);
	b67_phy_write(wl, 0x116b, thresh);
	b67_phy_write(wl, 0x1172, 600 * k);
	b67_phy_write(wl, 0x1173, 25 * k);
	b67_phy_write(wl, 0x1160, 0x8000 | 25 * k);
	b67_phy_write(wl, 0x116e, 0x34a0);
	b67_phy_write(wl, 0x1170, 0x3207);
	b67_phy_write(wl, 0x1171, 0x0014);
	b67_phy_write(wl, 0x117f, 0x043d);
	b67_phy_write(wl, 0x116f, 0xa000);
}

/*
 * At 160 MHz the radar channels, 52 to 64, are on RF cores 2 and 3. The first
 * detector does not hear these cores, the second one does (measured). Its
 * registers, 0x1160 on, are those of 0x0250 on again, but it has one FIFO.
 *
 * No trace arms it: every init writes nine of its registers and leaves it off.
 * The values here are the first one's on 52/80, as each half is a channel of
 * 80 MHz. The init before is of 20 MHz, so what follows the width is written
 * again. Of 0x1171 the init's value is the same, and of 0x1170 it stays: the
 * bits that differ do not stick.
 *
 * 0x025c is the first one's switch. With it off the second one's FIFO holds
 * only zeros and does not get empty (measured on 36/80).
 */
static void b67_phy_ac_radar_160(struct b67_wl *wl)
{
	b67_phy_write(wl, 0x1165, 0x06b4);
	b67_phy_write(wl, 0x1166, 0x0030);
	b67_phy_write(wl, 0x116d, 0x0000);
	b67_phy_write(wl, 0x1169, 0x7f09);
	b67_phy_write(wl, 0x116f, 0x5f88);
	b67_phy_write(wl, 0x1174, 0x0141);
	b67_phy_write(wl, 0x116e, 0x34a3);
	b67_phy_write(wl, 0x116b, 0x001f);
	b67_phy_write(wl, 0x1172, 0x0960);
	b67_phy_write(wl, 0x1173, 0x0064);
	b67_phy_write(wl, 0x1160, 0xac64);
	b67_phy_write(wl, 0x025c, 0x0001);
	b67_phy_write(wl, 0x116c, 0x0001);
}

/*
 * The overrides back, 0x046a to 0x125a and the 0x07d0 banks; at an init,
 * the idle TSSI and the radar detector in between
 */
static void b67_phy_ac_chanspec_restore(struct b67_wl *wl,
					const struct b67_phy_ac_tune *t)
{
	static const u16 regs[] = {
		0x046a, 0x1140, 0x1140, 0x1156, 0x1141, 0x1142, 0x1143, 0x1144,
		0x1144, 0x1145, 0x1145, 0x1146, 0x1146, 0x1147, 0x1147, 0x1159,
		0x1153, 0x125a,
	};

	b67_phy_ac_override_set(wl);
	if (t->is_2g) {
		b67_phy_rewrite(wl, 0x046a);
	} else {
		b67_phy_rewrite_list(wl, 0, regs, ARRAY_SIZE(regs));
		b67_phy_write(wl, 0x1244, 0x3344);
		b67_phy_write(wl, 0x1245, 0x262a);
		b67_phy_write(wl, 0x1246, 0x3344);
		b67_phy_write(wl, 0x1247, 0x262a);
	}
	/* Of a meaning not known, off at 160 MHz as 0x1140's bits */
	b67_phy_rmw(wl, 0x1260, 0x0001, t->rc2 ? 0 : 0x0001);
	if (!t->sw) {
		b67_phy_ac_1688_write(wl);
		b67_phy_ac_idle_tssi(wl);
		b67_phy_ac_radar_setup(wl, t);
	}
	b67_phy_ac_07d0_setup(wl, false);
}

/* The entry of a legacy rate in the microcode's direct map of its kind */
#define B67_PHY_AC_OFDM(code)	(B67_SHM_SH_OFDMDIRECT + 2 * (code))
#define B67_PHY_AC_CCK(code)	(B67_SHM_SH_CCKDIRECT + 2 * (code))

/* Words of a legacy rate's block: its power under the target, an unknown one */
#define B67_PHY_AC_RATE_PO	0x0e
#define B67_PHY_AC_RATE_UNK_12	0x12

/*
 * A word of a legacy rate's block in the microcode's shared memory. The
 * rate's entry of the direct map points to the block, in halfwords: where it
 * is depends on the microcode. That of 6 Mbit/s is at 0x0560 in 1128.13905
 * and at 0x0660 in 1128.17924.
 */
static void b67_phy_ac_rate_word(struct b67_wl *wl, u16 direct, u16 word,
				 u16 val)
{
	word += b67_shm_read16(wl, B67_SHM_SHARED, direct) * 2;
	b67_shm_read16(wl, B67_SHM_SHARED, word);
	b67_shm_write16(wl, B67_SHM_SHARED, word, val);
}

/*
 * Inference: the microcode's power words of each rate, as the TX power
 * control reads them
 */
static void b67_phy_ac_shm_rates(struct b67_wl *wl)
{
	/* 6 to 54 Mbit/s: the entry of each in the direct map, its value */
	static const u16 words[][2] = {
		{ B67_PHY_AC_OFDM(0x0b), 0x0044 },
		{ B67_PHY_AC_OFDM(0x0f), 0x003c },
		{ B67_PHY_AC_OFDM(0x0a), 0x0034 },
		{ B67_PHY_AC_OFDM(0x0e), 0x0030 },
		{ B67_PHY_AC_OFDM(0x09), 0x002c },
		{ B67_PHY_AC_OFDM(0x0d), 0x002c },
		{ B67_PHY_AC_OFDM(0x08), 0x0028 },
		{ B67_PHY_AC_OFDM(0x0c), 0x0028 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(words); i++)
		b67_phy_ac_rate_word(wl, words[i][0],
				     B67_PHY_AC_RATE_UNK_12, words[i][1]);
}

/*
 * Inference: each of @n 32-bit counters of the microcode from @off, read as
 * its high half, its low half and its high half again
 */
static void b67_phy_ac_shm_counters(struct b67_wl *wl, u16 off, unsigned int n)
{
	for (; n; n--, off += 4) {
		b67_shm_read16(wl, B67_SHM_SHARED, off + 2);
		b67_shm_read16(wl, B67_SHM_SHARED, off);
		b67_shm_read16(wl, B67_SHM_SHARED, off + 2);
	}
}

/* @n big-endian words of a VASIP file into table 0x30 from @cell */
static void b67_phy_ac_vasip_words(struct b67_wl *wl, u16 cell,
				   const __be32 *w, size_t n)
{
	u32 buf[64];
	size_t i, k;

	while (n) {
		k = min(n, ARRAY_SIZE(buf));
		for (i = 0; i < k; i++)
			buf[i] = be32_to_cpu(w[i]);
		b67_actab_write_bulk_locked(wl, 0x30, cell, 32, k, buf);
		cell += k;
		w += k;
		n -= k;
	}
}

/* The data file's records: a count, a cell of table 0x30 and the words */
static bool b67_phy_ac_vasip_data(struct b67_wl *wl, bool load)
{
	const struct firmware *fw = wl->fw[B67_FW_VASIP_DATA];
	const __be32 *w = (const __be32 *)(fw->data +
					   sizeof(struct b67_fw_header));
	size_t len = (fw->size - sizeof(struct b67_fw_header)) / sizeof(*w);
	size_t pos = 0;
	u32 count, cell;

	while (pos + 2 <= len) {
		count = be32_to_cpu(w[pos]);
		cell = be32_to_cpu(w[pos + 1]);
		if (count > len - pos - 2 || cell + count > B67_PHY_AC_VASIP_CTL)
			return false;
		if (load)
			b67_phy_ac_vasip_words(wl, cell, w + pos + 2, count);
		pos += 2 + count;
	}
	return pos == len;
}

/*
 * Whether both VASIP files are there and fit table 0x30 below its control
 * cell. Else the AC-PHY does not beamform: see ac.c's ac_txbf.
 */
bool b67_phy_ac_vasip_ok(struct b67_wl *wl)
{
	const struct firmware *prog = wl->fw[B67_FW_VASIP_PROG];

	return prog && wl->fw[B67_FW_VASIP_DATA] &&
	       (prog->size - sizeof(struct b67_fw_header)) / sizeof(u32) <=
	       B67_PHY_AC_VASIP_CTL &&
	       b67_phy_ac_vasip_data(wl, false);
}

/*
 * The VASIP's program and data (scripts/b67-fwcutter.py), as the chip's
 * firmware loads them once at its attach between the two writes of table
 * 0x29: control cell 0 and the program from cell 0, then control cell 4 and
 * the data. Here at each up: b67's resets keep table 0x30 (the firmware's
 * program served b67 after brcmfmac), so once would do, but each time
 * needs no state.
 */
static void b67_phy_ac_vasip_load(struct b67_wl *wl)
{
	const struct firmware *prog = wl->fw[B67_FW_VASIP_PROG];

	if (!wl->ac.vasip)
		return;
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x30, B67_PHY_AC_VASIP_CTL, 32, 0);
	b67_phy_ac_vasip_words(wl, 0,
			       (const __be32 *)(prog->data +
						sizeof(struct b67_fw_header)),
			       (prog->size - sizeof(struct b67_fw_header)) /
			       sizeof(u32));
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x30, B67_PHY_AC_VASIP_CTL, 32, 4);
	b67_phy_ac_vasip_data(wl, true);
	b67_phy_ac_tbl_unlock(wl);
}

/*
 * What an up sets once at its end: 0x1030, 0x05a0 to 0x05cb, the MAC's
 * interframe slot and words of the microcode, and table 0x29 (the AX-PHY's
 * VASIP control)
 */
static void b67_phy_ac_up_regs(struct b67_wl *wl)
{
	static const u16 list1[][2] = {
		{ 0x5740, 0x0100 }, { 0x5741, 0x8000 }, { 0x5742, 0x0300 },
		{ 0x5743, 0x0100 }, { 0x5744, 0x8000 }, { 0x5745, 0x0300 },
	};
	u16 off;

	b67_phy_rmw(wl, 0x1030, 0x0100, 0x0100);
	b67_phy_rewrite(wl, 0x05ab);
	b67_phy_rewrite(wl, 0x05ab);
	b67_phy_rmw(wl, 0x05ab, 0x0010, 0x0010);
	b67_phy_rmw(wl, 0x05ab, 0x0080, 0x0080);
	b67_phy_write(wl, 0x05ae, 0x0000);
	b67_phy_rmw(wl, 0x05a1, 0x000e, 0x000e);
	b67_phy_rmw(wl, 0x05a1, 0x00e0, 0x00e0);
	b67_phy_rmw(wl, 0x05a0, 0x00d0, 0x00d0);
	b67_phy_rmw(wl, 0x05a0, 0x0d00, 0x0d00);
	b67_phy_rmw(wl, 0x05cb, 0x0001, 0x0000);
	b67_phy_rmw(wl, 0x05cb, 0x0030, 0x0020);
	b67_phy_rmw(wl, 0x05c1, 0x0001, 0x0001);
	b67_phy_rewrite(wl, 0x05ab);
	b67_phy_rmw(wl, 0x05b2, 0x0040, 0x0040);
	b67_phy_rewrite(wl, 0x05b2);
	b67_phy_rewrite(wl, 0x05b2);
	b67_phy_write_list(wl, 0, list1, ARRAY_SIZE(list1));
	b67_phy_rmw(wl, 0x05a1, 0x8000, 0x8000);
	b67_phy_rmw(wl, 0x05a0, 0x0001, 0x0001);
	b67_phy_rmw(wl, 0x1092, 0x0001, 0x0001);
	b67_phy_rmw(wl, 0x1092, 0x0001, 0x0000);
	b67_phy_rmw(wl, 0x05ab, 0x4000, 0x4000);
	b67_phy_ac_07d0_setup(wl, true);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0092);
	b67_shm_write16(wl, 2, 0x0003, 0x000f);
	b67_shm_write16(wl, 2, 0x0004, 0x03ff);
	b67_write16(wl, 0x684, 0x0207);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0010, 0x0009);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0052, 0x000b);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0050, 0x0021);
	b67_phy_ac_shm_rates(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0094, 0x0400);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0064, 0x0480);
	b67_phy_rewrite(wl, B67_PHY_AC_UNK_173);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x29, 0x0e4, 32, 0x1);
	b67_phy_ac_tbl_unlock(wl);
	b67_phy_ac_vasip_load(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write_locked(wl, 0x29, 0x0e0, 32, 0x1);
	b67_phy_ac_tbl_unlock(wl);
	b67_write32(wl, 0x12c, 0x00000000);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x002e);
	for (off = 0x01c0; off < 0x01e0; off += 2)
		b67_shm_read16(wl, B67_SHM_SHARED, off);
	for (off = 0x0200; off < 0x0220; off += 2)
		b67_shm_read16(wl, B67_SHM_SHARED, off);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x00b6, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0020, 0x0750);
	b67_write16(wl, 0x8d0, 0x0750);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x00b0);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x03f0);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x03f2, 0x186a);
	b67_shm_read16(wl, 9, 0x0008);
	b67_shm_write16(wl, 9, 0x0010, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x03f6, 0x0003);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0398, 0x030f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x039a, 0x0f07);
	b67_phy_rewrite(wl, 0x10f7);
	/* Bits 7:6: the number of TX chains - 1 */
	b67_phy_rmw(wl, 0x10f7, 0x00c0, (b67_phy_ac_txchains(wl) - 1) << 6);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0030);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0034);
	b67_phy_ac_shm_counters(wl, 0x1068, 7);
	b67_read16(wl, 0x684);
	b67_phy_ac_shm_counters(wl, 0x10c0, 2);
	b67_phy_ac_shm_counters(wl, 0x10bc, 1);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x10b6);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x10b8);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x10ba);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x015a);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x10a6);
	b67_read32(wl, 0x180);
	b67_read32(wl, 0x184);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x00e0);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0110);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x010e);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x018a, 0xffce);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x018c, 0xffba);
	b67_amt_write(wl, B67_AMT_SELF, wl->addr, B67_AMT_F_SELF);
	b67_write32(wl, B67_MMIO_RAM_CONTROL, B67_AC_RAM_ADDR);
	b67_phy_ac_mac_check(wl);
	b67_write32(wl, B67_MMIO_RAM_DATA, get_unaligned_le32(wl->addr));
	b67_write32(wl, B67_MMIO_RAM_DATA, get_unaligned_le16(wl->addr + 4));
	b67_amt_write(wl, B67_AMT_BSSID, NULL, 0);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x010e);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0158);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x010c);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x015e);
	b67_phy_ac_shm_counters(wl, 0x1068, 9);
}

/* The board's data of RF core @core, if its SROM is a rev 13 one */
static const struct ssbn_sprom_core_pwr_info *
b67_phy_ac_board(struct b67_wl *wl, unsigned int core)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;

	return sprom->revision == 13 ? &sprom->core_pwr_info[core] : NULL;
}

/* SROM rev 13's 5 GHz sub-band. 120 to 128 and 149 on: inference */
static unsigned int b67_phy_ac_subband(u16 chanspec)
{
	unsigned int chan = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);

	if (chan < 52)
		return 0;
	if (chan < 100)
		return 1;
	if (chan < 120)
		return 2;
	return chan < 149 ? 3 : 4;
}

/* boardflags4: the estimated power tables come from the board's data */
#define B67_BFL4_ESTPWR		BIT(3)
/* boardflags4: their rational form on 2.4 GHz, on 5 GHz */
#define B67_BFL4_RATIONAL_2G	BIT(1)
#define B67_BFL4_RATIONAL_5G	BIT(2)

/*
 * The board's flags for the estimated power, if it has its data. Without
 * B67_BFL4_ESTPWR the chip's firmware loads zeros on 5 GHz and the rational
 * form on 2.4 GHz (not known why), so b67 keeps the rows then, as it does
 * for a SROM (boardflags4 not read).
 */
static bool b67_phy_ac_estpwr_board(struct b67_wl *wl, u32 *flags)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;

	*flags = sprom->boardflags4;
	return sprom->revision == 13 && (sprom->boardflags4 & B67_BFL4_ESTPWR);
}

/* Field @n of 5 bits, signed, of an SROM rev 13 offset word */
static int b67_phy_ac_pdoffset(u16 word, unsigned int n)
{
	return sign_extend32(word >> (5 * n), 4);
}

/*
 * The estimated power of TSSI @i, in 0.25 dBm, from the four coefficients @pa
 * of the board (b43's B43_ACTAB_ESTPWR). Found with the chip's firmware on an
 * Aruba AP-344 and an ASUS RT-AC86U, from their NVRAM and the tables that the
 * firmware loads, also with changed NVRAM values: the rational form has x the
 * index squared, the other one a pole at 128. C division, toward 0.
 */
static int b67_phy_ac_estpwr(const u16 *pa, bool rational, int i)
{
	const s64 p0 = (s16)pa[0], p1 = (s16)pa[1], p2 = (s16)pa[2];
	const s64 p3 = (s16)pa[3];
	s64 x, q = 0;

	if (rational) {
		x = i * i;
		/* With p3 = 0 at index 0 the firmware takes 0 for 0/0 */
		if (2 * p3 != x)
			q = div_s64(p2 * x, 2 * p3 - x);
		return div_s64(p0 * 16 + div_s64(p1 * x, 4096) - q, 1024);
	}
	return div_s64(p0 * 16384 + p1 * i * 64 + p2 * i * i -
		       div_s64(p3 * 128 * i, 128 - i), 1 << 20);
}

static u32 b67_phy_ac_estpwr_byte(int power, int offset, unsigned int n)
{
	return (u32)clamp(power + offset, 0, 0x7f) << (8 * n);
}

/*
 * A 5 GHz offset of core @core and sub-band @sb. Core 3 by sub-band: seen on
 * sub-band 0 only
 */
static int b67_phy_ac_pdoffset5g(const u16 *bands, const u16 *core3,
				 unsigned int sb, unsigned int core)
{
	if (core < 3)
		return b67_phy_ac_pdoffset(bands[sb], core);
	return sb < 3 ? b67_phy_ac_pdoffset(core3[0], sb) :
			b67_phy_ac_pdoffset(core3[1], sb - 3);
}

/*
 * A 5 GHz cell has the power of a 20 MHz part of the channel, of a 40 MHz
 * part, and of the whole channel, the first two with their offsets
 */
static void b67_phy_ac_estpwr_5g(const struct ssbn_sprom *sprom,
				 const struct b67_phy_ac_tune *t, bool rational,
				 unsigned int core, u32 *cells)
{
	const struct ssbn_sprom_core_pwr_info *board =
		&sprom->core_pwr_info[core];
	/* At 160 MHz of the 80 MHz channel that the core has */
	const unsigned int sb = b67_phy_ac_subband(
		t->rc2 ? b67_phy_ac_half(t->chanspec, core >= 2) : t->chanspec);
	const u16 *pa;
	int o20 = 0, o40 = 0;
	int i, power;

	if (t->mhz == 80) {
		pa = board->pa5g80a;
		o20 = b67_phy_ac_pdoffset5g(sprom->pdoffset20in80m5g,
					    sprom->pdoffset20in80m5gcore3,
					    sb, core);
		o40 = b67_phy_ac_pdoffset5g(sprom->pdoffset40in80m5g,
					    sprom->pdoffset40in80m5gcore3,
					    sb, core);
	} else if (t->mhz == 40) {
		pa = board->pa5g40a;
		o20 = b67_phy_ac_pdoffset5g(sprom->pdoffset20in40m5g,
					    sprom->pdoffset20in40m5gcore3,
					    sb, core);
	} else {
		pa = board->pa5ga;
	}
	for (i = 0; i < B67_PHY_AC_ESTPWR_CELLS; i++) {
		power = b67_phy_ac_estpwr(&pa[4 * sb], rational, i);
		cells[i] = b67_phy_ac_estpwr_byte(power, o20, 0) |
			   b67_phy_ac_estpwr_byte(power, o40, 1) |
			   b67_phy_ac_estpwr_byte(power, 0, 2);
	}
}

/*
 * A 2.4 GHz cell has the power of a 20 MHz part of the channel with its offset,
 * that of the 40 MHz channel (0 on 20 MHz), and that of CCK. With pdgain2g 2
 * CCK has its own coefficients, in the radio's pa5ga (20 MHz) and pa5g40a (40
 * MHz), without offsets; other values (0 to 7 traced) take those of OFDM.
 */
static void b67_phy_ac_estpwr_2g(const struct ssbn_sprom *sprom,
				 const struct b67_phy_ac_tune *t, bool rational,
				 unsigned int core, u32 *cells)
{
	const struct ssbn_sprom_core_pwr_info *board =
		&sprom->core_pwr_info[core];
	const u16 core3 = sprom->pdoffset20in40m2gcore3;
	const bool w40 = t->mhz == 40;
	const u16 *pa = w40 ? board->pa2g40a : board->pa2ga;
	const u16 *cck = pa;
	int o20 = 0, occk = 0;
	int i, power;

	if (w40)
		o20 = core < 3 ? b67_phy_ac_pdoffset(sprom->pdoffset20in40m2g,
						     core) :
				 b67_phy_ac_pdoffset(core3, 0);
	if (sprom->pdgain2g == 2)
		cck = w40 ? board->pa5g40a : board->pa5ga;
	else if (core < 3)
		occk = b67_phy_ac_pdoffset(w40 ? sprom->pdoffsetcck20m :
						 sprom->pdoffsetcck, core);
	else
		occk = b67_phy_ac_pdoffset(core3, w40 ? 2 : 1);
	for (i = 0; i < B67_PHY_AC_ESTPWR_CELLS; i++) {
		power = b67_phy_ac_estpwr(pa, rational, i);
		cells[i] = b67_phy_ac_estpwr_byte(power, o20, 0) |
			   (w40 ? b67_phy_ac_estpwr_byte(power, 0, 1) : 0) |
			   b67_phy_ac_estpwr_byte(b67_phy_ac_estpwr(cck,
							rational, i),
						  occk, 2);
	}
}

/*
 * Each core's estimated power table (b43's B43_ACTAB_ESTPWR), of the board or,
 * without its data, of the row
 */
static void b67_phy_ac_estpwr_load(struct b67_wl *wl,
				   const struct b67_phy_ac_tune *t)
{
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;
	const u32 *row[B67_PHY_AC_CORES];
	u32 cells[B67_PHY_AC_ESTPWR_CELLS];
	unsigned int core;
	bool board;
	u32 flags;

	board = b67_phy_ac_estpwr_board(wl, &flags);
	if (t->is_2g) {
		const unsigned int bw = t->bw2g - b67_ac_bws_2g;

		row[0] = b67_actab2g_40_000[bw];
		row[1] = b67_actab2g_60_000[bw];
		row[2] = b67_actab2g_80_000[bw];
		row[3] = b67_actab2g_a0_000[bw];
	} else {
		row[0] = t->c->tab_40_000;
		row[1] = t->c->tab_60_000;
		row[2] = t->c->tab_80_000;
		row[3] = t->c->tab_a0_000;
	}
	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		if (!(b67_phy_ac_rxchain(wl) & BIT(core)))
			continue;
		if (board && t->is_2g)
			b67_phy_ac_estpwr_2g(sprom, t,
					     flags & B67_BFL4_RATIONAL_2G,
					     core, cells);
		else if (board)
			b67_phy_ac_estpwr_5g(sprom, t,
					     flags & B67_BFL4_RATIONAL_5G,
					     core, cells);
		b67_actab_write_bulk(wl, B67_ACTAB_ESTPWR(core), 0x000, 32,
				     B67_PHY_AC_ESTPWR_CELLS,
				     board ? cells : row[core]);
	}
}

/*
 * PHY TX control word 0 of the frames that the microcode makes itself: OFDM,
 * or CCK on 2.4 GHz, from all RF cores, at 160 MHz from 0 and 1. The other
 * two are on the upper 80 MHz, and these frames on the lower.
 */
static u16 b67_phy_ac_shm_0098(const struct b67_phy_ac_tune *t)
{
	if (t->rc2)
		return 0x00c5;
	return t->is_2g ? 0x03c4 : 0x03c5;
}

/*
 * The TX power control: the microcode's power words of each rate, of the
 * row; each core's loop start and target; each core's estimated power table;
 * table 0x71
 */
static void b67_phy_ac_txpwrctrl_setup(struct b67_wl *wl,
				       const struct b67_phy_ac_tune *t)
{
	static const u16 list1[] = {
		0x06f, 0x06d, 0x06e, 0x06d, 0x06e,
	};
	/* Of each core; core 3's last three are b67_phy_ac_txpwrctrl_on()'s */
	static const u16 list1_core[] = {
		0x08c, 0x08c, 0x08c, 0x0d8, 0x0d4, 0x06a, 0x068, 0x06a, 0x068,
	};
	u8 rxchain = b67_phy_ac_rxchain(wl);
	const struct b67_phy_ac_chan *c = t->c;
	const bool g = t->is_2g;
	/*
	 * 1, 2, 5.5, 6, 9, 11, 12 to 54 Mbit/s, as b67_phy_ac_shm_rates(); all
	 * 0 on 2.4 GHz (trace A)
	 */
	const u16 words[][2] = {
		{ B67_PHY_AC_CCK(0x0a), g ? 0 : c->shm_061e },
		{ B67_PHY_AC_CCK(0x04), g ? 0 : c->shm_061e },
		{ B67_PHY_AC_CCK(0x07), g ? 0 : c->shm_061e },
		{ B67_PHY_AC_OFDM(0x0b), g ? 0 : c->shm_056e },
		{ B67_PHY_AC_OFDM(0x0f), g ? 0 : c->shm_056e },
		{ B67_PHY_AC_CCK(0x0e), g ? 0 : c->shm_061e },
		{ B67_PHY_AC_OFDM(0x0a), g ? 0 : c->shm_056e },
		{ B67_PHY_AC_OFDM(0x0e), g ? 0 : c->shm_056e },
		{ B67_PHY_AC_OFDM(0x09), g ? 0 : c->shm_05c6 },
		{ B67_PHY_AC_OFDM(0x0d), g ? 0 : c->shm_05dc },
		{ B67_PHY_AC_OFDM(0x08), g ? 0 : c->shm_05f2 },
		{ B67_PHY_AC_OFDM(0x0c), g ? 0 : c->shm_0608 },
	};
	unsigned int i;
	u16 co;

	b67_phy_ac_mac_check(wl);
	/* Of another chanspec only, as table 0x30 (trace A) */
	if (g && t->changed) {
		/*
		 * The beacon's PHY TX control words 0 to 2 (from
		 * B67_SHM_SH_BEACPHYCTL_AC): all cores, CCK, the primary
		 * 20 MHz, 1 Mbit/s
		 */
		b67_shm_read16(wl, B67_SHM_SHARED, 0x00cc);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x00cc, 0x03c4);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x00cc, 0x03c4);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x00ce,
				FIELD_GET(B67_CHANSPEC_SB, t->chanspec));
		b67_shm_write16(wl, B67_SHM_SHARED, 0x00d0, 0x0000);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0394, 0x000f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0396, 0x000f);
	/* B67_SHM_SH_BEACPHYCTL2: OFDM, or CCK on 2.4 GHz */
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0098, b67_phy_ac_shm_0098(t));
	for (i = 0; i < ARRAY_SIZE(words); i++)
		b67_phy_ac_rate_word(wl, words[i][0],
				     B67_PHY_AC_RATE_PO, words[i][1]);
	b67_phy_ac_tbl_lock(wl);
	b67_phy_rmw(wl, 0x0072, 0x0001, 0x0001);
	b67_phy_rmw(wl, B67_PHY_AC_TPC, 0x8000, 0x0000);
	b67_phy_rewrite(wl, B67_PHY_AC_TPC);
	b67_phy_rmw(wl, 0x0072, 0x4000, 0x0000);
	b67_phy_rmw(wl, 0x0072, 0x4000, 0x4000);
	b67_phy_rewrite(wl, B67_PHY_AC_TPC);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x0644 + co, 0x107f, b67_phy_ac_tpc_start(t, co / B67_PHY_AC_CORE_STRIDE));
	}
	b67_phy_rmw(wl, 0x0078, 0x4000, 0x0000);
	b67_phy_rmw(wl, 0x0072, 0x0008, 0x0000);
	b67_phy_rmw(wl, 0x0077, 0x8000, 0x8000);
	b67_phy_rmw(wl, 0x0077, 0x4000, 0x4000);
	b67_phy_rmw(wl, 0x0077, 0x00c8, 0x00c8);
	b67_phy_rewrite(wl, 0x0077);
	b67_phy_rmw(wl, 0x0079, 0x00c8, 0x00c8);
	b67_phy_rewrite(wl, 0x0079);
	for_each_core(co) {
		b67_phy_rmw(wl, 0x06b1 + co, 0x0300, 0x0200);
	}
	b67_phy_rmw(wl, 0x0071, 0x00c8, 0x00c8);
	b67_phy_rmw(wl, 0x0071, 0x0500, 0x0100);
	b67_phy_rewrite(wl, 0x0074);
	b67_phy_rewrite(wl, B67_PHY_AC_TPC);
	b67_phy_rewrite(wl, B67_PHY_AC_TPC);
	for_each_core(co) {
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_rmw(wl, 0x0646 + co, 0x007e,
				    g ? B67_PHY_AC_TPC_TARGET_MIN :
					t->c->phy_0646);
	}
	if (t->sw && t->width)
		b67_phy_ac_idle_tssi_restore(wl, t->rc2);
	b67_phy_ac_estpwr_load(wl, t);
	b67_actab_write_bulk(wl, 0x71, 0x000, 32, 40, b67_actab_71_000);
	b67_phy_ac_tbl_unlock(wl);
	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_ac_tssi_pulse(wl, co, false);
	b67_radio_rewrite_list(wl, 0, list1, ARRAY_SIZE(list1));
	for_each_core(co)
		if (rxchain & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_radio_rewrite_list(wl, co, list1_core,
					       co == 3 * B67_PHY_AC_CORE_STRIDE ?
					       6 : ARRAY_SIZE(list1_core));
}

static void b67_phy_ac_txpwrctrl_on(struct b67_wl *wl)
{
	u16 co;

	b67_radio_rewrite(wl, 0x668);
	b67_radio_rewrite(wl, 0x66a);
	b67_radio_rewrite(wl, 0x668);
	b67_phy_set(wl, B67_PHY_AC_TPC, 0x8000);
	b67_phy_read(wl, B67_PHY_AC_TPC);
	for_each_core(co) {
		if (b67_phy_ac_rxchain(wl) & BIT(co / B67_PHY_AC_CORE_STRIDE))
			b67_phy_rewrite(wl, 0x0678 + co);
	}
}

/*
 * Table 0x30 of the row and a word of the PSM-X's microcode, which a switch
 * writes, and an init of another chanspec than the last one programmed
 * (the up after the attach on the same one does not)
 */
static void b67_phy_ac_tab30_load(struct b67_wl *wl,
				  const struct b67_phy_ac_tune *t)
{
	const struct b67_phy_ac_chan *c = t->c;
	u16 word;

	b67_phy_ac_mac_check(wl);
	b67_phy_ac_tbl_lock(wl);
	b67_actab_write(wl, 0x30, 0x8000, 32, 0x4);
	/* At 160 MHz the firmware leaves the others as they are */
	if (t->rc2) {
		b67_phy_ac_tbl_unlock(wl);
		return;
	}
	if (t->is_2g) {
		/* 40 cells a 20 MHz: 10.28's count, the data trace A has */
		for (word = 0; word < 40 * t->mhz / 20; word += 8)
			b67_actab_write_bulk(wl, 0x30, 0xe90 + word, 32, 8,
					     &b67_actab2g_30_e90[word]);
		word = b67_shmx_read16(wl, 0x0020) * 2 +
		       (wl->ac.ucode_patch == B67_AC_UCODE_PATCH_16 ?
			0x200 : 0x100);
		b67_shmx_read16(wl, word);
		b67_shmx_write16(wl, word, 0x0000);
		b67_phy_ac_tbl_unlock(wl);
		return;
	}
	b67_actab_write_bulk(wl, 0x30, 0xe90, 32, 8, c->tab_30_e90);
	b67_actab_write_bulk(wl, 0x30, 0xe98, 32, 8, c->tab_30_e98);
	b67_actab_write_bulk(wl, 0x30, 0xea0, 32, 8, c->tab_30_ea0);
	b67_actab_write_bulk(wl, 0x30, 0xea8, 32, 8, c->tab_30_ea8);
	b67_actab_write_bulk(wl, 0x30, 0xeb0, 32, 8, c->tab_30_eb0);
	b67_actab_write_bulk(wl, 0x30, 0xeb8, 32, 8, c->tab_30_eb8);
	b67_actab_write_bulk(wl, 0x30, 0xec0, 32, 8, c->tab_30_ec0);
	b67_actab_write_bulk(wl, 0x30, 0xec8, 32, 8, c->tab_30_ec8);
	b67_actab_write_bulk(wl, 0x30, 0xed0, 32, 8, c->tab_30_ed0);
	b67_actab_write_bulk(wl, 0x30, 0xed8, 32, 8, c->tab_30_ed8);
	b67_actab_write_bulk(wl, 0x30, 0xee0, 32, 8, c->tab_30_ee0);
	b67_actab_write_bulk(wl, 0x30, 0xee8, 32, 8, c->tab_30_ee8);
	b67_actab_write_bulk(wl, 0x30, 0xef0, 32, 8, c->tab_30_ef0);
	b67_actab_write_bulk(wl, 0x30, 0xef8, 32, 8, c->tab_30_ef8);
	b67_actab_write_bulk(wl, 0x30, 0xf00, 32, 8, c->tab_30_f00);
	/* The word after an array of 8 or 16 blocks of 0x20 bytes */
	word = b67_shmx_read16(wl, 0x0020) * 2 +
	       (wl->ac.ucode_patch == B67_AC_UCODE_PATCH_16 ? 0x200 : 0x100);
	b67_shmx_read16(wl, word);
	b67_shmx_write16(wl, word, c->shm_0384);
	b67_phy_ac_tbl_unlock(wl);
}

/* What only a switch has at its end: words of the microcode */
static void b67_phy_ac_switch_shm_words(struct b67_wl *wl,
					const struct b67_phy_ac_tune *t)
{
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0394, 0x000f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0396, 0x000f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0098, b67_phy_ac_shm_0098(t));
	b67_shm_write16(wl, B67_SHM_SHARED, 0x00a4, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x00b4, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x00d6, 0x0000);
}


static void b67_phy_ac_up_shm(struct b67_wl *wl, bool g)
{
	const u16 rate_6 = b67_shm_read16(wl, B67_SHM_SHARED,
					  B67_PHY_AC_OFDM(0x0b));
	const u16 rate_12 = b67_shm_read16(wl, B67_SHM_SHARED,
					   B67_PHY_AC_OFDM(0x0a));
	const u16 rate_24 = b67_shm_read16(wl, B67_SHM_SHARED,
					   B67_PHY_AC_OFDM(0x09));
	u16 cck[4] = {};

	if (g) {
		cck[0] = b67_shm_read16(wl, B67_SHM_SHARED,
					B67_PHY_AC_CCK(0x0a));
		cck[1] = b67_shm_read16(wl, B67_SHM_SHARED,
					B67_PHY_AC_CCK(0x04));
		cck[2] = b67_shm_read16(wl, B67_SHM_SHARED,
					B67_PHY_AC_CCK(0x07));
		cck[3] = b67_shm_read16(wl, B67_SHM_SHARED,
					B67_PHY_AC_CCK(0x0e));
	}

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0074, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0082, 0x2710);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x00ba, 0xffff);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x003c, 0x000a);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0394, 0x000f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0396, 0x000f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0098, g ? 0x03c4 : 0x03c5);
	/*
	 * The basic rate that answers each rate, in the order of the rates:
	 * on 2.4 GHz each CCK rate answers with itself (trace A)
	 */
	if (g) {
		b67_shm_write16(wl, B67_SHM_SHARED, 0x0234, cck[0]);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x0228, cck[1]);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x022e, cck[2]);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f6, rate_6);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fe, rate_6);
	if (g)
		b67_shm_write16(wl, B67_SHM_SHARED, 0x023c, cck[3]);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f4, rate_12);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fc, rate_12);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f2, rate_24);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fa, rate_24);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f0, rate_24);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f8, rate_24);
	b67_read16(wl, 0x688);
	b67_write16(wl, 0x688, 0x0f07);
}

/*
 * Of a meaning not known, by the width. The firmware writes them after the
 * MAC's enable in an up, before it in a switch.
 */
static void b67_phy_ac_shm_width(struct b67_wl *wl,
				 const struct b67_phy_ac_tune *t)
{
	const u16 val = t->rc2 ? 0xffff : t->mhz == 40 ? 0x0303 : 0x0f0f;

	b67_shm_write16(wl, B67_SHM_SHARED, 0x005a, val);
	b67_write16(wl, 0x6c6, val);
}

/* From the overrides back to the microcode's words */
static void b67_phy_ac_chanspec_end(struct b67_wl *wl,
				    struct b67_phy_ac_tune *t)
{
	b67_phy_ac_chanspec_restore(wl, t);
	if (!t->sw)
		b67_phy_ac_up_regs(wl);
	b67_phy_ac_txpwrctrl_setup(wl, t);
	b67_phy_ac_txpwrctrl_on(wl);
	if (t->sw || t->changed)
		b67_phy_ac_tab30_load(wl, t);
	if (t->sw)
		b67_phy_ac_switch_shm_words(wl, t);
	b67_phy_ac_shm_rates(wl);
	if (!t->sw)
		b67_phy_ac_up_shm(wl, t->is_2g);
	b67_phy_ac_shm_width(wl, t);
	if (t->sw)
		b67_phy_rewrite(wl, 0x0042);
	b67_phy_ac_mac_check(wl);
}

/*
 * An up's init and a switch, one sequence: what only one of them does is in
 * its own branch of each phase
 */
static int b67_phy_ac_tune(struct b67_wl *wl, struct b67_phy_ac_tune *t)
{
	unsigned int timeouts = wl->ac.timeouts;

	if (!t->sw)
		b67_phy_ac_init(wl);
	b67_phy_ac_chanspec_begin(wl, t);
	b67_phy_ac_radio_tune(wl, t);
	b67_phy_ac_chan_setup(wl, t);
	b67_phy_ac_gain_tables(wl, t);
	b67_phy_ac_agc(wl, t);
	b67_phy_ac_tx_setup(wl, t);
	b67_phy_ac_rx_on(wl);
	b67_phy_ac_chanspec_end(wl, t);

	return wl->ac.timeouts == timeouts ? 0 : -ETIMEDOUT;
}

/* The row of @chanspec, whose primary channel is the lowest one in a row */
static const struct b67_phy_ac_chan *b67_phy_ac_find(u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < b67_phy_ac_n_chans; i++)
		if (b67_phy_ac_chans[i].chanspec ==
		    (chanspec & ~B67_CHANSPEC_SB))
			return &b67_phy_ac_chans[i];
	for (i = 0; i < ARRAY_SIZE(b67_phy_ac_chans_dfs40); i++)
		if (b67_phy_ac_chans_dfs40[i].chanspec ==
		    (chanspec & ~B67_CHANSPEC_SB))
			return &b67_phy_ac_chans_dfs40[i];
	return NULL;
}

/*
 * The 2.4 GHz row of @chanspec: rows of 1 to 13, and of the centres 3 to 11
 * at 40 MHz. Both sidebands of a centre have one row.
 */
static const struct b67_ac_chan_2g *b67_phy_ac_find_2g(u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_ac_chans_2g); i++)
		if (b67_ac_chans_2g[i].chanspec ==
		    (chanspec & ~B67_CHANSPEC_SB))
			return &b67_ac_chans_2g[i];
	return NULL;
}

/*
 * Whether the PHY has the rows of @chanspec, at 160 MHz of both halves. There
 * only a primary channel in the lower half: the traces have 36 and 44, and
 * B67_PHY_AC_SUBBAND_PRIMARY has two bits.
 */
bool b67_phy_ac_chanspec_known(u16 chanspec)
{
	if (b67_chanspec_2g(chanspec))
		return b67_phy_ac_find_2g(chanspec);
	if (b67_phy_ac_160(chanspec))
		return FIELD_GET(B67_CHANSPEC_SB, chanspec) < 4 &&
		       b67_phy_ac_chanspec_known(b67_phy_ac_half(chanspec, 0)) &&
		       b67_phy_ac_chanspec_known(b67_phy_ac_half(chanspec, 1));
	return b67_phy_ac_find(chanspec) &&
	       b67_radio_20693_find(chanspec & ~B67_CHANSPEC_SB);
}

static int b67_phy_ac_program(struct b67_wl *wl, u16 chanspec, bool sw)
{
	const bool w160 = b67_phy_ac_160(chanspec);
	/* The rows' chanspec: at 160 MHz that of the lower 80 MHz */
	const u16 cs = w160 ? b67_phy_ac_half(chanspec, 0) : chanspec;
	struct b67_phy_ac_tune t = {
		.bw = &b67_phy_ac_bws[b67_chanspec_bw(cs)],
		.rbw = b67_radio_20693_bw(cs),
		.freq = b67_phy_ac_freq(cs),
		.mhz = 20 << b67_chanspec_bw(cs),
		.is_2g = b67_chanspec_2g(chanspec),
		.chanspec = chanspec,
		.sw = sw,
		.width = !sw || w160 != b67_phy_ac_160(wl->ac.chanspec),
		.changed = chanspec != wl->ac.chanspec,
	};
	int err;

	if (t.is_2g) {
		t.g = b67_phy_ac_find_2g(chanspec);
		t.bw2g = &b67_ac_bws_2g[b67_chanspec_bw(chanspec)];
		if (!t.g)
			return -EINVAL;
	} else {
		t.c = b67_phy_ac_find(cs);
		t.rc = b67_radio_20693_find(cs & ~B67_CHANSPEC_SB);
		if (!t.c || !t.rc)
			return -EINVAL;
		if (w160) {
			t.freq2 = b67_phy_ac_freq(b67_phy_ac_half(chanspec, 1));
			t.rc2 = b67_radio_20693_find(b67_phy_ac_half(chanspec, 1));
			if (!t.rc2)
				return -EINVAL;
		}
	}
	wl->ac.band_2g = t.is_2g;
	wl->ac.was_160 = w160 || (sw && wl->ac.was_160);
	err = b67_phy_ac_tune(wl, &t);
	if (!err)
		wl->ac.chanspec = chanspec;
	return err;
}

static int b67_phy_ac_tuned(struct b67_wl *wl, int err)
{
	if (err)
		wl->state &= ~B67_STATE_TUNED;
	else
		wl->state |= B67_STATE_TUNED;
	return err;
}

/*
 * With the MAC initialised and suspended. The firmware has no init at 160 MHz,
 * but one at 20 MHz and a switch: so does this, from the primary channel.
 */
int b67_phy_ac_init_chanspec(struct b67_wl *wl, u16 chanspec)
{
	const bool w160 = b67_phy_ac_160(chanspec);
	int err;

	B67_REQUIRE_RET(wl, B67_STATE_UCODE, B67_STATE_MAC_EN, -EIO);
	err = b67_phy_ac_program(wl, w160 ? b67_phy_ac_primary(chanspec) :
				 chanspec, false);
	if (!err && w160)
		err = b67_phy_ac_program(wl, chanspec, true);
	if (!err && w160 && b67_phy_ac_radar_known(chanspec))
		b67_phy_ac_radar_160(wl);
	return b67_phy_ac_tuned(wl, err);
}

/*
 * Between two chanspecs of 20 MHz of one band, or from 20 to 160 MHz and
 * back, the MAC suspended: the only switches the captures have
 */
int b67_phy_ac_switch_chanspec(struct b67_wl *wl, u16 chanspec)
{
	const bool w160 = b67_phy_ac_160(chanspec);
	const bool was160 = b67_phy_ac_160(wl->ac.chanspec);

	B67_REQUIRE_RET(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN, -EIO);
	if (!wl->ac.chanspec || (w160 && was160) ||
	    (b67_chanspec_bw(chanspec) && !w160) ||
	    (b67_chanspec_bw(wl->ac.chanspec) && !was160) ||
	    b67_chanspec_2g(chanspec) != b67_chanspec_2g(wl->ac.chanspec))
		return -EOPNOTSUPP;
	/* Only a reset takes channel 13's filter away */
	if (wl->ac.chanspec == B67_PHY_AC_CHANSPEC_13)
		return -EOPNOTSUPP;
	return b67_phy_ac_tuned(wl, b67_phy_ac_program(wl, chanspec, true));
}

/*
 * The highest power of one RF core by the board's data, in 0.25 dBm, 0 without
 * it: the least of the cores, 1.5 dB less as b43 has it on the AC-PHY. On 2.4
 * GHz that of maxp2ga (inference: as on 5 GHz).
 */
static int b67_phy_ac_board_power(struct b67_wl *wl, u16 chanspec)
{
	const unsigned int sb = b67_phy_ac_subband(chanspec);
	const struct ssbn_sprom_core_pwr_info *board;
	unsigned int core;
	int power = 0;
	int maxp;

	for (core = 0; core < B67_PHY_AC_CORES; core++) {
		board = b67_phy_ac_board(wl, core);
		if (!board)
			return 0;
		maxp = b67_chanspec_2g(chanspec) ? board->maxp2ga :
						   board->maxp5ga[sb];
		if (maxp <= 6)
			return 0;
		if (!power || maxp - 6 < power)
			power = maxp - 6;
	}
	return power;
}

/*
 * That of the rates with the modulation and coding @class (b43's
 * b43_ppr_load_sprom_r11()): BPSK and QPSK, 16-QAM 1/2 and 3/4, 64-QAM 2/3,
 * 3/4 and 5/6, 256-QAM 3/4 and 5/6, in frames of the width @bw. The board's
 * data has the offset of each class in 0.5 dB; the two highest sub-bands take
 * those of the third one, as struct ssbn_sprom has no others. It is not above
 * the chanspec's row's, the powers tested. Without the board's data they are
 * the row's, from bit 3 on. The captures have none of the last three classes,
 * which get 64-QAM 3/4's.
 */
static int b67_phy_ac_class_power(struct b67_wl *wl, u16 chanspec,
				  unsigned int bw, unsigned int class)
{
	const struct b67_phy_ac_chan *c = b67_phy_ac_find(chanspec);
	const unsigned int sb = b67_phy_ac_subband(chanspec);
	const int board = b67_phy_ac_board_power(wl, chanspec);
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;
	const u32 po[][3] = {
		{ sprom->mcsbw205glpo, sprom->mcsbw405glpo, sprom->mcsbw805glpo },
		{ sprom->mcsbw205gmpo, sprom->mcsbw405gmpo, sprom->mcsbw805gmpo },
		{ sprom->mcsbw205ghpo, sprom->mcsbw405ghpo, sprom->mcsbw805ghpo },
	};
	const u16 row[] = {
		c->shm_056e, c->shm_05c6, c->shm_05dc, c->shm_05f2, c->shm_0608,
	};
	const int power = c->phy_0646 - (row[min(class, 4)] >> 2);

	if (board)
		return min(power,
			   board - (int)(po[min(sb, 2)][bw] >> 4 * class & 0xf) * 2);
	return power;
}

/*
 * That of the chanspec programmed: at 160 MHz the lower one of its two halves,
 * as each core has one target. A 160 MHz frame has the offset of an 80 MHz
 * one: the boards seen have the same (mcsbw1605g*po of the RT-AC86U).
 */
static int b67_phy_ac_chan_class_power(struct b67_wl *wl, unsigned int bw,
				       unsigned int class)
{
	const u16 cs = wl->ac.chanspec;

	bw = min(bw, 2);
	if (!b67_phy_ac_160(cs))
		return b67_phy_ac_class_power(wl, cs, bw, class);
	return min(b67_phy_ac_class_power(wl, b67_phy_ac_half(cs, 0), bw, class),
		   b67_phy_ac_class_power(wl, b67_phy_ac_half(cs, 1), bw, class));
}

/*
 * On 2.4 GHz, that of the rates of @class at 20 or 40 MHz by the board's
 * data, as b67_phy_ac_class_power(), at most B67_PHY_AC_TPC_TARGET_MAX_2G
 */
static int b67_phy_ac_class_power_2g(struct b67_wl *wl, unsigned int bw,
				     unsigned int class)
{
	const int board = b67_phy_ac_board_power(wl, wl->ac.chanspec);
	const struct ssbn_sprom *sprom = &wl->core->bus->sprom;
	const u32 po[B67_PHY_AC_BWS] = {
		sprom->mcsbw202gpo, sprom->mcsbw402gpo,
	};

	if (!board)
		return B67_PHY_AC_TPC_TARGET_MAX_2G;
	return min(B67_PHY_AC_TPC_TARGET_MAX_2G,
		   board - (int)(po[bw] >> 4 * class & 0xf) * 2);
}

/*
 * About 13 dB under the entry where the AP-344's radio 0 has 2 dBm a core
 * (0x47 to 0x4b)
 */
#define B67_PHY_AC_TXGAIN_HOLD	0x60

/*
 * Whether each TX power loop has a TSSI. Without one a loop estimates 0 for
 * every frame and ends at entry 0 of the gains, the highest, whatever its
 * target is: radio 1 of the AP-344 on 5 GHz.
 */
bool b67_phy_ac_tpc_check(struct b67_wl *wl)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AC_CORES; core++)
		if (b67_phy_ac_rxchain(wl) & BIT(core) &&
		    b67_phy_read(wl, B67_PHY_AC_TPC_EST +
				 core * B67_PHY_AC_CORE_STRIDE) ==
		    B67_PHY_AC_TPC_EST_VALID)
			wl->ac.tpc_lost = true;
	return !wl->ac.tpc_lost;
}

/*
 * After a loop without a TSSI: the loops off and a low gain, in place of what
 * an init, a switch or a calibration set. With the MAC suspended or off.
 */
void b67_phy_ac_tpc_hold(struct b67_wl *wl)
{
	unsigned int core;

	if (!wl->ac.tpc_lost)
		return;
	b67_phy_clear(wl, B67_PHY_AC_TPC, B67_PHY_AC_TPC_ON);
	b67_phy_ac_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AC_CORES; core++)
		b67_phy_ac_txgain_load(wl, core, B67_PHY_AC_TXGAIN_HOLD);
	b67_phy_ac_tbl_unlock(wl);
}

/*
 * The TX power, @dbm of all RF cores together, 6 dB over each one's. A rate
 * gets @dbm or the power of its class, whichever is lower, as an offset under
 * the target, which is the highest one. As the firmware, which writes the
 * target and the offsets again for a new limit (read on a BCM43465 at 2 to 12
 * dBm, where its target was four times the dBm of one core). With the MAC
 * suspended.
 */
void b67_phy_ac_set_power(struct b67_wl *wl, int dbm)
{
	/* 6 to 54 Mbit/s, as b67_phy_ac_shm_rates() */
	static const u16 direct[B67_PHY_AC_OFDM_RATES] = {
		B67_PHY_AC_OFDM(0x0b), B67_PHY_AC_OFDM(0x0f),
		B67_PHY_AC_OFDM(0x0a), B67_PHY_AC_OFDM(0x0e),
		B67_PHY_AC_OFDM(0x09), B67_PHY_AC_OFDM(0x0d),
		B67_PHY_AC_OFDM(0x08), B67_PHY_AC_OFDM(0x0c),
	};
	static const u8 ofdm[B67_PHY_AC_OFDM_RATES] = { 0, 0, 0, 0, 1, 2, 3, 4 };
	static const u8 mcs[B67_PHY_AC_MCS] = { 0, 0, 0, 1, 2, 3, 4, 5, 6, 7 };
	const int max = max((dbm - 6) * 4, B67_PHY_AC_TPC_TARGET_MIN);
	int power[B67_PHY_AC_BWS][B67_PHY_AC_CLASSES], target = 0;
	unsigned int bw, i;
	u16 co;

	B67_REQUIRE(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN);
	for (bw = 0; bw < B67_PHY_AC_BWS; bw++) {
		for (i = 0; i < B67_PHY_AC_CLASSES; i++) {
			/*
			 * Over 8 dBm a core the firmware turns cores off on
			 * 2.4 GHz (shm 0x0394 in trace D), which b67 does not
			 * do
			 */
			if (wl->ac.band_2g)
				power[bw][i] =
					clamp(b67_phy_ac_class_power_2g(wl, bw, i),
					      B67_PHY_AC_TPC_TARGET_MIN, max);
			else
				power[bw][i] =
					clamp(b67_phy_ac_chan_class_power(wl, bw, i),
					      B67_PHY_AC_TPC_TARGET_MIN, max);
			target = max(target, power[bw][i]);
		}
	}
	for_each_core(co)
		b67_phy_rmw(wl, B67_PHY_AC_TPC_TARGET + co,
			    B67_PHY_AC_TPC_TARGET_POWER, target);
	/* An offset is in 0.5 dB from bit 3 on */
	for (bw = 0; bw < B67_PHY_AC_BWS; bw++)
		for (i = 0; i < B67_PHY_AC_MCS; i++)
			wl->ac.mcs_po[bw][i] = (target - power[bw][mcs[i]]) / 2 << 3;
	for (i = 0; i < B67_PHY_AC_OFDM_RATES; i++) {
		wl->ac.rate_po[i] = (target - power[0][ofdm[i]]) / 2 << 3;
		b67_phy_ac_rate_word(wl, direct[i], B67_PHY_AC_RATE_PO,
				     wl->ac.rate_po[i]);
	}
	b67_phy_ac_tpc_hold(wl);
}

/*
 * After b67_phy_ac_set_power(): each TX power loop starts from the index of an
 * init, or a lower gain for a lower target. The first frames go out at the
 * index before the loop has seen one. An index is about 0.5 dB.
 */
void b67_phy_ac_tpc_start_target(struct b67_wl *wl)
{
	int target;
	u16 co;

	if (wl->ac.band_2g)
		return;
	target = b67_phy_read(wl, B67_PHY_AC_TPC_TARGET) &
		 B67_PHY_AC_TPC_TARGET_POWER;
	for_each_core(co)
		b67_phy_rmw(wl, B67_PHY_AC_TPC_START + co,
			    B67_PHY_AC_TPC_START_SET |
			    B67_PHY_AC_TPC_START_INDEX,
			    B67_PHY_AC_TPC_START_SET |
			    (B67_PHY_AC_TPC_START_INIT +
			     max(B67_PHY_AC_TPC_START_LEVEL - target, 0) / 2));
}
