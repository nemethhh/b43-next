// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The low MAC of b67's 802.11 cores: the steps that every revision has, on
 * its struct b67_lmac_rev, and those of rev 65, the BCM4366c0's, in its
 * firmware's order (test/b67_phy_ac, macup and macen): the DMA engines
 * stopped, the clocks, the microcode on both PSMs, the tables cleared,
 * initvals, the core's init with its queue tables and DMA rings, bsinitvals,
 * and the MAC's enable after the PHY's init.
 *
 * Not here: the firmware writes in shared memory 0x1824 to 0x190e its own
 * state (addresses in its RAM), which no host has.
 */

#include <linux/bitfield.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>

#include "b67.h"
#include "lmac.h"
#include "dma.h"
#include "main.h"
#include "rx.h"

#define B67_LMAC_EXTRES_POLLS		1000
#define  B67_LMAC_EXTRES_REQ		0x0300	/* Of BCMN_CLKCTLST */

/* The MAC's capabilities, which the microcode is given */
#define B67_MMIO_HWCAP			0x15C
#define B67_SHM_SH_HWCAP		0x00C0	/* Two halfwords */

/* Rev 65's own registers, by their offsets where the meaning is not known */
#define B67_MMIO65_UNK_406		0x406
#define B67_MMIO65_UNK_42C		0x42C
#define B67_MMIO65_UNK_42E		0x42E
#define B67_MMIO65_UNK_43A		0x43A
#define B67_MMIO65_UNK_43C		0x43C
#define B67_MMIO65_UNK_62E		0x62E
#define B67_MMIO65_UNK_630		0x630
#define B67_MMIO65_PWRUP_DLY		0x6A8	/* As rev 130's B67_MMIO_PWRUP_DLY */
#define B67_MMIO65_UNK_800		0x800
#define B67_MMIO65_UNK_B48		0xB48
#define B67_MMIO65_UNK_B4A		0xB4A
#define  B67_IFSCTL65_UNK_4		0x0004

/*
 * The queue tables, as rev 130's B67_MMIO_QT_* at other registers: an
 * entry's selector, its four registers and its commit; the commands from
 * 0x530, the start at 0x540
 */
#define B67_MMIO65_QT_CMD		0x530
#define  B67_QT65_CMD_GO		0x0007
#define B67_MMIO65_QT_READY		0x540
#define B67_MMIO65_QT_UNK_542		0x542
#define B67_MMIO65_QT_COMMIT		0x548
#define  B67_QT65_COMMIT_SEL		0x0010
#define B67_MMIO65_QT_UNK_54A		0x54A
#define B67_MMIO65_QT_UNK_54C		0x54C
#define B67_MMIO65_QT_UNK_520		0x520
#define B67_MMIO65_QT_UNK_54E		0x54E
#define B67_MMIO65_QT_UNK_550		0x550
#define B67_MMIO65_QT_UNK_B00		0xB00
#define B67_MMIO65_QT_UNK_B04		0xB04
#define B67_MMIO65_QT_UNK_B30		0xB30

/* The control of a transmit or AQM engine, then its bits that start it */
#define B67_DMA65_TX_CTL		0x07740300
#define  B67_DMA65_TX_ON		(B67_DMA64_TXENABLE | \
					 B67_DMA64_TXPARITYDISABLE)

#define B67_SHM65_SH_UNK_092		0x0092
#define B67_SHM65_SH_UNK_036		0x0036
#define B67_SHM65_SH_UNK_038		0x0038
#define B67_SHM65_SH_UNK_107C		0x107C
#define B67_SHM65_SH_UNK_107E		0x107E
#define B67_SHM65_SH_X_UNK_016		0x0016

static const struct b67_lmac_rev *b67_lmac_rev(struct b67_wl *wl)
{
	return wl->chip->lmac;
}

/* The check of B67_REQUIRE(): true when @func must return */
bool b67_require_failed(struct b67_wl *wl, u16 want, u16 forbid,
			const char *func)
{
	u16 st = wl->state;

	if (st & B67_STATE_FAULTED)
		return true;
	if ((st & want) == want && !(st & forbid))
		return false;
	dev_err(&wl->core->dev, "%s: precondition failed: state 0x%04x, want 0x%04x, forbid 0x%04x\n",
		func, st, want, forbid);
	wl->state |= B67_STATE_FAULTED;
	return true;
}

/* Every FIFO's engines stopped: transmit, AQM and receive 0 */
static void b67_lmac_dma_reset(struct b67_wl *wl)
{
	const struct b67_lmac_rev *rev = b67_lmac_rev(wl);
	unsigned int i;

	for (i = 0; i < rev->n_tx_fifos; i++) {
		b67_write32(wl, B67_MMIO_INDQSEL, rev->tx_fifos[i]);
		b67_write32(wl, B67_MMIO_XMT + B67_DMA64_TXCTL, 0);
		b67_write32(wl, B67_MMIO_INDQSEL, rev->tx_fifos[i]);
		b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXCTL, 0);
		b67_read32(wl, B67_MMIO_AQM + B67_DMA64_TXSTATUS);
	}
	b67_write32(wl, B67_MMIO_RCV(0) + B67_DMA64_RXCTL, 0);
	b67_read32(wl, B67_MMIO_RCV(0) + B67_DMA64_RXSTATUS);
}

static void b67_lmac_dma_on(struct b67_wl *wl, u16 ctl)
{
	b67_write32(wl, ctl, b67_read32(wl, ctl) | B67_DMA65_TX_ON);
}

/* Each FIFO's transmit ring, then its AQM ring, empty, then receive's */
static void b67_lmac_dma_rings(struct b67_wl *wl,
			       const struct b67_lmac_rings *rings)
{
	const struct b67_lmac_rev *rev = b67_lmac_rev(wl);
	unsigned int i;
	u16 rcv;

	for (i = 0; i < rev->n_tx_fifos; i++) {
		b67_write32(wl, B67_MMIO_INDQSEL, rev->tx_fifos[i]);
		b67_read32(wl, B67_MMIO_XMT + B67_DMA64_TXCTL);
		b67_write32(wl, B67_MMIO_XMT + B67_DMA64_TXCTL, B67_DMA65_TX_CTL);
		b67_write32(wl, B67_MMIO_XMT + B67_DMA64_TXRINGLO,
			    lower_32_bits(rings->tx[i]));
		b67_write32(wl, B67_MMIO_XMT + B67_DMA64_TXRINGHI,
			    upper_32_bits(rings->tx[i]));
		b67_lmac_dma_on(wl, B67_MMIO_XMT + B67_DMA64_TXCTL);
	}
	b67_write16(wl, B67_MMIO65_UNK_800, 1);

	for (i = 0; i < rev->n_tx_fifos; i++) {
		b67_write32(wl, B67_MMIO_INDQSEL, rev->tx_fifos[i]);
		b67_read32(wl, B67_MMIO_AQM + B67_DMA64_TXCTL);
		b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXCTL, B67_DMA65_TX_CTL);
		b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXRINGLO,
			    lower_32_bits(rings->aqm[i]));
		b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXRINGHI,
			    upper_32_bits(rings->aqm[i]));
		b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXINDEX,
			    b67_read32(wl, B67_MMIO_AQM + B67_DMA64_TXRINGLO) &
			    0xFFFF);
		b67_read32(wl, B67_MMIO_AQM + B67_DMA64_TXERROR);
		b67_lmac_dma_on(wl, B67_MMIO_AQM + B67_DMA64_TXCTL);
	}

	for (i = 0; i < rev->n_rx_fifos; i++) {
		rcv = B67_MMIO_RCV(i);
		b67_write32(wl, B67_MMIO_INDQSEL, i);
		b67_write32(wl, rcv + B67_DMA64_RXRINGLO,
			    lower_32_bits(rings->rx[i]));
		b67_write32(wl, rcv + B67_DMA64_RXRINGHI,
			    upper_32_bits(rings->rx[i]));
		b67_read32(wl, rcv + B67_DMA64_RXCTL);
		b67_write32(wl, rcv + B67_DMA64_RXCTL, rev->rx_ctl[i]);
		b67_write32(wl, rcv + B67_DMA64_RXINDEX,
			    lower_32_bits(rings->rx_last[i]));
	}
}

/*
 * The main PSM suspended and enabled again around a calibration or a
 * switch, as rev 65's firmware: MACCTL's AWAKE stays on (rev 130's
 * b67_mac_resume() clears it without frames to send)
 */
int b67_lmac_suspend(struct b67_wl *wl)
{
	if (wl->mac_held)
		return 0;
	B67_REQUIRE_RET(wl, B67_STATE_MAC_EN, 0, -EIO);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_ENABLED, 0);
	wl->state &= ~B67_STATE_MAC_EN;
	return b67_wait_suspended(wl, B67_MMIO_GEN_IRQ_REASON, "PSM");
}

void b67_lmac_resume(struct b67_wl *wl)
{
	if (wl->mac_held)
		return;
	B67_REQUIRE(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_ENABLED);
	wl->state |= B67_STATE_MAC_EN;
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
	b67_read32(wl, B67_MMIO_MACCTL);
	b67_read32(wl, B67_MMIO_GEN_IRQ_REASON);
}

/* For the down: the DMA engines stopped and the PSMs held, as at the up */
void b67_lmac_stop(struct b67_wl *wl)
{
	wl->state &= ~(B67_STATE_RUNNING | B67_STATE_MAC_EN);
	b67_lmac_dma_reset(wl);
	b67_lmac_rev(wl)->hold(wl);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL, B67_MACCTL_IHR_ENABLED);
}

int b67_lmac_reset(struct b67_wl *wl)
{
	B67_REQUIRE_RET(wl, B67_STATE_CLOCKED, B67_STATE_MAC_EN, -EIO);
	wl->state &= ~B67_STATE_RUNNING;
	return b67_lmac_rev(wl)->reset(wl);
}

/*
 * Both PSMs from where the upload left them, the main one first, each
 * ready when it reports itself suspended, which is read once more: rev
 * 130's b67_psm_start() without the jump to 0
 */
static int b67_lmac_psm_start(struct b67_wl *wl)
{
	int err;

	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, ~0);
	b67_write32(wl, B67_MMIO_MACCTL, B67_MACCTL_AWAKE | B67_MACCTL_INFRA |
		    B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_RUN);
	err = b67_wait_suspended(wl, B67_MMIO_GEN_IRQ_REASON, "PSM");
	if (err)
		return err;
	b67_read32(wl, B67_MMIO_GEN_IRQ_REASON);

	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, ~0);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL,
		    B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_RUN);
	err = b67_wait_suspended(wl, B67_MMIO_PSMX_IRQ_REASON, "PSM-X");
	if (!err)
		b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON);
	return err;
}

/* The address match table, each entry read before, and the PMQ's */
static void b67_lmac_clear_tables(struct b67_wl *wl)
{
	const struct b67_lmac_rev *rev = b67_lmac_rev(wl);
	unsigned int i;

	for (i = 0; i < rev->amt_entries; i++) {
		b67_shm_read32(wl, B67_SHM_RCMTA, i * 2);
		b67_shm_read32(wl, B67_SHM_RCMTA, i * 2 + 1);
		b67_shm_write32(wl, B67_SHM_RCMTA, i * 2, 0);
		b67_shm_write32(wl, B67_SHM_RCMTA, i * 2 + 1, 0);
	}
	b67_shm_control_word(wl, B67_SHM_PMQ_STA | B67_SHM_AUTOINC_RW, 0);
	b67_read32(wl, B67_MMIO_SHM_CONTROL);
	for (i = 0; i < rev->pmq_sta_words; i++)
		b67_write32(wl, B67_MMIO_SHM_DATA, 0);
}

/* Until @val, then once more */
static int b67_lmac_poll16(struct b67_wl *wl, u16 reg, u16 mask, u16 val)
{
	unsigned int i;

	for (i = 0; i < B67_QT_POLLS; i++) {
		if ((b67_read16(wl, reg) & mask) == val) {
			b67_read16(wl, reg);
			return 0;
		}
	}
	dev_err(&wl->core->dev, "0x%03x not 0x%04x\n", reg, val);
	return -ETIMEDOUT;
}

static int b67_lmac_qt_ready(struct b67_wl *wl)
{
	u16 reg = b67_lmac_rev(wl)->qt_ready;

	b67_write16(wl, reg, B67_QT_READY_START);
	return b67_lmac_poll16(wl, reg, 0xFFFF, B67_QT_READY_DONE);
}

/* Each entry with the two after it, as far as there are */
static int b67_lmac_qt_cmds(struct b67_wl *wl)
{
	const struct b67_lmac_rev *rev = b67_lmac_rev(wl);
	u16 cmd = rev->qt_cmd;
	unsigned int i;
	int err;

	for (i = 0; i < B67_QT_ENTRIES; i++) {
		b67_write16(wl, cmd + 4, i);
		b67_write16(wl, cmd + 6,
			    min_t(unsigned int, i + 2, B67_QT_ENTRIES - 1));
		b67_write16(wl, cmd + 2,
			    min_t(unsigned int, 3, B67_QT_ENTRIES - i));
		b67_write16(wl, cmd, B67_QT_CMD_BUSY |
			    FIELD_PREP(B67_QT_CMD_ENTRY, i) | rev->qt_cmd_go);
		err = b67_lmac_poll16(wl, cmd, B67_QT_CMD_BUSY, 0);
		if (err)
			return err;
	}
	return 0;
}

/* With the microcode uploaded: both PSMs and the core's init */
int b67_lmac_init(struct b67_wl *wl, const struct b67_lmac_rings *rings)
{
	u32 keep;
	int err;

	B67_REQUIRE_RET(wl, B67_STATE_CLOCKED,
			B67_STATE_UCODE | B67_STATE_MAC_EN, -EIO);
	err = b67_lmac_psm_start(wl);
	if (err)
		return err;

	b67_lmac_clear_tables(wl);
	keep = b67_shm_read_halves(wl, B67_SHM_SCRATCH, B67_SHM_SC_KEEP);
	b67_write_initvals_rev(wl, wl->fw[B67_FW_INITVALS],
			       B67_SHM_SH_WLCOREREV);
	b67_write_initvals_rev(wl, wl->fw[B67_FW_INITVALSX],
			       B67_SHM_SH_X_WLCOREREV);
	err = b67_lmac_rev(wl)->coreinit(wl, keep, rings);
	if (err)
		return err;
	b67_write_bsinitvals(wl, wl->fw[B67_FW_BSINITVALS]);
	wl->state |= B67_STATE_UCODE;
	return 0;
}

/* The core's reset, the microcode on both PSMs and the core's init */
int b67_lmac_up(struct b67_wl *wl, const struct b67_lmac_rings *rings)
{
	int err;

	err = b67_lmac_reset(wl);
	if (!err)
		err = b67_upload_ucode(wl, B67_SHM_UCODE,
				       wl->fw[B67_FW_UCODE]);
	if (!err)
		err = b67_upload_ucode(wl, B67_SHM_UCODE_X,
				       wl->fw[B67_FW_UCODEX]);
	return err ? err : b67_lmac_init(wl, rings);
}

/*
 * After the PHY's init: interframe space bit 2 on, then each PSM's MAC
 * enabled and its suspension acknowledged, read back; 0x3dc as rev 130's
 * (b67_mac_enable())
 */
void b67_lmac_enable(struct b67_wl *wl)
{
	B67_REQUIRE(wl, B67_STATE_RUNNING, B67_STATE_MAC_EN);
	wl->state |= B67_STATE_MAC_EN;
	b67_write16(wl, B67_MMIO_IFSCTL,
		    b67_read16(wl, B67_MMIO_IFSCTL) | B67_IFSCTL65_UNK_4);
	b67_write32(wl, B67_MMIO_MACCTL,
		    b67_read32(wl, B67_MMIO_MACCTL) | B67_MACCTL_ENABLED);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
	b67_read32(wl, B67_MMIO_MACCTL);
	b67_read32(wl, B67_MMIO_GEN_IRQ_REASON);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL,
		    b67_read32(wl, B67_MMIO_PSMX_MACCTL) | B67_MACCTL_ENABLED);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
	b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON);
	b67_read32(wl, B67_MMIO_MACCTL);
	b67_write32(wl, B67_MMIO_UNK_3DC, 10000000);
}

/* Rev 65 */

static void b67_lmac65_hold(struct b67_wl *wl)
{
	b67_write32(wl, B67_MMIO_MACCTL, B67_MACCTL_IHR_ENABLED);
	b67_write16(wl, B67_MMIO65_UNK_B48, 0x0002);
	b67_write16(wl, B67_MMIO65_UNK_B4A, 0x4000);
	b67_write32(wl, B67_MMIO_MACCTL,
		    B67_MACCTL_AWAKE | B67_MACCTL_IHR_ENABLED);
}

/*
 * The HT clock forced and the core's external resources requested, until
 * they are all up: the clock control and status, read once more
 */
static int b67_lmac65_extres(struct b67_wl *wl, u32 *clk)
{
	unsigned int i;
	u32 v;

	b67_lmac65_hold(wl);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL, B67_MACCTL_IHR_ENABLED);
	v = bcmn_read32(wl->core, BCMN_CLKCTLST);
	bcmn_write32(wl->core, BCMN_CLKCTLST, v | BCMN_CLKCTLST_FORCEHT);
	bcmn_read32(wl->core, BCMN_CLKCTLST);
	b67_write16(wl, B67_MMIO_PHY0, 0);
	v = bcmn_read32(wl->core, BCMN_CLKCTLST);
	bcmn_write32(wl->core, BCMN_CLKCTLST, v | B67_LMAC_EXTRES_REQ);
	bcmn_read32(wl->core, BCMN_CLKCTLST);
	for (i = 0; i < B67_LMAC_EXTRES_POLLS; i++) {
		v = bcmn_read32(wl->core, BCMN_CLKCTLST);
		if ((v & BCMN_CLKCTLST_EXTRESST) == BCMN_CLKCTLST_EXTRESST) {
			*clk = bcmn_read32(wl->core, BCMN_CLKCTLST);
			return 0;
		}
	}
	dev_err(&wl->core->dev, "external resources not up: 0x%08x\n", v);
	return -ETIMEDOUT;
}

/*
 * The core's reset before the microcode's upload, as the firmware's: the
 * DMA engines stopped twice, each time with the clocks and the external
 * resources up, then the request dropped and the main PSM to jump to 0
 */
static int b67_lmac65_reset(struct b67_wl *wl)
{
	u32 clk;
	int err;

	b67_write16(wl, B67_MMIO_PHY0, 0x00f4);
	clk = bcmn_read32(wl->core, BCMN_CLKCTLST);
	bcmn_write32(wl->core, BCMN_CLKCTLST, clk | BCMN_CLKCTLST_FORCEHT);
	bcmn_read32(wl->core, BCMN_CLKCTLST);
	b67_lmac65_hold(wl);
	b67_read32(wl, B67_MMIO_PHY_DEBUG);
	b67_lmac_dma_reset(wl);
	err = b67_lmac65_extres(wl, &clk);
	if (err)
		return err;
	b67_read32(wl, B67_MMIO_MACCTL);
	b67_lmac_dma_reset(wl);
	err = b67_lmac65_extres(wl, &clk);
	if (err)
		return err;
	bcmn_write32(wl->core, BCMN_CLKCTLST, clk & ~B67_LMAC_EXTRES_REQ);
	bcmn_read32(wl->core, BCMN_CLKCTLST);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	b67_read32(wl, B67_MMIO_GEN_IRQ_MASK);
	b67_write32(wl, B67_MMIO_MACCTL, B67_MACCTL_AWAKE |
		    B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_JMP0);
	return 0;
}

/*
 * The queue table entries before the commands: the selector, then the
 * values of 0x054a, 0x054c, 0x0520, 0x054e and 0x0b00 (0: not written). The
 * captures lack those of 0x054a: they are from a BCM43465, whose registers
 * were read while its firmware wrote them. Entry 8 is the receive FIFOs'.
 */
static const struct b67_lmac65_qt_entry {
	u8 sel;
	u16 unk_54a, unk_54c, unk_520, unk_54e, unk_b00;
} b67_lmac65_qt_entries[] = {
	{ 0x7, 0x002a, 0x002a, 0x002a, 0x302a, 0 },
	{ 0x0, 0x02d6, 0x0020, 0x0001, 0x1002, 0 },
	{ 0x1, 0x02d6, 0x0020, 0x0001, 0x1002, 0 },
	{ 0x2, 0x02d6, 0x0020, 0x0001, 0x1002, 0 },
	{ 0x3, 0x02d6, 0x0020, 0x0001, 0x1002, 0 },
	{ 0x4, 0x02d6, 0x0020, 0x0001, 0x1002, 0 },
	{ 0x5, 0x02d6, 0x0000, 0x0001, 0x1002, 0 },
	{ 0x6, 0x0043, 0x0043, 0x0001, 0x1002, 0x0040 },
	{ 0x8, 0x0023, 0x0023, 0x0001, 0x1002, 0x0020 },
};

static int b67_lmac65_queue_tables(struct b67_wl *wl)
{
	const struct b67_lmac65_qt_entry *e;
	unsigned int i;
	int err;

	b67_write16(wl, B67_MMIO65_QT_UNK_542, 0x0300);
	err = b67_lmac_qt_ready(wl);
	if (err)
		return err;

	for (i = 0; i < ARRAY_SIZE(b67_lmac65_qt_entries); i++) {
		e = &b67_lmac65_qt_entries[i];
		if (e->unk_b00)
			b67_write16(wl, B67_MMIO65_QT_UNK_B00, e->unk_b00);
		b67_write16(wl, B67_MMIO65_QT_UNK_54A, e->unk_54a);
		b67_write16(wl, B67_MMIO65_QT_UNK_54C, e->unk_54c);
		b67_write16(wl, B67_MMIO65_QT_UNK_520, e->unk_520);
		b67_write16(wl, B67_MMIO65_QT_UNK_54E, e->unk_54e);
		b67_write16(wl, B67_MMIO65_QT_UNK_B04, 8);
		b67_write16(wl, B67_MMIO65_QT_UNK_550, 0x740c);
		b67_write16(wl, B67_MMIO65_QT_COMMIT,
			    B67_QT65_COMMIT_SEL | e->sel);
		if (!i) {
			b67_read16(wl, B67_MMIO65_QT_UNK_B30);
			b67_read16(wl, B67_MMIO65_QT_UNK_B30);
		}
	}
	return b67_lmac_qt_cmds(wl);
}

static int b67_lmac65_coreinit(struct b67_wl *wl, u32 keep,
			       const struct b67_lmac_rings *rings)
{
	u32 hwcap = b67_read32(wl, B67_MMIO_HWCAP);
	const u32 lazy = FIELD_PREP(B67_INTRCVLAZY_FRAMES, 32) |
			 FIELD_PREP(B67_INTRCVLAZY_US, 300);
	unsigned int i;
	int err;

	b67_write16(wl, B67_MMIO65_UNK_42C, 0x0000);
	b67_write16(wl, B67_MMIO65_UNK_42E, 0x3fff);
	b67_write16(wl, B67_MMIO65_UNK_43A, 0x4000);
	b67_write16(wl, B67_MMIO65_UNK_43C, 0x7fff);
	b67_write16(wl, B67_MMIO65_UNK_406, 0x0101);
	b67_write16(wl, B67_MMIO65_UNK_406, 0x0001);
	err = b67_lmac65_queue_tables(wl);
	if (err)
		return err;

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXBFRAMES, 8);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_ANTSWAP, 10);
	/*
	 * As b43-next's b43_rx_lazy_init(); the firmware has an interrupt after
	 * each frame. Inference: FIFO 2's lazy interrupt, as its mask below
	 */
	b67_write32(wl, B67_MMIO_INTRCVLAZY, lazy);
	b67_write32(wl, B67_MMIO_INTRCVLAZY + 2 * 4, lazy);
	b67_write32(wl, B67_MMIO_MACCTL, B67_MACCTL_DISCPMQ | B67_MACCTL_AWAKE |
		    B67_MACCTL_INFRA | B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_RUN);
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, B67_TSF_CFP_REP);
	b67_write32(wl, B67_MMIO_TSF_CFP_START, B67_TSF_CFP_START);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_TIMER1);
	for (i = 0; i < B67_FIFOS; i++) {
		b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK + i * 8, 0);
		b67_write32(wl, B67_MMIO_FIFO_UNK_060 + i * 4, 0);
		b67_write32(wl, B67_MMIO_INDQSEL, i);
		b67_write32(wl, B67_MMIO_INDQ_UNK_0BC, 0);
	}
	b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK, B67_DMAIRQ_RX_DONE);
	b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK + 2 * 8, B67_DMAIRQ_RX_DONE);
	b67_write16(wl, B67_MMIO65_PWRUP_DLY, 0x00c6);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_WLCOREREV,
			wl->chip->core_rev | wl->chip->core_minor << 12);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HWCAP,
			lower_16_bits(hwcap));
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HWCAP + 2,
			upper_16_bits(hwcap));
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_SRLIMIT, 7);
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_LRLIMIT, 6);
	b67_shm_write_halves(wl, B67_SHM_SCRATCH, B67_SHM_SC_KEEP, keep);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SFFBLIM, 3);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_LFFBLIM, 2);
	b67_write16(wl, B67_MMIO_IFSCTL, b67_read16(wl, B67_MMIO_IFSCTL));
	b67_write16(wl, B67_MMIO_UNK_69C, 1);

	b67_lmac_dma_rings(wl, rings);
	b67_write16(wl, B67_MMIO65_UNK_62E, 0x5114);
	b67_write16(wl, B67_MMIO65_UNK_630, 0x0005);
	for (i = 0; i < ETH_ALEN / 2; i++)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MACADDR + i * 2,
				get_unaligned_le16(wl->addr + i * 2));
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_092);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_036);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_038);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_107E);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_107C);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM65_SH_UNK_107E);
	b67_read16(wl, B67_MMIO_PHY_VER);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1, B67_LMAC_HOSTF1);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2, 0x2020);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF3, 0x0800);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF4, 0x0060);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5, 0x8088);
	b67_shmx_write16(wl, B67_SHM65_SH_X_UNK_016, 0);
	return 0;
}

/* The FIFOs with a transmit engine and an AQM one */
static const u8 b67_lmac65_tx_fifos[] = {
	0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
};

/*
 * The control of each receive FIFO's engine: a 48-byte RX header. The
 * firmware also sets bit 9 in FIFO 0's, splitting each frame between a
 * buffer of its own memory and one of the host's (SPLITRX_MODE_2); the host
 * that drives the core has its buffers whole.
 */
static const u32 b67_lmac65_rx_ctl[] = {
	0x076c0861, 0x076c0861, 0x076c0861,
};

const struct b67_lmac_rev b67_lmac_rev65 = {
	.core_rev	= 65,
	.tx_fifos	= b67_lmac65_tx_fifos,
	.n_tx_fifos	= ARRAY_SIZE(b67_lmac65_tx_fifos),
	.rx_ctl		= b67_lmac65_rx_ctl,
	.n_rx_fifos	= ARRAY_SIZE(b67_lmac65_rx_ctl),
	.amt_entries	= 128,
	.pmq_sta_words	= 128,
	.qt_ready	= B67_MMIO65_QT_READY,
	.qt_cmd		= B67_MMIO65_QT_CMD,
	.qt_cmd_go	= B67_QT65_CMD_GO,
	.reset		= b67_lmac65_reset,
	.hold		= b67_lmac65_hold,
	.coreinit	= b67_lmac65_coreinit,
};
