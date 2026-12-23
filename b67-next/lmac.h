/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_LMAC_H_
#define B67_LMAC_H_

#include <linux/types.h>

struct b67_wl;

/*
 * The state of the core that the sequences need, as b43's AC-PHY
 * status_mask: the code that changes the state changes it, the entry points
 * of the MAC and of the PHY check it with B67_REQUIRE(). A failed check sets
 * FAULTED, which stays until the next up, and every checked entry point then
 * returns without touching the hardware.
 */
#define B67_STATE_CLOCKED	0x0001	/* Out of reset, the PHY clocked */
#define B67_STATE_UCODE		0x0002	/* Both PSMs running, MAC initialised */
#define B67_STATE_MAC_EN	0x0004	/* MACCTL bit 0: the main PSM enabled */
#define B67_STATE_TUNED		0x0008	/* The PHY programmed on a chanspec */
#define B67_STATE_FAULTED	0x8000	/* Sticky: a precondition failed */
#define B67_STATE_RUNNING	(B67_STATE_UCODE | B67_STATE_TUNED)

bool b67_require_failed(struct b67_wl *wl, u16 want, u16 forbid,
			const char *func);

#define B67_REQUIRE(wl, want, forbid) do {				\
	if (b67_require_failed((wl), (want), (forbid), __func__))	\
		return;							\
} while (0)

#define B67_REQUIRE_RET(wl, want, forbid, ret) do {			\
	if (b67_require_failed((wl), (want), (forbid), __func__))	\
		return (ret);						\
} while (0)

/* The microcode's host flags 1 that the MAC's init writes */
#define B67_LMAC_HOSTF1		0x0100

#define B67_LMAC_TX_FIFOS_MAX	18
#define B67_LMAC_RX_FIFOS_MAX	3

/*
 * The bus addresses of the core's DMA rings: each transmit FIFO's and its
 * AQM's, each receive FIFO's and its last descriptor's, by the order of
 * struct b67_lmac_rev's FIFOs
 */
struct b67_lmac_rings {
	u64 tx[B67_LMAC_TX_FIFOS_MAX];
	u64 aqm[B67_LMAC_TX_FIFOS_MAX];
	u64 rx[B67_LMAC_RX_FIFOS_MAX];
	u64 rx_last[B67_LMAC_RX_FIFOS_MAX];
};

/*
 * What a revision of the core has of its own, which its chip's row names:
 * data for the steps all have, and its own steps where the firmware of each
 * has its own sequence. Rev 65's is lmac.c's; rev 130's sequence is still
 * main.c's.
 */
struct b67_lmac_rev {
	u8 core_rev;
	/* The FIFOs with a transmit and an AQM engine, by B67_MMIO_INDQSEL */
	const u8 *tx_fifos;
	unsigned int n_tx_fifos;
	/* The control of each receive FIFO's engine */
	const u32 *rx_ctl;
	unsigned int n_rx_fifos;
	/* Of the address match table, two words each */
	unsigned int amt_entries;
	unsigned int pmq_sta_words;
	/*
	 * The queue tables' start and command registers; the command's count,
	 * first and last entry follow it, 2 bytes apart. Its own bits.
	 */
	u16 qt_ready;
	u16 qt_cmd;
	u16 qt_cmd_go;
	/* The core's reset before the upload, with its clocks up */
	int (*reset)(struct b67_wl *wl);
	/* The PSMs held, with the IHR on */
	void (*hold)(struct b67_wl *wl);
	/*
	 * What the init does between initvals and bsinitvals: the queue
	 * tables, the interrupts, the shared memory's words, the rings
	 */
	int (*coreinit)(struct b67_wl *wl, u32 keep,
			const struct b67_lmac_rings *rings);
};

extern const struct b67_lmac_rev b67_lmac_rev65;

int b67_lmac_reset(struct b67_wl *wl);
int b67_lmac_init(struct b67_wl *wl, const struct b67_lmac_rings *rings);
int b67_lmac_up(struct b67_wl *wl, const struct b67_lmac_rings *rings);
void b67_lmac_enable(struct b67_wl *wl);
int b67_lmac_suspend(struct b67_wl *wl);
void b67_lmac_resume(struct b67_wl *wl);
void b67_lmac_stop(struct b67_wl *wl);

#endif /* B67_LMAC_H_ */
