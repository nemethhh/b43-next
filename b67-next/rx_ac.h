/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_RX_AC_H_
#define B67_RX_AC_H_

#include <linux/types.h>

#define B67_AC_RX_SLOTS		256
#define B67_AC_RX_PLCP_LEN	6

struct b67_wl;
struct b67_dmadesc64;
struct sk_buff;

/* A receive FIFO's ring, whose memory is ac.c's, and its buffers */
struct b67_ac_rx {
	struct b67_dmadesc64 *ring;
	u32 base;		/* The low word of its bus address */
	u16 mmio;		/* The FIFO's engine */
	unsigned int slot;	/* The next that the core fills */
	/* Of the last PLCP header with a rate, for the rest of its A-MPDU */
	u8 plcp[B67_AC_RX_PLCP_LEN];
	__le16 mac_time;
	struct sk_buff *amsdu;	/* Its first pieces, or none */
	u8 pieces;
	struct {
		u8 *data;
		dma_addr_t dma;
	} buf[B67_AC_RX_SLOTS];
};

int b67_ac_rx_alloc(struct b67_wl *wl, struct b67_ac_rx *rx, unsigned int fifo,
		    struct b67_dmadesc64 *ring, u64 bus_addr);
void b67_ac_rx_free(struct b67_wl *wl, struct b67_ac_rx *rx);
u32 b67_ac_rx_last(const struct b67_ac_rx *rx);
int b67_ac_rx_poll(struct b67_wl *wl, struct b67_ac_rx *rx, int budget);

#endif
