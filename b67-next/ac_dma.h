/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_DMA_H_
#define B67_AC_DMA_H_

#include <linux/ieee80211.h>
#include <linux/skbuff.h>
#include <linux/types.h>

struct b67_wl;
struct b67_ac_dma;
struct b67_lmac_rings;
struct dentry;
struct ieee80211_sta;
struct sk_buff;

/* GEN_IRQ_REASON's DMA interrupt: a FIFO's status at 0x20 + 8 * FIFO */
#define B67_AC_IRQ_DMA		0x00008000

/* The FIFOs that frames go out of, by mac80211's queue: BK, BE, VI, VO */
#define B67_AC_TX_FIFOS		4
/* Then that of the group frames after a beacon */
#define B67_AC_TX_GROUP		4
/*
 * Of the frames from mac80211's TX queues, in flight in a FIFO: a block ack
 * window
 */
#define B67_AC_TX_INFLIGHT	64
/* The frames that a FIFO's ring takes */
#define B67_AC_TX_RING		255
/* The rate blocks of a TX header */
#define B67_AC_TX_RATES_MAX	4

/* The driver's area of mac80211's station */
struct b67_ac_sta {
	u8 win[IEEE80211_NUM_TIDS];	/* Block ack window of a session, or 0 */
	bool authorized;
	u8 beam;			/* Its beam slot (ac.c) plus 1, or 0 */
	bool asleep;			/* In power save, as mac80211 says */
	struct sk_buff_head held;	/* MPDUs it did not get while asleep */
	struct ieee80211_key_conf *ptk;	/* Its pairwise key in the core, or NULL */
	unsigned long rekey;	/* Its data waits till then, in jiffies, or 0 */
};

static inline bool b67_ac_sta_asleep(struct ieee80211_sta *sta)
{
	return READ_ONCE(((struct b67_ac_sta *)sta->drv_priv)->asleep);
}

/* The FIFO that has waited longest for a TX status, as the watchdog saw it */
struct b67_ac_stall {
	unsigned int ticks;		/* Of the watchdog, 0 if none waits */
	unsigned int fifo;
	unsigned int head;
	unsigned int tail;
	unsigned int aqm;		/* The slot its AQM engine is at */
	u16 fc;				/* Of the oldest frame */
};

struct b67_ac_dma *b67_ac_dma_alloc(struct b67_wl *wl);
void b67_ac_dma_free(struct b67_ac_dma *d);
int b67_ac_dma_start(struct b67_ac_dma *d, struct b67_lmac_rings *rings);
void b67_ac_dma_post(struct b67_ac_dma *d);
void b67_ac_dma_stop(struct b67_ac_dma *d);
int b67_ac_dma_tx(struct b67_ac_dma *d, struct ieee80211_sta *sta,
		  struct sk_buff *skb, bool group, bool more);
void b67_ac_dma_kick(struct b67_ac_dma *d);
unsigned int b67_ac_dma_queued(struct b67_ac_dma *d, u8 ac);
struct sk_buff *b67_ac_dma_held(struct ieee80211_sta *sta, u8 tid, bool *more);
bool b67_ac_dma_group_empty(struct b67_ac_dma *d);
u16 b67_ac_dma_group_last(struct b67_ac_dma *d);
bool b67_ac_dma_key_queued(struct b67_ac_dma *d, unsigned int entry);
bool b67_ac_dma_sta_queued(struct b67_ac_dma *d, struct ieee80211_sta *sta);
void b67_ac_dma_awake(struct b67_ac_dma *d, struct ieee80211_sta *sta);
void b67_ac_dma_txstatus(struct b67_ac_dma *d);
void b67_ac_dma_rx(struct b67_ac_dma *d);
bool b67_ac_dma_pending(struct b67_ac_dma *d);
bool b67_ac_dma_rx_dead(struct b67_ac_dma *d);
void b67_ac_dma_stall(struct b67_ac_dma *d, bool beacons,
		      struct b67_ac_stall *s);
void b67_ac_dma_debugfs(struct b67_ac_dma *d, struct dentry *dir);

#endif /* B67_AC_DMA_H_ */
