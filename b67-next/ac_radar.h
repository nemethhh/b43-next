/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_AC_RADAR_H_
#define B67_AC_RADAR_H_

#include <linux/types.h>
#include <net/cfg80211.h>

struct b67_ac_radar;
struct b67_wl;

/* The BCM4366c0's radar poll (ac_radar.c), with B43_NEXT_B67_DFS */
#if IS_ENABLED(CONFIG_B43_NEXT_B67_DFS)
struct b67_ac_radar *b67_ac_radar_alloc(struct b67_wl *wl);
void b67_ac_radar_free(struct b67_ac_radar *r);
void b67_ac_radar_wiphy(struct wiphy *wiphy);
void b67_ac_radar_poll_on(struct b67_ac_radar *r, bool on);
void b67_ac_radar_drop(struct b67_ac_radar *r);
void b67_ac_radar_region(struct b67_ac_radar *r,
			 enum nl80211_dfs_regions region);
void b67_ac_radar_debugfs(struct b67_ac_radar *r);
#else
static inline struct b67_ac_radar *b67_ac_radar_alloc(struct b67_wl *wl)
{
	return NULL;
}

static inline void b67_ac_radar_free(struct b67_ac_radar *r)
{
}

static inline void b67_ac_radar_wiphy(struct wiphy *wiphy)
{
}

static inline void b67_ac_radar_poll_on(struct b67_ac_radar *r, bool on)
{
}

static inline void b67_ac_radar_drop(struct b67_ac_radar *r)
{
}

static inline void b67_ac_radar_region(struct b67_ac_radar *r,
				       enum nl80211_dfs_regions region)
{
}

static inline void b67_ac_radar_debugfs(struct b67_ac_radar *r)
{
}
#endif

#endif /* B67_AC_RADAR_H_ */
