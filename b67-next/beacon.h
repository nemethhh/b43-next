/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_BEACON_H_
#define B67_BEACON_H_

#include <linux/types.h>

struct b67_wl;

struct ieee80211_bss_conf;
struct seq_file;
struct sk_buff;
struct work_struct;

/* The BSSes of the 802.11ax cores, by their AP interfaces. */
int b67_vif_add(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_vif_remove(struct b67_wl *wl, struct ieee80211_vif *vif);
int b67_vif_start(struct b67_wl *wl, struct ieee80211_vif *vif,
		  struct ieee80211_bss_conf *conf);
void b67_vif_stop(struct b67_wl *wl, struct ieee80211_vif *vif);
bool b67_vif_on(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_vif_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed);
/* Of the first BSS */
void b67_ap_changed(struct b67_wl *wl, struct ieee80211_bss_conf *conf,
		    u64 changed);
u64 b67_ap_irq(struct b67_wl *wl, u32 reason);
void b67_ap_hold(struct b67_wl *wl, bool hold);
void b67_ap_move(struct b67_wl *wl);
void b67_ap_moved(struct b67_wl *wl);
void b67_ap_power(struct b67_wl *wl);
void b67_ap_bigtk(struct b67_wl *wl, struct ieee80211_vif *vif, bool set);
void b67_ap_dump(struct b67_wl *wl, struct seq_file *s);
void b67_color_dump(struct b67_wl *wl, struct seq_file *s);
int b67_color_switch(struct b67_wl *wl, bool on);
/* A MAC address to three shared memory words from @offset */
void b67_write_addr(struct b67_wl *wl, u16 offset, const u8 *addr);
void b67_write_ssid(struct b67_wl *wl, u8 idx, const u8 *ssid,
		    unsigned int len);
void b67_ssid_len(struct b67_wl *wl, u8 idx, u8 mask, u8 set);
/* Of the station interface */
void b67_up_words(struct b67_wl *wl);
u64 b67_tbtt_next(struct b67_wl *wl, u16 beacon_int, u32 early);
void b67_self_blank(struct b67_wl *wl, bool blank);
int b67_mgd_add(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_mgd_remove(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_mgd_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed);
u32 b67_mgd_filter(const struct b67_wl *wl);
void b67_mgd_rx(struct b67_wl *wl, struct sk_buff *skb);
/* Its power save, with ax_staps */
bool b67_mgd_ps_hold(struct b67_wl *wl, struct sk_buff *skb);
void b67_mgd_ps_work(struct work_struct *work);
void b67_mgd_ps_status(struct b67_wl *wl, struct sk_buff *skb);
void b67_mgd_ps_config(struct b67_wl *wl, bool on);
void b67_mgd_ps_update(struct b67_wl *wl);
void b67_mgd_ps_stop(struct b67_wl *wl);
void b67_mgd_ps_tick(struct b67_wl *wl, u32 reason);
bool b67_mgd_ps_doze(const struct b67_wl *wl);
/* Spatial reuse (OBSS-PD) of the radio */
void b67_sr_update(struct b67_wl *wl);
void b67_sr_down(struct b67_wl *wl);
void b67_sr_dump(struct b67_wl *wl, struct seq_file *s);
int b67_sr_test(struct b67_wl *wl, int options, int flag);

#endif /* B67_BEACON_H_ */
