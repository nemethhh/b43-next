# SPDX-License-Identifier: GPL-2.0
#
# The sources of b67-next/, the driver of the 802.11ax cores of Broadcom's BCA
# SoCs, the ax family of Kbuild, and of the BCM4366c0's AC-PHY.

b67n-src	:= main.c fw.c beacon.c xmit.c rx.c txrec.c rc.c plcp.c m2m.c \
		   debugfs.c phy_common.c phy_ax.c phy_ax_cal.c radio_20704.c \
		   tables_phy_ax.c tables_phy_ax_cal.c qmath.c radar.c \
		   phy_ax_watch.c bfgap.c

# The BCM4366c0's AC-PHY and MAC, with the ac family (CONFIG_B43_NEXT_PHY_AC)
b67n-ac		:= phy_ac.c tables_phy_ac.c tables_phy_ac_2g.c phy_ac_cal.c \
		   radio_20693.c lmac.c ac.c \
		   ac_dma.c ac_beacon.c ac_key.c
# Its radar poll, with B43_NEXT_B67_DFS
b67n-ac-dfs	:= ac_radar.c
