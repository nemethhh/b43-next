// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The BCM4366c0 (802.11 core rev 65, AC-PHY rev 33) on b67: its probe, up
 * and down, in the firmware's order: the core's reset, the microcode and
 * the MAC's init (lmac.c), the PHY's init on the chanspec, the MAC's
 * enable, the temperature, the calibration with the MAC suspended; then a
 * watchdog that reads the temperature every tenth second, as the firmware.
 *
 * Receive only (rx_ac.c): the transmit rings stay empty, and every frame
 * that mac80211 hands over is dropped. Not seen by any capture: the core's
 * wrapper bits, as b43's AC core reset sets them, and the rings in host
 * memory.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/of_net.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "ac.h"
#include "b67.h"
#include "dma.h"
#include "lmac.h"
#include "main.h"
#include "phy_ax.h"
#include "radio_20693.h"
#include "rx_ac.h"
#include "tables_phy_ac.h"

#define B67_AC_RINGS		(2 * B67_LMAC_TX_FIFOS_MAX + \
				 B67_LMAC_RX_FIFOS_MAX)
#define B67_AC_WATCHDOG_MS	1000
#define B67_AC_TEMP_TICKS	10
#define B67_AC_PHY_TYPE		0x0b
#define B67_AC_PHY_REV		33
#define B67_AC_IRQ_DMA		0x00008000	/* Of the DMA engines */
#define B67_AC_IRQ_MASK		B67_AC_IRQ_DMA

/*
 * The receive FIFOs in use, the management frames' first. Seen in 0: data
 * frames, in 2: all others and some data frames, in 1: none.
 */
static const u8 b67_ac_rx_fifos[] = { 2, 0 };

/* The device's state of ac.c: the rings, the watchdog, the band */
struct b67_ac_dev {
	void *ring[B67_AC_RINGS];
	dma_addr_t ring_dma[B67_AC_RINGS];
	struct b67_lmac_rings rings;
	struct b67_ac_rx rx[ARRAY_SIZE(b67_ac_rx_fifos)];
	struct wiphy_delayed_work watchdog;
	unsigned int ticks;
	u32 temp[4];		/* b67_phy_ac_tempsense()'s, the last */
	struct ieee80211_supported_band band;
	bool up;
};

static struct ieee80211_rate b67_ac_rates[] = {
	{ .bitrate = 60 }, { .bitrate = 90 }, { .bitrate = 120 },
	{ .bitrate = 180 }, { .bitrate = 240 }, { .bitrate = 360 },
	{ .bitrate = 480 }, { .bitrate = 540 },
};

static bool b67_ac_20mhz(u16 chanspec)
{
	return (chanspec & 0x3800) == 0x1000;
}

/* The bus address of @dma as the core reaches it */
u64 b67_ac_bus_addr(struct b67_wl *wl, dma_addr_t dma)
{
	return dma | (u64)bcmn_core_dma_translation(wl->core) << 32;
}

static void b67_ac_rings_free(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(m->rx); i++)
		b67_ac_rx_free(wl, &m->rx[i]);
	for (i = 0; i < B67_AC_RINGS; i++) {
		if (m->ring[i])
			dma_free_coherent(wl->core->dma_dev, B67_AC_RING_SIZE,
					  m->ring[i], m->ring_dma[i]);
		m->ring[i] = NULL;
	}
}

/*
 * Buffers for the receive FIFOs in use. The other rings are empty: no
 * descriptor posted, each receive ring's last at its base.
 */
static int b67_ac_rings_alloc(struct b67_wl *wl)
{
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int i, fifo;
	int err;

	for (i = 0; i < B67_AC_RINGS; i++) {
		m->ring[i] = dma_alloc_coherent(wl->core->dma_dev,
						B67_AC_RING_SIZE,
						&m->ring_dma[i], GFP_KERNEL);
		if (!m->ring[i]) {
			b67_ac_rings_free(wl);
			return -ENOMEM;
		}
	}
	for (i = 0; i < B67_LMAC_TX_FIFOS_MAX; i++) {
		m->rings.tx[i] = b67_ac_bus_addr(wl, m->ring_dma[i]);
		m->rings.aqm[i] = b67_ac_bus_addr(wl,
				m->ring_dma[B67_LMAC_TX_FIFOS_MAX + i]);
	}
	for (i = 0; i < B67_LMAC_RX_FIFOS_MAX; i++) {
		m->rings.rx[i] = b67_ac_bus_addr(wl,
				m->ring_dma[2 * B67_LMAC_TX_FIFOS_MAX + i]);
		m->rings.rx_last[i] = m->rings.rx[i];
	}
	for (i = 0; i < ARRAY_SIZE(m->rx); i++) {
		fifo = b67_ac_rx_fifos[i];
		err = b67_ac_rx_alloc(wl, &m->rx[i], fifo,
				      m->ring[2 * B67_LMAC_TX_FIFOS_MAX + fifo],
				      m->rings.rx[fifo]);
		if (err) {
			b67_ac_rings_free(wl);
			return err;
		}
		m->rings.rx_last[fifo] = b67_ac_rx_last(&m->rx[i]);
	}
	return 0;
}

/*
 * The core out of reset with the PHY's clock, as b43's AC core reset. Before
 * it the chip's memory: with that core in reset, the receive DMA takes its
 * descriptors but never writes a frame.
 */
static int b67_ac_core_up(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	struct bcmn_device *mem = bcmn_find_core(core->bus, BCMN_CORE_SYS_MEM);
	const u32 bw = b67_phy_ax_ioctl_bw(wl->chanspec);
	u16 rev, id;
	u32 tmp;
	int err;

	if (!mem)
		return -ENODEV;
	if (!bcmn_core_is_enabled(mem)) {
		err = bcmn_core_enable(mem, 0);
		if (err)
			return err;
	}
	err = bcmn_core_reset(core, B67_BCMA_IOCTL_PHY_CLKEN, 0);
	if (err)
		return err;
	b67_ioctl_maskset(core, ~0, B67_IOCTL_DAC_LOW);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_CLKEN, 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);
	bcmn_core_set_clockmode(core, BCMN_CLKMODE_FAST);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if (!(tmp & BCMN_CLKCTLST_HAVEHT)) {
		dev_err(&core->dev, "no HT clock: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_BW,
			  bw | B67_BCMA_IOCTL_PHY_RESET | BCMN_IOCTL_FGC);
	b67_ioctl_maskset(core, ~(B67_BCMA_IOCTL_PHY_RESET |
				  B67_BCMA_IOCTL_PHY_CLKEN | BCMN_IOCTL_FGC), 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);

	tmp = b67_read16(wl, B67_MMIO_PHY_VER);
	if (((tmp >> 8) & 0xf) != B67_AC_PHY_TYPE ||
	    (tmp & 0xff) != B67_AC_PHY_REV) {
		dev_err(&core->dev, "PHY version 0x%04x, not an AC-PHY rev %u\n",
			tmp, B67_AC_PHY_REV);
		return -ENODEV;
	}
	rev = b67_radio_read(wl, B67_RADIO_20693_REV);
	id = b67_radio_read(wl, B67_RADIO_20693_ID);
	if (id != B67_RADIO_20693_ID_20693 || rev != B67_RADIO_20693_REV_21) {
		dev_err(&core->dev, "radio 0x%04x rev 0x%02x, not 0x03eb rev 0x21\n",
			id, rev);
		return -ENODEV;
	}
	wl->state = B67_STATE_CLOCKED;
	return 0;
}

/* With the MAC suspended, as the firmware does */
static int b67_ac_tempsense(struct b67_wl *wl)
{
	int err = b67_lmac_suspend(wl);

	if (err)
		return err;
	b67_phy_ac_tempsense(wl, wl->ac_dev->temp);
	b67_lmac_resume(wl);
	return 0;
}

/* The temperature, then a calibration with the MAC suspended */
static int b67_ac_calibrate(struct b67_wl *wl)
{
	int err;

	err = b67_ac_tempsense(wl);
	if (!err)
		err = b67_lmac_suspend(wl);
	if (err)
		return err;
	err = b67_phy_ac_calibrate(wl);
	b67_lmac_resume(wl);
	return err;
}

static void b67_ac_irq_unmask(struct b67_wl *wl)
{
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, B67_AC_IRQ_MASK);
}

/* All the work is the poll's, which unmasks the interrupts at its end */
static irqreturn_t b67_ac_irq(int irq, void *data)
{
	struct b67_wl *wl = data;

	if (!(b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) & B67_AC_IRQ_MASK))
		return IRQ_NONE;
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	napi_schedule(&wl->rx_napi);
	return IRQ_HANDLED;
}

static int b67_ac_poll(struct napi_struct *napi, int budget)
{
	struct b67_wl *wl = container_of(napi, struct b67_wl, rx_napi);
	struct b67_ac_dev *m = wl->ac_dev;
	unsigned int i;
	int done = 0;

	/* Before the look, so that a later frame raises them again */
	for (i = 0; i < ARRAY_SIZE(m->rx); i++)
		b67_write32(wl, B67_MMIO_DMA0_REASON + b67_ac_rx_fifos[i] * 8,
			    B67_DMAIRQ_RX_DONE);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_AC_IRQ_DMA);

	for (i = 0; i < ARRAY_SIZE(m->rx); i++)
		done += b67_ac_rx_poll(wl, &m->rx[i], budget - done);
	if (done < budget && napi_complete_done(napi, done))
		b67_ac_irq_unmask(wl);
	return done;
}

static int b67_ac_irq_on(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	int err;

	err = bcmn_host_pci_irq_ctl(core->bus, core, true);
	if (err)
		return err;
	napi_enable(&wl->rx_napi);
	err = request_irq(core->irq, b67_ac_irq, IRQF_SHARED,
			  dev_name(&core->dev), wl);
	if (err) {
		napi_disable(&wl->rx_napi);
		return err;
	}
	b67_ac_irq_unmask(wl);
	return 0;
}

static void b67_ac_irq_off(struct b67_wl *wl)
{
	/* The poll first, as it unmasks them */
	napi_disable(&wl->rx_napi);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	free_irq(wl->core->irq, wl);
}

static int b67_ac_up(struct b67_wl *wl)
{
	int err;

	err = b67_ac_core_up(wl);
	if (!err)
		err = b67_ac_rings_alloc(wl);
	if (err)
		return err;
	err = b67_lmac_up(wl, &wl->ac_dev->rings);
	if (err)
		goto fail;
	wl->ac.ucode_patch = b67_shm_read16(wl, B67_SHM_SHARED,
					    B67_SHM_SH_UCODEPATCH);
	/*
	 * As b67_coreinit(). Without it the RF cores leave the receive state
	 * at a table access after a tone.
	 */
	b67_ioctl_maskset(wl->core, ~0, B67_BCMA_IOCTL_MACPHYCLKEN);
	/* For the RX headers. The PHY's init does not write it, a switch does */
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, wl->chanspec);
	err = b67_phy_ac_init_chanspec(wl, wl->chanspec);
	if (err)
		goto fail;
	wl->ac.chanspec = wl->chanspec;
	b67_lmac_enable(wl);
	err = b67_ac_calibrate(wl);
	if (!err)
		err = b67_ac_irq_on(wl);
	if (err)
		goto fail;
	wl->ac_dev->up = true;
	wl->ac_dev->ticks = 0;
	wiphy_delayed_work_queue(wl->hw->wiphy, &wl->ac_dev->watchdog,
				 msecs_to_jiffies(B67_AC_WATCHDOG_MS));
	dev_info(&wl->core->dev, "up on chanspec 0x%04x, microcode %u.%u, temperature sums %u %u %u %u\n",
		 wl->chanspec,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 wl->ac.ucode_patch, wl->ac_dev->temp[0], wl->ac_dev->temp[1],
		 wl->ac_dev->temp[2], wl->ac_dev->temp[3]);
	return 0;

fail:
	b67_lmac_stop(wl);
	b67_ac_rings_free(wl);
	bcmn_core_disable(wl->core, 0);
	wl->state = 0;
	return err;
}

static void b67_ac_down(struct b67_wl *wl)
{
	if (!wl->ac_dev->up)
		return;
	wl->ac_dev->up = false;
	wiphy_delayed_work_cancel(wl->hw->wiphy, &wl->ac_dev->watchdog);
	b67_lmac_suspend(wl);
	b67_ac_irq_off(wl);
	b67_lmac_stop(wl);
	bcmn_core_disable(wl->core, 0);
	wl->state = 0;
	b67_ac_rings_free(wl);
}

static void b67_ac_watchdog(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_ac_dev *m = container_of(work, struct b67_ac_dev,
					    watchdog.work);
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	struct b67_wl *wl = hw->priv;

	if (!m->up)
		return;
	if (++m->ticks % B67_AC_TEMP_TICKS == 0)
		b67_ac_tempsense(wl);
	wiphy_delayed_work_queue(wiphy, &m->watchdog,
				 msecs_to_jiffies(B67_AC_WATCHDOG_MS));
}

/* A chanspec change: a switch where the PHY has one, an init otherwise */
static int b67_ac_set_chanspec(struct b67_wl *wl, u16 chanspec)
{
	int err;

	if (chanspec == wl->chanspec)
		return 0;
	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	wl->chanspec = chanspec;
	err = b67_phy_ac_switch_chanspec(wl, chanspec);
	if (err == -EOPNOTSUPP) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, chanspec);
		err = b67_phy_ac_init_chanspec(wl, chanspec);
	}
	if (!err)
		wl->ac.chanspec = chanspec;
	b67_lmac_resume(wl);
	/* An init masks them */
	b67_ac_irq_unmask(wl);
	return err;
}

static void b67_ac_op_tx(struct ieee80211_hw *hw,
			 struct ieee80211_tx_control *control,
			 struct sk_buff *skb)
{
	ieee80211_free_txskb(hw, skb);
}

static int b67_ac_op_start(struct ieee80211_hw *hw)
{
	struct b67_wl *wl = hw->priv;

	return b67_ac_up(wl);
}

static void b67_ac_op_stop(struct ieee80211_hw *hw, bool suspend)
{
	b67_ac_down(hw->priv);
}

static int b67_ac_op_add_interface(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	return vif->type == NL80211_IFTYPE_MONITOR ||
	       vif->type == NL80211_IFTYPE_STATION ? 0 : -EOPNOTSUPP;
}

static void b67_ac_op_remove_interface(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif)
{
}

static int b67_ac_op_config(struct ieee80211_hw *hw, int radio_idx,
			    u32 changed)
{
	struct b67_wl *wl = hw->priv;
	struct ieee80211_channel *chan = hw->conf.chandef.chan;

	if (!(changed & IEEE80211_CONF_CHANGE_CHANNEL) || !chan)
		return 0;
	if (!wl->ac_dev->up) {
		wl->chanspec = chan->hw_value;
		return 0;
	}
	return b67_ac_set_chanspec(wl, chan->hw_value);
}

static void b67_ac_op_configure_filter(struct ieee80211_hw *hw,
				       unsigned int changed,
				       unsigned int *total, u64 multicast)
{
	struct b67_wl *wl = hw->priv;
	u32 filter = 0;

	*total &= FIF_BCN_PRBRESP_PROMISC | FIF_CONTROL | FIF_OTHER_BSS |
		  FIF_FCSFAIL;
	if (*total & FIF_BCN_PRBRESP_PROMISC)
		filter |= B67_MACCTL_BEACPROMISC;
	if (*total & FIF_CONTROL)
		filter |= B67_MACCTL_KEEP_CTL;
	if (*total & FIF_OTHER_BSS)
		filter |= B67_MACCTL_PROMISC;
	if (*total & FIF_FCSFAIL)
		filter |= B67_MACCTL_KEEP_BAD;
	if (wl->ac_dev->up)
		b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_FILTER, filter);
}

static const struct ieee80211_ops b67_ac_ops = {
	.add_chanctx		= ieee80211_emulate_add_chanctx,
	.remove_chanctx		= ieee80211_emulate_remove_chanctx,
	.change_chanctx		= ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx	= ieee80211_emulate_switch_vif_chanctx,
	.tx			= b67_ac_op_tx,
	.wake_tx_queue		= ieee80211_handle_wake_tx_queue,
	.start			= b67_ac_op_start,
	.stop			= b67_ac_op_stop,
	.add_interface		= b67_ac_op_add_interface,
	.remove_interface	= b67_ac_op_remove_interface,
	.config			= b67_ac_op_config,
	.configure_filter	= b67_ac_op_configure_filter,
};

/* The 20 MHz channels of b67_phy_ac_chans[] */
static int b67_ac_band(struct b67_wl *wl)
{
	struct ieee80211_supported_band *band = &wl->ac_dev->band;
	struct ieee80211_channel *ch;
	unsigned int i, n = 0;

	ch = devm_kcalloc(&wl->core->dev, b67_phy_ac_n_chans, sizeof(*ch),
			  GFP_KERNEL);
	if (!ch)
		return -ENOMEM;
	for (i = 0; i < b67_phy_ac_n_chans; i++) {
		u16 cs = b67_phy_ac_chans[i].chanspec;

		if (!b67_ac_20mhz(cs))
			continue;
		ch[n].band = NL80211_BAND_5GHZ;
		ch[n].center_freq = ieee80211_channel_to_frequency(cs & 0xff,
							NL80211_BAND_5GHZ);
		ch[n].hw_value = cs;
		ch[n].max_power = 20;
		n++;
	}
	band->band = NL80211_BAND_5GHZ;
	band->channels = ch;
	band->n_channels = n;
	band->bitrates = b67_ac_rates;
	band->n_bitrates = ARRAY_SIZE(b67_ac_rates);
	wl->hw->wiphy->bands[NL80211_BAND_5GHZ] = band;
	return 0;
}

/* As b43_get_mac_address(): of the core's node or of its PCI device's */
static int b67_ac_of_addr(struct bcmn_device *core, u8 *addr)
{
	int err = of_get_mac_address(core->dev.of_node, addr);

	if (err == -ENODEV)
		err = of_get_mac_address(core->bus->dev->of_node, addr);
	return err;
}

static void b67_ac_napi_free(struct b67_wl *wl)
{
	netif_napi_del(&wl->rx_napi);
	free_netdev(wl->napi_dev);
}

int b67_ac_probe(struct bcmn_device *core, const struct b67_chip *chip)
{
	struct ieee80211_hw *hw;
	struct b67_wl *wl;
	int err;

	hw = ieee80211_alloc_hw(sizeof(*wl), &b67_ac_ops);
	if (!hw)
		return -ENOMEM;
	wl = hw->priv;
	wl->hw = hw;
	wl->core = core;
	wl->chip = chip;
	wl->chanspec = chip->chanspec[0];
	wl->ac_dev = devm_kzalloc(&core->dev, sizeof(*wl->ac_dev), GFP_KERNEL);
	if (!wl->ac_dev) {
		err = -ENOMEM;
		goto err_free;
	}
	wiphy_delayed_work_init(&wl->ac_dev->watchdog, b67_ac_watchdog);
	err = b67_ac_of_addr(core, wl->addr);
	if (err == -EPROBE_DEFER)
		goto err_free;
	if (err && is_valid_ether_addr(core->bus->sprom.il0mac))
		ether_addr_copy(wl->addr, core->bus->sprom.il0mac);
	else if (err)
		eth_random_addr(wl->addr);
	err = b67_ac_band(wl);
	if (!err)
		err = b67_request_all_fw(wl);
	if (err)
		goto err_free;
	wl->napi_dev = alloc_netdev_dummy(0);
	if (!wl->napi_dev) {
		err = -ENOMEM;
		goto err_fw;
	}
	netif_napi_add(wl->napi_dev, &wl->rx_napi, b67_ac_poll);

	ieee80211_hw_set(hw, RX_INCLUDES_FCS);
	ieee80211_hw_set(hw, SIGNAL_DBM);
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_MONITOR);
	SET_IEEE80211_DEV(hw, &core->dev);
	SET_IEEE80211_PERM_ADDR(hw, wl->addr);
	bcmn_set_drvdata(core, hw);
	err = ieee80211_register_hw(hw);
	if (err)
		goto err_napi;
	dev_info(&core->dev, "BCM4366c0, rev 65: receive only\n");
	return 0;

err_napi:
	b67_ac_napi_free(wl);
err_fw:
	b67_release_all_fw(wl);
err_free:
	ieee80211_free_hw(hw);
	return err;
}

void b67_ac_remove(struct bcmn_device *core)
{
	struct ieee80211_hw *hw = bcmn_get_drvdata(core);
	struct b67_wl *wl = hw->priv;

	ieee80211_unregister_hw(hw);
	b67_ac_napi_free(wl);
	b67_release_all_fw(wl);
	ieee80211_free_hw(hw);
}
