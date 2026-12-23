// SPDX-License-Identifier: GPL-2.0
/*
 * The fake bus under b67's AC-PHY: the 802.11 core's register accesses go to
 * the user side (user.c), which logs them as the firmware tracer does and
 * answers the reads. Compiled with the kernel's flags, as the driver is.
 */
#include <linux/pci.h>
#include "nvram/bcm47xx_sprom.h"
#include <bcma-next/bcmn.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "b67.h"
#include "main.h"
#include "lmac.h"
#include "harness.h"

static u8 h_read8(struct bcmn_device *core, u16 offset)
{
	return h_read(offset, 1);
}

static u16 h_read16(struct bcmn_device *core, u16 offset)
{
	return h_read(offset, 2);
}

static u32 h_read32(struct bcmn_device *core, u16 offset)
{
	return h_read(offset, 4);
}

static void h_write8(struct bcmn_device *core, u16 offset, u8 value)
{
	h_write(offset, 1, value);
}

static void h_write16(struct bcmn_device *core, u16 offset, u16 value)
{
	h_write(offset, 2, value);
}

static void h_write32(struct bcmn_device *core, u16 offset, u32 value)
{
	h_write(offset, 4, value);
}

static u32 h_aread32(struct bcmn_device *core, u16 offset)
{
	return 0;
}

static void h_awrite32(struct bcmn_device *core, u16 offset, u32 value)
{
}

static const struct bcmn_host_ops h_ops = {
	.read8 = h_read8,
	.read16 = h_read16,
	.read32 = h_read32,
	.write8 = h_write8,
	.write16 = h_write16,
	.write32 = h_write32,
	.aread32 = h_aread32,
	.awrite32 = h_awrite32,
};

/* The state each segment's function runs in, in the captures (lmac.h) */
#define H_UCODE		(B67_STATE_CLOCKED | B67_STATE_UCODE)
#define H_RUNNING	(H_UCODE | B67_STATE_TUNED)

static struct bcmn_bus h_bus;
static struct bcmn_device h_core;
static struct b67_wl *h_wl;

/* The interface's address in the captures */
static const u8 h_addr[ETH_ALEN] = { 0xe8, 0xd1, 0x1b, 0xd3, 0xa9, 0x94 };

void h_setup(void)
{
	h_bus.ops = &h_ops;
	h_bus.chipinfo.id = 0xaa90;
	h_bus.chipinfo.rev = 4;
	h_core.bus = &h_bus;
	h_core.id.rev = 65;
	h_wl = h_zalloc(sizeof(*h_wl));
	h_wl->core = &h_core;
	memcpy(h_wl->addr, h_addr, ETH_ALEN);
}

/*
 * A board's brcmfmac NVRAM text, read by bcma-next's parser for a radio on
 * PCI bus 1 of @domain, as on the AP-344 and the RT-AC86U
 */
int h_sprom_nvram(const char *text, unsigned long len, int domain)
{
	static struct pci_sysdata sd;
	static struct pci_bus pb;
	static struct pci_dev pd;

	sd.domain = domain;
	pb.number = 1;
	pb.sysdata = &sd;
	pd.bus = &pb;
	h_bus.hosttype = BCMN_HOSTTYPE_PCI;
	h_bus.host_pci = &pd;
	return bcm47xx_get_sprom_bcma_text(&h_bus, &h_bus.sprom, text, len);
}

int h_init(u16 chanspec, u16 prev, int radar)
{
	h_wl->chanspec = chanspec;
	h_wl->ac.chanspec = prev;
	h_wl->ac.radar = radar;
	h_wl->state = H_UCODE;
	return b67_phy_ac_init_chanspec(h_wl, chanspec);
}

int h_switch(u16 chanspec, u16 prev)
{
	h_wl->state = H_RUNNING;
	h_wl->chanspec = chanspec;
	h_wl->ac.chanspec = prev;
	return b67_phy_ac_switch_chanspec(h_wl, chanspec);
}

int h_cal(u16 chanspec, u16 prev)
{
	h_wl->state = H_RUNNING;
	h_wl->chanspec = chanspec;
	h_wl->ac.chanspec = chanspec;
	/* As the up before it left it */
	h_wl->ac.band_2g = b67_chanspec_2g(chanspec);
	h_wl->ac.txgain_index = b67_phy_ac_txgain_nominal(prev);
	return b67_phy_ac_calibrate(h_wl);
}

int h_temp(u16 chanspec)
{
	u32 sum[4];

	h_wl->state = H_RUNNING;
	h_wl->chanspec = chanspec;
	h_wl->ac.chanspec = chanspec;
	b67_phy_ac_tempsense(h_wl, sum);
	return 0;
}

/* efw-full's rings, in the firmware's RAM */
static const struct b67_lmac_rings h_rings = {
	.tx = {
		0x410a10, 0x409ff0, 0x4077e0, 0x404fd0, 0x4027c0, 0x3fe000,
		0x3f9ff0, 0x3f7fe0, 0x3f6fd0, 0x3f1fc0, 0x3ee000, 0x3f02b0,
		0x3e8ff0, 0x3e67e0, 0x3e52d0, 0x3e01c0, 0x3dd8b0, 0x3dc3a0,
	},
	.aqm = {
		0x3db2a0, 0x3da1a0, 0x3d90a0, 0x3d7fa0, 0x3d6ea0, 0x3d5da0,
		0x3d4ca0, 0x3d43a0, 0x3d3aa0, 0x3d29a0, 0x3d20a0, 0x3d17a0,
		0x3d06a0, 0x3cf800, 0x3ceff0, 0x3cdfe0, 0x3cd7d0, 0x3ccfc0,
	},
	.rx = { 0x40f000, 0x4108f0, 0x410560 },
	.rx_last = { 0x40f800, 0x4108f0, 0x4105a0 },
};

/*
 * The MAC's reset and init with the microcode's files, as user.c read them
 * (B67_FW_DIR): the capture has not the upload
 */
int h_macup(void *const *fw, const unsigned long *len)
{
	static struct firmware files[B67_FW_VASIP_PROG];
	static const struct b67_chip chip = {
		.core_rev = 65,
		.lmac = &b67_lmac_rev65,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(files); i++) {
		files[i].data = fw[i];
		files[i].size = len[i];
		h_wl->fw[i] = &files[i];
	}
	h_wl->chip = &chip;
	h_wl->state = B67_STATE_CLOCKED;
	return b67_lmac_reset(h_wl) ?: b67_lmac_init(h_wl, &h_rings);
}

int h_macen(void)
{
	h_wl->state = H_RUNNING;
	b67_lmac_enable(h_wl);
	return 0;
}

/*
 * The state guards: a calibration with the MAC enabled fails before any
 * access, and leaves FAULTED, which then stops an init too: 0 if so
 */
int h_guard(void)
{
	h_wl->chanspec = 0xd024;
	h_wl->ac.chanspec = 0xd024;
	h_wl->state = H_RUNNING | B67_STATE_MAC_EN;
	if (b67_phy_ac_calibrate(h_wl) != -EIO ||
	    !(h_wl->state & B67_STATE_FAULTED))
		return 1;
	h_wl->state &= ~B67_STATE_MAC_EN;
	return b67_phy_ac_init_chanspec(h_wl, 0xd024) == -EIO ? 0 : 1;
}

/* main.c's, which the harness does not build */
void b67_ioctl_maskset(struct bcmn_device *core, u32 mask, u32 set)
{
	/* The core's wrapper: outside the window that the captures have */
}

u32 b67_shm_read32(struct b67_wl *wl, u16 routing, u16 offset)
{
	u32 ret;

	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			ret = b67_read16(wl, B67_MMIO_SHM_DATA_UNALIGNED);
			b67_shm_control_word(wl, routing, (offset >> 2) + 1);
			ret |= ((u32)b67_read16(wl, B67_MMIO_SHM_DATA)) << 16;

			goto out;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	ret = b67_read32(wl, B67_MMIO_SHM_DATA);
out:
	return ret;
}

u16 b67_shm_read16(struct b67_wl *wl, u16 routing, u16 offset)
{
	u16 ret;

	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			ret = b67_read16(wl, B67_MMIO_SHM_DATA_UNALIGNED);

			goto out;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	ret = b67_read16(wl, B67_MMIO_SHM_DATA);
out:
	return ret;
}

void b67_shm_write32(struct b67_wl *wl, u16 routing, u16 offset, u32 value)
{
	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			b67_write16(wl, B67_MMIO_SHM_DATA_UNALIGNED,
				    value & 0xFFFF);
			b67_shm_control_word(wl, routing, (offset >> 2) + 1);
			b67_write16(wl, B67_MMIO_SHM_DATA,
				    (value >> 16) & 0xFFFF);
			return;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	b67_write32(wl, B67_MMIO_SHM_DATA, value);
}

void b67_shm_write16(struct b67_wl *wl, u16 routing, u16 offset, u16 value)
{
	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			b67_write16(wl, B67_MMIO_SHM_DATA_UNALIGNED, value);
			return;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	b67_write16(wl, B67_MMIO_SHM_DATA, value);
}

void b67_amt_write(struct b67_wl *wl, u16 index, const u8 *addr, u16 flags)
{
	b67_shm_read32(wl, B67_SHM_RCMTA, index * 2);
	b67_shm_read32(wl, B67_SHM_RCMTA, index * 2 + 1);
	b67_shm_write32(wl, B67_SHM_RCMTA, index * 2,
			addr ? get_unaligned_le32(addr) : 0);
	b67_shm_write32(wl, B67_SHM_RCMTA, index * 2 + 1,
			(u32)flags << 16 | (addr ? get_unaligned_le16(addr + 4) : 0));
}
