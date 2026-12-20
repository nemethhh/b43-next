# Driver status

What each PHY family does in this tree, what the LP-PHY does once retraced
against wl, and how the two that b43 does not have, the AC-PHY and the
LCN40-PHY, are put together. What is open is in
[`retrace-todo.md`](retrace-todo.md) for the AC-PHY,
[`n-retrace-todo.md`](n-retrace-todo.md) and
[`ht-retrace-todo.md`](ht-retrace-todo.md) for the N-PHY and the HT-PHY,
[`lcn-retrace-todo.md`](lcn-retrace-todo.md) for the LCN-PHY,
[`lp-retrace-todo.md`](lp-retrace-todo.md) for the LP-PHY; the
AC-PHY's measurements are in [`ac-phy.md`](ac-phy.md), the others' in the
READMEs of their suites under `test/`.

## PHY families

`B43_NEXT_PHYS` chooses the families built (top-level README, "Building");
the default is all of them. A core whose family is not built
is refused at the probe as an unsupported PHY.

| family | bus | what b43-next takes | status |
|---|---|---|---|
| G | SSB | rev 9 or lower, radio 2050 | b43's |
| LP | SSB | rev 2 or lower, radio 2062 or 2063 | b43's, retraced against wl on the BCM4312, see [below](#the-lp-phy) |
| N | SSB, BCMA | below rev 19, radio 2055, 2056, or 2057 rev 8, 9, 14 | b43's, retraced against wl on the BCM43217 |
| HT | BCMA | rev 1 or lower, radio 2059 | b43's, retraced against wl on the BCM4331 |
| LCN | BCMA | rev 1 or lower, radio 2064 | b43's, retraced against wl on the BCM4313 ([`test/phy_lcn`](../test/phy_lcn/README.md)) |
| LCN40 | BCMA | rev 3, radio 2065 rev 0: the BCM43142 | partial, see [below](#the-lcn40-phy) |
| AC | BCMA | rev 1 or lower, radio 2069 | BCM4352 and BCM4360 only, see [below](#the-ac-phy) |
| AX | BCMA | core rev 130, AX-PHY rev 51 with two RF cores, radio 20704 | b67's driver (`b67-next/`), on bcma-next's BCA host only |
| AC (b67) | BCMA | core rev 65, AC-PHY rev 33 with four RF cores, radio 0x03eb: the BCM4366c0 | the PHY's init at 20, 40 and 80 MHz and channel switch at 20 MHz in b67 (built with `ax`); comes up on 36 at 20 MHz on the BCM43465 of the Aruba AP-344; a station, an access point or a monitor at legacy rates on 20 MHz channels of 5 GHz, with WPA2 and WPA3: all tested there; 40 and 80 MHz on 36 to 48, HT and VHT, A-MPDUs and A-MSDUs, SU beamforming to a VHT station: see [`b67-4366c0.md`](b67-4366c0.md). The ASUS RT-AC86U's BCM43666 (2.4 GHz) and BCM43664 (5 GHz) take the board's data from brcmfmac's NVRAM file. Tested on one RT-AC86U at b67's lowest TX power: each radio comes up on its own band and works as an access point with WPA2, with iperf3 TCP both ways at 20 and 40 MHz and, on 5 GHz, 80 MHz; both access points also run at once, and the 5 GHz radio beamforms to a VHT station. With b67's caps in hostapd's `vht_capab`, TCP from a station at VHT 80 MHz gives 463-490 Mbit/s (brcmfmac with the stock firmware on the same board: 375-457). Open: TCP retransmits and TX stalls on the 5 GHz downlink; these and the other open items are in [`b67-4366c0-todo.md`](b67-4366c0-todo.md) |

## The LP-PHY

The BCM4312 (core rev 15, PHY rev 1, radio 2062 rev 2) on 2.4 GHz, from
wl's bus traffic on the HP 550; other boards, and PHY revs 0 and 2, from wl
on b43-tools' virtual HP 550 (`vboard.sh`). The scores are in
[`test/phy_lp/README.md`](../test/phy_lp/README.md).

### What works and what does not

- On hardware, the HP 550's BCM4312: about 19 Mbit/s either way, at legacy
  rates (the LP-PHY has no HT).
- Init, channel switch and the init at an up as wl's on that board: channel
  7, the RC calibration, then the operating channel; the TX I/Q-LO
  calibration on rev 0/1; the RX I/Q compensation from the board's table,
  as wl, which measures none. At an up rev 0/1 apply the kept results
  instead of calibrating. `op_init` leaves the calibration, or the
  applying, and the TX power control init to the tune `b43_phy_init()`
  runs after it.
- TX power: hardware control on every board, without the idle TSSI where
  NOPA is set. The per-rate targets are brcmsmac's chain over the SROM's
  limits: wl's CCK limit (17 dBm on channels 1-11), the regulatory and
  user limits, less 1.5 dB, at least wl's floor, 9 dBm, the hardware's base.
- Antenna 0 on rev 0/1, as wl: no diversity. No Bluetooth coexistence.
- 2.4 GHz only: `b43_wireless_core_attach()` turns 5 GHz off on the
  LP-PHY, and the 5 GHz paths of `phy_lp.c` are the specs' and have never
  run.
- The periodic calibration every 120 s from the 15 s work, where wl's
  comes every 123 s: the TX I/Q-LO recalibration and the RX I/Q
  compensation from the table, as wl.
- Rev 2 (radio 2063) has wl's order and PLL words from the virtual board,
  and none of wl's rev 2 calibrations: about 20% of wl's bus.

The core does for it what wl does around the PHY on the BCM4312: its
shared memory words (`b43_wireless_core_init()`), the TX FIFO sizes
(`b43_txfifo_init_ht()`), the PHY control words without the power field
(`b43_set_phytxctl_defaults()`).

## The LCN40-PHY

The BCM43142 (core rev 33, radio 2065 rev 0) on 2.4 GHz, from wl's bus
traffic on the HP 2230. The scores are in
[`test/phy_lcn40/README.md`](../test/phy_lcn40/README.md).

### What works and what does not

- Init, channel switch, watchdog and down as wl's on that board, op for op,
  and its calibrations: RC, temperature and TSSI senses, TX I/Q-LO, PAPD.
- On hardware, at 20 MHz, TX and RX work, HT with A-MPDUs included: as an
  AP with a phone, about 45 Mbit/s of TCP either way. 40 MHz is to be
  tested: there the init matches wl's bus only up to the driver's and the
  locale's differences.
- 2.4 GHz only: `op_switch_channel()` returns `-EINVAL` on another band.
- The board: `op_allocate()` refuses a SPROM other than rev 9 or 10
  (`-ENODEV`) and warns on the values b43 does not follow (`aa2g` other than
  3, `tssipos2g` 1, `txchain` other than 1, `rxchain` 2, `maxp2ga0` 0x80 or
  more, byte 1 of `swctrlmap_2g`'s last word other than 2).
- TX power: wl's target, 36 qdBm, within what the PA's curve reaches, and
  the LCN-PHY's per-rate offsets from the SROM's rev 9 rates, under Linux's
  regulatory limits rather than wl's locale.
- TX A-MPDUs built by b43, as on the LCN-PHY, in the BE FIFO the two share,
  and TX A-MSDUs built by mac80211 on its fast transmit path, as on the
  BCM43227.
- RX A-MSDUs joined from the microcode's pieces as the LCN-PHY's, up to the
  3839 bytes it announces.
- No Bluetooth coexistence.

### Entry points

| entry | what it does |
|---|---|
| `op_init` | tables, baseband, radio 2065, TX power control; then the channel switch and the periodic calibration, inside the init as in wl's `up`, so neither `b43_phy_init()` nor mac80211's first config tunes again (`b43_phy_init_tunes()`) |
| `software_rfkill` | unblocked: the bandwidth reset, the ECI channel, the RF overrides released. Blocked: the overrides back |
| `switch_analog` | off only, the AFE overrides back; on is in `software_rfkill`, as in wl |
| `switch_channel` | the channel to the SHM (with the 40 MHz flag), the HT clock forced after the init, the 2065's tune |
| `channel_calibrate` | the calibration's results written back, the RX path, the TX power; releases the HT clock and enables the MAC |
| `recalc_txpower` / `adjust_txpower` | the target and the offsets above, written with the control off |
| `pwork_1sec` | skipped while scanning: the RX gain step, the hardware control's start index, the sense values |

The core does for it what wl does around the PHY: the PHY PLL request at the
end of each core reset and its release before the disable
(`b43_bcm43142_phy_pll_ctl()`), the TX FIFO partition
(`b43_txfifo_init_ht()`), the PHY control words without the power field
(`b43_set_phytxctl_defaults()`).

## The AC-PHY

### What it accepts

- `op_init()` accepts only the BCMA bus and chips `0x4352`/`0x4360`
  (`-EOPNOTSUPP` otherwise).
- `op_switch_channel()` returns `-ESRCH` when the radio is not 2069 rev 4 or
  the channel table has no row for the frequency.
- The 2069 channel table has 64 rows, 2412–2484 MHz and 5170–5825 MHz, keyed
  on the frequency the synthesiser is tuned to: the primary channel at 20 MHz,
  `center_freq1` at 40 and 80. Nothing filters by configuration.

### Entry points

| entry | caller in b43 | what it does |
|---|---|---|
| `op_init` | `b43_phy_init()` | PLL check, core probe, frontend pre-init, PMU regctl, GPIO, `mode_init`, table load, `init_regs`, host flags |
| `software_rfkill` | `b43_phy_init()`, `b43_phy_exit()` | unblocked: radio init, power-on, rccal, AFE-LPF stage. Blocked: `b43_phy_ac_down()` |
| `switch_analog` | four sites in `main.c` plus `b43_phy_init()` | the AFE arm unit; the cold preamble once, on the first entry with a channel (`b43_phy_ac_cold_preamble_due()`) |
| `switch_channel` | `b43_phy_init()`, `b43_op_config()` | channel setup; a no-op when channel and width are already programmed |
| `channel_calibrate` | `b43_op_config()`, in place of its final `mac_enable` | re-enables the MAC between the RX gain-control sweep and the post-switch calibrations; starts the radar detector poll while `dev->radar_arm` |
| `recalc_txpower` / `adjust_txpower` | `b43_phy_txpower_check()` | per-rate table from the SROM (`b43-next/ppr.c`), target `0x0646` per core |
| `beacon_rate_set` | the beacon template writer (`b43-next/beacon.c`) | the beacon's power offset in SHM `0x00ce`, from the 1 Mbit/s field when the beacon is CCK |
| `pwork_1sec` | the 1 s periodic work in `b43-next/main.c` | one watchdog turn while the PHY is in its run state; the bss-up once the availability check is over |
| `pwork_60sec` | b43 periodic work | CRS minimum-power threshold, written only when it changes |
| `noise_sample_done` | `handle_irq_noise()` on `B43_IRQ_NOISESAMPLE_OK` | the background noise sample |

The radar detector is not an op: the PHY's work (`b43_phy_ac_radar_work()`)
reads it with `b43_phy_ac_radar_poll()` (`PHY 0x0251`/`0x0252`) every 150 ms
while `dev->radar_arm`.

The availability check is `dev->cac_pending`, recomputed by `b43_op_config()`
and cleared by `BSS_CHANGED_BEACON_ENABLED`; the PHY keeps its own copy.
While it is pending `b43_ac_cac_match_gate()` keeps the MAC muted: TX FIFOs
suspended, station row of the address match table without flags,
`B43_MACCTL_AP` off.

### Warnings and scaffolding

`b43_phy_ac_todo()` logs one `b43warn` per site where the driver writes
something it cannot derive; no site calls it at present.

Some values are transcribed from captures rather than derived. On an RF chain
other than the one they were read from they can overdrive the PA, so they are
scaffolding: the FEM control table exists for `femctrl=6` with `femctrl_sub 0`,
the D6220, the DSL-3580L, the tg789vac and the agcombo, for `femctrl=2` with `femctrl_sub 1`, the
MacBookAir6,1, for `femctrl=1` with `femctrl_sub 0`, the archer-t5e, and for
`femctrl=3` with `femctrl_sub 3` (2.4 GHz) and `0` (5 GHz), the Northstar
boards (R7000, EA6900, RT-AC66U B1, and the RT-N18U on sub 3);
`b43_phy_ac_set_regtbl_on_femctrl()` stops with a warning on any other.

- A scaffold is removed by deriving the value, or by proving with captures that
  it is invariant over the whole domain — never because the gate passes.
- A derived value must not be replaced by the constant it reduces to on the
  reference boards: the trace cannot see that regression, so check
  refactors with a source diff too. The converse needs the same proof:
  `0x?724` was taken from `tssifloor5g`, `0x03ff` on every board, until a
  board with the variable removed (the R7000, issue #16) showed a constant.

### Reading a divergence: phase, version, chip, board

The stock driver has two paths where b43 has one, the first attach and a
bring-up on an interface that was already up, and the same function writes
different constants in the two. Rule out the phase before blaming the chip, and
the driver version before blaming the board.

| comparison | isolates |
|---|---|
| D6220 vs DSL-3580L (both 4352) | driver version (7.14.89 vs 6.30) |
| D6220 vs TG789vac v2 (same `wl`) | chip and ucode |
| agcombo vs TG789vac v2 (both 4360) | driver version within 7.14 |

The port reconstructs 7.14; the DSL-3580L can tell a version fork from a
hardware fact and nothing else. Within 7.14 the agcombo runs `switch_channel`'s
phases in the D6220's order: anchored on the first constant write of each, all
17 anchorable phases appear in order. The differences are in repetition (the
gain-cal writes on table `0x0c` recur about 55 times on 7.14.43, once per step
on the D6220), so an agcombo capture is compared as it is, with
`gates.sh --board agcombo`.

## What may be observed

Allowed: hooking the stock driver's hardware I/O accessors (PHY, radio, MMIO,
shared memory, template RAM, OTP, the TX post: hnddma's, or `wlc_txfifo`
where hnddma has no symbols), trapping its raw MMIO, reading the memory the
hardware reads by DMA (descriptors and the buffers they point at, as
`wl-diag` does at the TX post and `wl-mmio-trap` at a TX index write), and
reading the blob's `.rodata`/`.data`. Not allowed: hooking its internal
logic functions.
When a value is needed, the routes are, in order: an I/O accessor that is or
can be covered; DMA memory at the point the hardware is handed it; an iovar
from outside; a table in `.rodata`. If none is enough, the unknown stays
open.
