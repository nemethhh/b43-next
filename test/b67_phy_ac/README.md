# b67's AC-PHY against the BCM4366c0's firmware

`b67-next/phy_ac.c`, `phy_ac_cal.c`, `radio_20693.c` and `tables_phy_ac.c`
compiled as they are, against the kernel headers (as `../integration`, with
`K` and `KG`), on a bus that logs every access of the 802.11 core's window and answers each
read with the value the capture read at the same register, in order. The captures are
those of `$TRACES/bcm43664-rev4/askey-rtv1907/traces`, the accesses of the
chip's own ARM, its firmware 10.10.122.309:

- `efw-full`: from the boot to a scan of the 5 GHz channels at 20 MHz;
- `efw-sweep` and `efw-sweep-dfs20`: ups as an AP (`capture_efw_ap.sh`) on
  chanspecs at 20, 40 and 80 MHz.

```sh
test/linked.sh TRACES bcm43664-rev4/askey-rtv1907/traces/efw-full \
    bcm43664-rev4/askey-rtv1907/traces/efw-sweep \
    bcm43664-rev4/askey-rtv1907/traces/efw-sweep-dfs20
make -C test/b67_phy_ac check   # each segment scored
make -C test/b67_phy_ac gen     # the generated tables, again
```

A segment is an up's PHY init, a switch of the scan, a calibration, a
reading of the temperature (`b67_phy_ac_tempsense()`) or the MAC's up from
the core's reset (`lmac.c`). The MAC's needs
rev 65's firmware files, which `scripts/b67-fwcutter.py` extracts and the
tree does not hold: `B67_FW_DIR` names their directory. Its misses are the
firmware's own state in shared memory, which the driver does not write.
`B67_NVRAM=FILE:DOMAIN` gives the harness a board's brcmfmac NVRAM file, for
its radio on PCI bus 1 of DOMAIN, so that b67 takes the board's data from it.
An init or a switch runs from its chanspec's shared memory write to the MAC's
enable after it, with the chanspec programmed before it; a calibration
(`b67_phy_ac_calibrate()`) from the TX power control's reads to the MAC's
enable, after an up as an AP or the way back of the scan. The score is how
many of the capture's ops the harness emits, in order (`trace.py score`, a
diff); `check` fails under 99.9% for an init, a switch and a calibration,
and under 99.3% for an up as an AP. The scores of 2026-12-20, on this
tree (the MAC's up: of an earlier date):

| segment | ops | score |
|---|---|---|
| init, 36 | 42607 | 100% |
| switches, 24 of the scan | 21324-21329 | 19 at 100%, 5 at 99.98% |
| way back to 36 | 21329 | 99.96% |
| ups as an AP, 10 at 20 MHz, 4 at 40, 5 at 80 | 42884-42930 | 99.40% to 99.57% |
| calibrations, 9 at 20 MHz, 4 at 40, 5 at 80 | 24750-54513 | 14 at 100%, the others at 99.99% or more |
| temperature readings, before a calibration and the watchdog's | 1022 | 100% |
| the MAC's up (`b67_lmac_reset()`, `_init()`), with `B67_FW_DIR` | 2690 | 95.46% |
| the MAC's enable after the PHY's init (`b67_lmac_enable()`) | 14 | 100% |

Four ops of five switches are the second start index of the TX power loops
(`phy_ac.c`, "Not here"); the way back reads the TSF twice elsewhere, in
between. An up as an AP has also the values that the firmware measures as
the AP runs, and the start index it writes first (`phy_ac.c`, "Not here");
an `apr` is one after an up on a DFS channel, with the radar detector armed.
The first up after the firmware's boot (`00` of each sweep) is not one.
The harness builds b67 with `B43_NEXT_B67_DFS=y`, so that b67 arms the
detector on the DFS chanspecs with known thresholds, as the firmware
does; `make check B43_NEXT_B67_DFS=n` gives the default build's writes. A
calibration starts from the nominal TX gain of the chanspec before it: of
its up, or of the switch before the way back (144). Two to four ops of four
at 80 MHz are the means of the TX FIR's inferred rule (`phy_ac_cal.c`).

`check` also runs `check-guard`: a calibration called with the MAC enabled
must fail before any access, and the init after it too (the state guards of
`lmac.h`, as b43's AC-PHY has them).

`make gen` takes the sites of the captures from trace-tools' `efw-sites`
(`test/linked.sh TRACE_TOOLS src`), which knows the captures: their seq
ranges and the accessor PCs of this firmware build. `gen.py` derives from
them `tables_phy_ac.[ch]` and the rows of `radio_20693.[ch]`, the tables,
each chanspec's row and each bandwidth's values, and checks on every row
the values the driver computes from the centre frequency: see its header.
`phy_ac.c` is written by hand, its phases named, and `check` holds it to
the captures.

## 2.4 GHz

`EFW24` names a capture of efw-monitor-dbg on the Aruba AP-344's 2.4 GHz
radio, its own firmware 10.28.2 (ucode 1128.17924): trace A, `efw-2g` of
aleferri/b43-next-traces#12. With it, `check` also scores its six ups as an
AP (`UPS_24`) and the calibration after each (`CALS_24`). `EFW24_D` names
trace D of the same firmware and board: the channels 2 to 10 and the 40 MHz
centres 5 to 8 that A lacks, and repeats (`UPS_24_D`, `CALS_24_D`). Trace D
is not public. `EFW24_E` names trace E: the same firmware as a station, in
passive scans of 1 to 11; `check` scores its switches (`SWS_24_E`,
`SCANS_24_E`). Trace E is not public either. `EFW24_G2` names trace G2:
the RT-AC86U's own firmware 10.10.122.20 as an AP on 12 and the 40 MHz
centre 10, which 10.28.2 refuses (`UPS_24_G2`). It is not public. `make
gen24` writes `tables_phy_ac_2g.[ch]` from the ups of A and D, and only the
rows of G2's ups (`gen24.py --rows`).

```sh
make -C test/b67_phy_ac check EFW24=.../ap-2g.txt.gz EFW24_D=.../D-trace.txt.gz \
	EFW24_E=.../E-trace.txt.gz
```

| segment | ops | score |
|---|---|---|
| ups on 1 to 11 at 20 MHz | 40065-40180 | 95.55% to 96.18% |
| ups on the centres 3 to 9 at 40 MHz | 40144-40230 | 95.43% to 96.10% |
| calibrations at 20 MHz | 29608-30535 | 96.90% to 97.02% |
| calibrations at 40 MHz | 30342-32073 | 97.03% to 97.19% |
| switches back to 1 after a scan | 20073-20185 | 94.02% to 94.05% |
| switches within a scan | 16666-16689 | 92.25% to 92.38% |

The misses are 10.28's own steps and values, which trace C of 10.28 on
5 GHz has too and which b67 does as 10.10 does: see the Makefile's
`MIN_24`. Within a scan the firmware skips the reload of the RX gain
tables and the AGC's second setting; b67 does the full switch there too
(`MIN_24_SCAN`).

## 160 MHz

`EFW160` names the first trace of the RT-AC86U's 5 GHz radio as a station of a
160 MHz AP, its own firmware 10.28.2 (`asus-rt-ac86u` `efw-5g-sta160`,
`sta-160-1`; not public yet, aleferri/b43-next-traces#14). With it, `check`
runs `check-160`: the switch from 36/20 to 36/160, one back to 40/20, and the
calibration at 160 MHz.

| segment | ops | score | registers with all writes as the capture |
|---|---|---|---|
| switch, 20 to 160 MHz | 22345 | 81.68% | 207 of 207 |
| switch, 160 to 20 MHz | 18610 | 82.17% | 131 of 131 |
| calibration | 31738 | 97.37% | 64 of 64 |

The misses are 10.28's own, as on 2.4 GHz: a switch of the same trace within
20 MHz has 85.0% with the board's NVRAM file, and these two 85.6% and 85.3%.
A wrong half or core is less than that, so the registers of the PLLs, the LOs,
the resamplers and the calibration's results are compared one by one
(`trace.py writes`).

## The RT-AC86U, with the board's NVRAM file

The ASUS RT-AC86U has two BCM4366c0 radios on PCI: a BCM43666 (chip
0xaa92 rev 4) on 2.4 GHz in domain 0, and a BCM43664 on 5 GHz in domain
1. Its captures are efw-monitor-dbg traces of the firmware 10.28.2
(ucode 1128.17924) on each radio, one boot for each NVRAM variant: the
board's brcmfmac file with one key set changed (boardflags4,
sw_rxchain_mask, sw_txchain_mask, rxchain, the rxgains entries). Each
boot is an AP at 2 dBm: on 2.4 GHz at 1/20, then 1 HT40+ (chanspec
1803), after which hostapd went back to 20 MHz with a short up on 1001;
on 5 GHz at 36/20, 38/40 and 42/80.
They are not public yet (TODO: aleferri/b43-next-traces#14), and `check`
does not run them.

A window is an up, from the chanspec's shared memory write to the MAC's
enable, or a calibration: a suspend of more than 20000 ops after an
up's enable, to the enable. Each is run with the boot's own NVRAM file,
the oracle and the score as `check` makes them:

```sh
B67_NVRAM=A0.txt:0 ./b67-phy-ac build/w.oracle init 1001 1001
B67_NVRAM=R0a.txt:1 ./b67-phy-ac build/w.oracle cal d826 d826
```

The scores of 2026-12-20, on this tree:

| segment | windows (boots) | ops | score |
|---|---|---|---|
| 2.4 GHz ups, 1001 three times and 1803 | 68 (17) | 39200-40187 | 92.39% to 93.75% |
| 2.4 GHz short up after 1803 (run as a full init) | 16 (16) | 20973-21444 | 84.81% to 85.00% |
| 5 GHz ups at 20 MHz (d024) | 27 (9) | 42539-42968 | 91.34% to 93.42% |
| 5 GHz ups at 40 MHz (d826) | 18 (9) | 42532-43027 | 90.69% to 92.70% |
| 5 GHz ups at 80 MHz (e02a) | 9 (9) | 42847-43148 | 90.85% to 92.32% |
| 2.4 GHz calibrations, R8 apart | 22 (11) | 29293-36169 | 96.12% to 97.16% |
| R8's calibrations | 4 (1) | 12355-62339 | 32.11% to 52.45% |
| 5 GHz calibrations, 20, 40 and 80 MHz | 15 (5) | 29603-58721 | 97.62% to 98.52% |

The boots are: 2.4 GHz A0, A0r, A7, A12, G1, R0-R4 and R6-R12; 5 GHz
R0a, R5, Q0, Q6, Q15, F1, Y1, E1 and E2. The misses include 10.28's own
steps, as on the AP-344 (`MIN_24`), and the open items of
[`docs/b67-4366c0-todo.md`](../../docs/b67-4366c0-todo.md) (inference:
not counted one by one).

These captures guided the implementation. The board data rules (the FEM
control table, the estimated TX power tables, 0x06f9, the chain masks,
both AGC settings' 0x06e2/0x06e4, the calibration's RX core setstate and
its RX IQ search) were fitted on these boots, so the table above shows
the fit, not an independent test. Checks independent of the fit:

- `check`, and `check` with the AP-344's trace A (its six ups and
  calibrations), give the same results as before the RT-AC86U changes
  (2026-12-20). These run without `B67_NVRAM`, so they check the
  default path only. Traces D and E were not run.
- The FEM control table and the estimated TX power tables, found on the
  RT-AC86U, gave the firmware's values on the AP-344's 2.4 and 5 GHz
  traces with the AP-344's NVRAM file, when they were made (their
  commits).
- 0x06f9 (trisoa + 4) was found on 5 GHz, then traced on 2.4 GHz for all
  16 values (G1-G4), before b67 used it there.
- The bands from the board's devid: against a boot for each devid from
  0x4300 to 0x43ff.

Replay defaults that change the result: the harness answers each
register's reads in their order. So a change in how often b67 reads
0x019e moves the score of the short up after 1803, which has no gate
init, by up to 0.2%, and b67 stops in R8's calibrations at a 0x0403 poll
that has no more reads. The short up is run as a full init. The RX core
setstate before each calibration was scored with a local mode of the
harness that is not in the tree: 59 of 74 ops (58 of 73 in three) in
each of 40 calibrations of 17 boots.
