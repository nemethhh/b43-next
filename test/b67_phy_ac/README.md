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
firmware's own state in shared memory, which the driver does not write. An
init or a switch runs from its chanspec's shared memory write to the MAC's
enable after it, with the chanspec programmed before it; a calibration
(`b67_phy_ac_calibrate()`) from the TX power control's reads to the MAC's
enable, after an up as an AP or the way back of the scan. The score is how
many of the capture's ops the harness emits, in order (`trace.py score`, a
diff); `check` fails under 99.9% for an init, a switch and a calibration,
and under 99.3% for an up as an AP.

| segment | ops | score |
|---|---|---|
| init, 36 | 42607 | 100% |
| switches, 24 of the scan | 21324-21329 | 19 at 100%, 5 at 99.98% |
| way back to 36 | 21329 | 99.96% |
| ups as an AP, 10 at 20 MHz, 4 at 40, 5 at 80 | 42884-42930 | 99.40% to 99.57% |
| calibrations, 9 at 20 MHz, 4 at 40, 5 at 80 | 24750-54513 | 14 at 100%, the others at 99.99% or more |
| temperature readings, before a calibration and the watchdog's | 1022 | 100% |
| the MAC's up (`b67_lmac_reset()`, `_init()`), with `B67_FW_DIR` | 2690 | 95.50% |
| the MAC's enable after the PHY's init (`b67_lmac_enable()`) | 14 | 100% |

Four ops of five switches are the second start index of the TX power loops
(`phy_ac.c`, "Not here"); the way back reads the TSF twice elsewhere, in
between. An up as an AP has also the values that the firmware measures as
the AP runs, and the start index it writes first (`phy_ac.c`, "Not here");
an `apr` is one after an up on a DFS channel, with the radar detector armed.
The first up after the firmware's boot (`00` of each sweep) is not one. A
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
