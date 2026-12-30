#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
The 2.4 GHz values of b67-next/tables_phy_ac_2g.[ch], from the ups of the
AP-344's own firmware (10.28.2, ucode 1128.17924) on 2.4 GHz: trace A of
efw-monitor-dbg, decoded by trace.py, and trace D of the channels that A lacks.

    gen24.py OPS REPO CHANSPEC:LO:HI ... [OPS CHANSPEC:LO:HI ...]
             [--rows OPS CHANSPEC:LO:HI ...]

Each CHANSPEC:LO:HI is an up as an AP of the OPS before it, from its
chanspec's shared memory write to the MAC's enable (the Makefile's UPS_24
and UPS_24_D). Each item of SPEC below names what the driver writes and
where the up writes it: the cells of a table write, or the value of a
register's write, the Nth of its kind in the up. A table must be the same
in every up of the first OPS, or the generation fails: a few bits of six
tables differ from one boot of the firmware to the next (traces A and D). A
register is a field of the bandwidth's row or of the chanspec's: where the
ups of one row differ, the value is measured, and the row gets the value
most of them have. Values that the driver computes from the centre
frequency are in no row: DERIVED checks the formula on every up, or the
generation fails.

The ups of an OPS after --rows give only their chanspecs' rows: the 'row'
items and the DERIVED check. Trace G2 is such a capture: the RT-AC86U's
firmware 10.10.122.20 on 12, 13 and the 40 MHz centres 10 and 11, which
10.28.2 refuses. Its row items are equal to those of A and D on every
chanspec that both have; its tables and bandwidth items are not (another
firmware and board).
"""
import sys

# ------------------------------------------------------------------ spec
#
# ('tab', NAME, ID, OFFSET, CELLS, WIDTH, N): the cells of the Nth write
#   of table ID from OFFSET on, of at least CELLS cells
# ('cells', NAME, ID, OFFSET, CELLS, WIDTH, N): the same of CELLS cells
#   written one by one
# ('bwtab', NAME, ID, OFFSET, CELLS, WIDTH, N): as 'tab', of the writes of
#   WIDTH only, which may be in runs, of each width: the same in every up
#   of the width, NAME[0] of 20 MHz, [1] of 40
# ('widthtab', NAME, ID, OFFSET, CELLS, WIDTH, N): as 'bwtab', but the ups
#   at 20 MHz write CELLS cells, those at 40 MHz twice as many, whose first
#   half is the same: NAME has those of 40 MHz
# ('bw' or 'row', FIELD, KIND, ADDR, MASK, N): the Nth write of register
#   ADDR, of the PHY (P), the radio (R) or shared memory (S), under MASK: a
#   field of the bandwidth's row (struct b67_ac_bw_2g) or of the chanspec's
#   (struct b67_ac_chan_2g)
SPEC = [
    ('tab', 'b67_actab2g_0a_000', 0x0a, 0x000, 32, 16, 0),
    ('tab', 'b67_actab2g_70_000', 0x70, 0x000, 128, 48, 0),
    ('tab', 'b67_actab2g_11_000', 0x11, 0x000, 1, 48, 0),
    ('tab', 'b67_actab2g_11_001', 0x11, 0x001, 1, 48, 0),
    ('cells', 'b67_actab2g_15_000', 0x15, 0x000, 6, 16, 0),
    ('tab', 'b67_actab2g_44_008', 0x44, 0x008, 6, 16, 0),
    ('tab', 'b67_actab2g_44_010', 0x44, 0x010, 7, 16, 0),
    ('tab', 'b67_actab2g_44_010_2', 0x44, 0x010, 7, 16, 5),
    ('tab', 'b67_actab2g_39_000', 0x39, 0x000, 7, 16, 0),
    ('tab', 'b67_actab2g_39_008', 0x39, 0x008, 7, 16, 0),
    ('tab', 'b67_actab2g_39_018', 0x39, 0x018, 7, 16, 0),
    ('tab', 'b67_actab2g_39_020', 0x39, 0x020, 7, 16, 0),
    ('tab', 'b67_actab2g_39_030', 0x39, 0x030, 7, 16, 0),
    ('tab', 'b67_actab2g_39_038', 0x39, 0x038, 7, 16, 0),
    ('tab', 'b67_actab2g_39_048', 0x39, 0x048, 7, 16, 0),
    ('tab', 'b67_actab2g_39_050', 0x39, 0x050, 7, 16, 0),
    ('tab', 'b67_actab2g_145_000', 0x145, 0x000, 119, 16, 0),
    ('tab', 'b67_actab2g_165_000', 0x165, 0x000, 119, 16, 0),
    ('tab', 'b67_actab2g_185_000', 0x185, 0x000, 119, 16, 0),
    ('tab', 'b67_actab2g_1a5_000', 0x1a5, 0x000, 119, 16, 0),
    ('tab', 'b67_actab2g_147_000', 0x147, 0x000, 22, 32, 0),
    ('tab', 'b67_actab2g_167_000', 0x167, 0x000, 22, 32, 0),
    ('tab', 'b67_actab2g_187_000', 0x187, 0x000, 22, 32, 0),
    ('tab', 'b67_actab2g_1a7_000', 0x1a7, 0x000, 22, 32, 0),
    # The TX power control (phy_ac.c's b67_phy_ac_txpwrctrl_setup() and
    # b67_phy_ac_tab30_load())
    ('bwtab', 'b67_actab2g_40_000', 0x40, 0x000, 128, 32, 0),
    ('bwtab', 'b67_actab2g_60_000', 0x60, 0x000, 128, 32, 0),
    ('bwtab', 'b67_actab2g_80_000', 0x80, 0x000, 128, 32, 0),
    ('bwtab', 'b67_actab2g_a0_000', 0xa0, 0x000, 128, 32, 0),
    ('widthtab', 'b67_actab2g_30_e90', 0x30, 0xe90, 40, 32, 0),
    # The LPFs of each RF core (radio_20693.c's b67_radio_20693_lpf_20_40()),
    # some of them measured
    ('bw', 'radio_0e2', 'R', 0x0e2, 0x007f, 0),
    ('bw', 'radio_0e2_2', 'R', 0x0e2, 0x1f80, 1),
    ('bw', 'radio_0e3', 'R', 0x0e3, 0x0033, 0),
    ('bw', 'radio_0ec', 'R', 0x0ec, 0x001f, 0),
    ('bw', 'radio_0ec_2', 'R', 0x0ec, 0x0f80, 1),
    ('bw', 'radio_0ed', 'R', 0x0ed, 0x001f, 0),
    ('bw', 'radio_0e7', 'R', 0x0e7, 0x01ec, 0),
    ('bw', 'radio_0e3_2', 'R', 0x0e3, 0x1f00, 1),
    # Each core's TX path, and two words of the microcode (phy_ac.c's
    # b67_phy_ac_txgain()): they follow a measurement (inference)
    ('bw', 'radio_034', 'R', 0x034, 0x1bff, 0),
    ('bw', 'radio_038', 'R', 0x038, 0x0bff, 0),
    ('bw', 'radio_035', 'R', 0x035, 0x1fff, 0),
    ('bw', 'radio_036', 'R', 0x036, 0x0dff, 0),
    ('bw', 'radio_037', 'R', 0x037, 0x00ff, 0),
    ('bw', 'radio_039', 'R', 0x039, 0x00f0, 0),
    ('bw', 'shm_0190', 'S', 0x0190, 0xffff, 0),
    ('bw', 'shm_0192', 'S', 0x0192, 0xffff, 0),
    # The PLL of each chanspec (radio_20693.c's b67_radio_20693_pll_tune())
    ('row', 'radio_955', 'R', 0x955, 0xffff, 0),
    ('row', 'radio_956', 'R', 0x956, 0xffff, 0),
    ('row', 'radio_962', 'R', 0x962, 0xffff, 0),
    ('row', 'radio_95a', 'R', 0x95a, 0xffff, 0),
    ('row', 'radio_95b', 'R', 0x95b, 0xffff, 0),
    ('row', 'radio_958', 'R', 0x958, 0xffff, 0),
    ('row', 'radio_959', 'R', 0x959, 0xffff, 0),
    ('row', 'radio_957', 'R', 0x957, 0xffff, 0),
    ('row', 'radio_968', 'R', 0x968, 0xffff, 0),
    ('row', 'radio_81f', 'R', 0x81f, 0xffff, 0),
    ('row', 'radio_818', 'R', 0x818, 0xffff, 0),
    ('row', 'radio_813', 'R', 0x813, 0xffff, 0),
    ('row', 'radio_814', 'R', 0x814, 0xffff, 0),
    ('row', 'radio_892', 'R', 0x892, 0xffff, 0),
    ('row', 'radio_893', 'R', 0x893, 0xffff, 0),
    ('row', 'radio_8a1', 'R', 0x8a1, 0xffff, 1),
    ('row', 'radio_8a2', 'R', 0x8a2, 0xffff, 1),
    ('row', 'radio_8a3', 'R', 0x8a3, 0xffff, 1),
    ('row', 'radio_8a4', 'R', 0x8a4, 0xffff, 1),
    ('row', 'radio_cc1', 'R', 0xcc1, 0xffff, 0),
    ('row', 'radio_cca', 'R', 0xcca, 0xffff, 0),
    ('row', 'radio_c44', 'R', 0xc44, 0xffff, 0),
    ('row', 'radio_c47', 'R', 0xc47, 0xffff, 0),
    ('row', 'radio_c4d', 'R', 0xc4d, 0xffff, 0),
    ('row', 'radio_cb1', 'R', 0xcb1, 0xffff, 0),
    ('row', 'radio_cbb', 'R', 0xcbb, 0xffff, 0),
    ('row', 'radio_c52', 'R', 0xc52, 0xffff, 0),
    ('row', 'radio_c61', 'R', 0xc61, 0xffff, 0),
    # Of the width (phy_ac.c's b67_phy_ac_chan_regs())
    ('bw', 'radio_c3c', 'R', 0xc3c, 0x0e00, 0),
    ('row', 'radio_e08', 'R', 0xe08, 0x0080, 1),
    ('row', 'radio_e04', 'R', 0xe04, 0x0160, 0),
]

# Of the centre frequency f in MHz: what the driver computes, by register
def centre(cs):
    return 2407 + 5 * (cs & 0xff)


def rdiv(a, b):
    return (a + b // 2) // b


DERIVED = {
    ('P', 0x0602): lambda cs: rdiv(80 << 29, 3 * centre(cs)) >> 16,
    ('P', 0x0603): lambda cs: rdiv(80 << 29, 3 * centre(cs)) & 0xffff,
    ('P', 0x1636): lambda cs: (centre(cs) << 16) // 5 & 0xffff,
    ('R', 0x810): lambda cs: (centre(cs) * 3 << 16) // 10 >> 16,
    ('R', 0x811): lambda cs: (centre(cs) * 3 << 16) // 10 & 0xffff,
    ('R', 0x953): centre,
}

# ------------------------------------------------------------------ ops

def segment(ops, lo, hi):
    """The ops of seq LO to HI: (kind, addr, value)"""
    out = []
    for f in ops:
        s = int(f[0], 16)
        if s < lo:
            continue
        if s >= hi:
            break
        out.append(f)
    return out


def writes(seg):
    """Table runs and register writes of a segment, in order"""
    runs, regs = [], []
    tid = off = None
    run = None
    hi = None
    wide = []
    for f in seg:
        k = f[2]
        if k == 'PHY.WR':
            a = int(f[3][2:], 16)
            v = int(f[4][2:], 16)
            if a == 0x0d:
                tid, run = v, None
            elif a == 0x0e:
                off = v
                run = [tid, off, None, []]
                runs.append(run)
            elif a == 0x10 and run:
                hi = v
            elif a == 0x0f and run:
                if hi is not None:
                    run[2] = 32
                    run[3].append(hi << 16 | v)
                    hi = None
                else:
                    run[2] = 16
                    run[3].append(v)
            elif a == 0x11 and run:
                wide.append(v)
                if len(wide) == 3:
                    run[2] = 48
                    run[3].extend(wide)
                    wide = []
            else:
                regs.append(('P', a & 0x3fff if a & 0x4000 else a, v))
        elif k == 'RAD.WR':
            regs.append(('R', int(f[3][2:], 16), int(f[4][2:], 16)))
        elif k == 'OBJ.WR' and f[3] == 'sel=1' and f[6] != 'v=????':
            regs.append(('S', int(f[4][2:], 16), int(f[6][2:], 16)))
    return runs, regs


def key(item):
    return (item[0], item[1])


def take(item, runs, regs, bw):
    if item[0] == 'cells':
        _, name, tid, off, n, width, nth = item
        cells = []
        for o in range(off, off + n):
            found = [r for r in runs if r[0] == tid and r[1] == o and r[3]]
            if len(found) <= nth:
                sys.exit(f'{name}: no write {nth} of table {tid:#x} at {o:#x}')
            cells.append(found[nth][3][0])
        return tuple(cells)
    if item[0] in ('bwtab', 'widthtab'):
        _, name, tid, off, n, width, nth = item
        if item[0] == 'widthtab':
            n <<= bw
        # The Nth WIDTH bit writes from OFFSET on, run after run: the up
        # writes some of them at 16 bits first, and some in blocks
        cells = []
        while len(cells) < n:
            o = off + len(cells)
            found = [r for r in runs
                     if r[0] == tid and r[1] == o and r[2] == width and r[3]]
            if len(found) <= nth:
                sys.exit(f'{name}: no write {nth} of table {tid:#x} at {o:#x}')
            cells += found[nth][3]
        return tuple(cells[:n])
    if item[0] == 'tab':
        _, name, tid, off, n, width, nth = item
        found = [r for r in runs if r[0] == tid and r[1] == off and r[3]]
        if len(found) <= nth:
            sys.exit(f'{name}: no write {nth} of table {tid:#x} at {off:#x}')
        cells = found[nth][3]
        size = n * 3 if width == 48 else n
        if found[nth][2] != width or len(cells) < size:
            sys.exit(f'{name}: {len(cells)} cells of {found[nth][2]} bits')
        return tuple(cells[:size])
    _, name, kind, addr, mask, nth = item
    found = [v for k, a, v in regs if k == kind and a == addr]
    if len(found) <= nth:
        sys.exit(f'{name}: no write {nth} of {kind} {addr:#x}')
    return found[nth] & mask

# ---------------------------------------------------------------- output

def scan(ops, cs, lo, hi, spec):
    """The items of SPEC of the up of CS from LO to HI"""
    runs, regs = writes(segment(ops, lo, hi))
    for (kind, addr), fn in DERIVED.items():
        for k, a, v in regs:
            if k == kind and a == addr and v != fn(cs):
                sys.exit(f'{cs:#06x}: {kind} {addr:#x} = {v:#x}, '
                         f'not {fn(cs):#x}')
    return {key(it): take(it, runs, regs, (cs >> 11 & 7) - 2) for it in spec}


def c_array(name, width, cells):
    ctype = 'u32' if width == 32 else 'u16'
    per = 4 if width == 32 else 8
    fmt = '0x%08x' if width == 32 else '0x%04x'
    lines = [f'const {ctype} {name}[{len(cells)}] = {{']
    for i in range(0, len(cells), per):
        lines.append('\t' + ', '.join(fmt % c for c in cells[i:i + per]) +
                     ',')
    lines.append('};')
    return lines


def main():
    repo = sys.argv[2]
    caps = []
    rows_only = False
    for a in sys.argv[1:2] + sys.argv[3:]:
        if a == '--rows':
            rows_only = True
            continue
        if ':' not in a:
            caps.append((a, rows_only, []))
            continue
        cs, lo, hi = (int(x, 16) for x in a.split(':'))
        caps[-1][2].append((cs, lo, hi))
    # ups and got: the ups of all items; rups and rgot: those of the rows
    ups, got, first = [], [], len(caps[0][2])
    rups, rgot = [], []
    row_spec = [it for it in SPEC if it[0] == 'row']
    for path, only, cups in caps:
        ops = [l.split() for l in open(path) if not l.startswith('MARK')]
        for cs, lo, hi in cups:
            if only:
                rups.append((cs, lo, hi))
                rgot.append(scan(ops, cs, lo, hi, row_spec))
            else:
                ups.append((cs, lo, hi))
                got.append(scan(ops, cs, lo, hi, SPEC))


    c, h = [], []
    for it in SPEC:
        vals = {g[key(it)] for g in got[:first]}
        if it[0] in ('bw', 'row'):
            continue
        if it[0] in ('tab', 'cells'):
            if len(vals) != 1:
                sys.exit(f'{it[1]}: not the same in every up')
            width = it[5]
            cells = vals.pop()
            if width == 48:
                width = 16
            c += c_array(it[1], width, cells) + ['']
            h.append(f"extern const {'u32' if width == 32 else 'u16'} "
                     f'{it[1]}[{len(cells)}];')
    def per_width(it):
        # The cells of the 20 MHz ups and of the 40 MHz ones
        per_bw = {}
        for (cs, _, _), g in zip(ups, got):
            per_bw.setdefault((cs >> 11 & 7) - 2, set()).add(g[key(it)])
        if sorted(per_bw) != [0, 1] or \
           any(len(v) != 1 for v in per_bw.values()):
            sys.exit(f'{it[1]}: not the same in every up of a width')
        return per_bw[0].pop(), per_bw[1].pop()

    for it in SPEC:
        width = it[5]
        if it[0] == 'widthtab':
            cells_20, cells = per_width(it)
            if cells_20 != cells[:it[4]]:
                sys.exit(f'{it[1]}: 20 MHz is not the first half of 40 MHz')
            c += c_array(it[1], width, cells) + ['']
            h.append(f'extern const u32 {it[1]}[{len(cells)}];')
        elif it[0] == 'bwtab':
            rows = per_width(it)
            c.append(f'const u32 {it[1]}[2][{len(rows[0])}] = {{')
            for cells in rows:
                arr = c_array('x', width, cells)
                c += ['\t{'] + ['\t' + l for l in arr[1:-1]] + ['\t},']
            c += ['};', '']
            h.append(f'extern const u32 {it[1]}[2][{len(rows[0])}];')
    for kind, struct, arr in (('bw', 'b67_ac_bw_2g', 'b67_ac_bws_2g'),
                              ('row', 'b67_ac_chan_2g', 'b67_ac_chans_2g')):
        items = [it for it in SPEC if it[0] == kind]
        seen = {}
        both = zip(ups + rups, got + rgot) if kind == 'row' else zip(ups, got)
        for (cs, _, _), g in both:
            k = (cs >> 11 & 7) - 2 if kind == 'bw' else cs & ~0x0700
            seen.setdefault(k, []).append([g[key(it)] for it in items])
        # A field that the ups of one row disagree on is measured: the
        # value of most of them, or of the first
        rows = {}
        for k, rs in seen.items():
            rows[k] = []
            for i, it in enumerate(items):
                vals = [r[i] for r in rs]
                best = max(vals, key=vals.count)
                if len(set(vals)) > 1:
                    print(f'{it[1]} at {k:#x}: {[hex(v) for v in vals]}, '
                          f'measured: {best:#x}', file=sys.stderr)
                rows[k].append(best)
        h += ['', f'struct {struct} {{']
        if kind == 'row':
            h.append('\tu16 chanspec;')
        h += [f'\tu16 {it[1]};' for it in items] + ['};']
        h.append(f'extern const struct {struct} {arr}[{len(rows)}];')
        c += [f'const struct {struct} {arr}[{len(rows)}] = {{']
        for k in sorted(rows):
            c.append('\t{')
            if kind == 'row':
                c.append(f'\t\t.chanspec = 0x{k:04x},')
            c += [f'\t\t.{it[1]} = 0x{v:04x},'
                  for it, v in zip(items, rows[k])]
            c.append('\t},')
        c += ['};', '']
    write(repo + '/b67-next/tables_phy_ac_2g.c', HEAD_C + c[:-1])
    write(repo + '/b67-next/tables_phy_ac_2g.h', HEAD_H + h + TAIL_H)


HEAD_C = """// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The 2.4 GHz tables and rows of the AC-PHY of the BCM4366c0: generated by
 * test/b67_phy_ac/gen24.py from the ups of the AP-344's own firmware, and
 * the rows of 12 and the 40 MHz centre 10 from the RT-AC86U's
 */

#include "tables_phy_ac_2g.h"

""".splitlines()

HEAD_H = """/* SPDX-License-Identifier: GPL-2.0 */
/* Generated by test/b67_phy_ac/gen24.py: do not edit */
#ifndef B67_TABLES_PHY_AC_2G_H_
#define B67_TABLES_PHY_AC_2G_H_

#include <linux/types.h>
""".splitlines()

TAIL_H = ['', '#endif /* B67_TABLES_PHY_AC_2G_H_ */']


def write(path, lines):
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
