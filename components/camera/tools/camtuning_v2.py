#!/usr/bin/env python3
"""A camera's colour tuning, as libhakios-media's processor reads it (components/camera/src/camera_isp.c,
isp_load_tuning), out of a "Parameter Parser V2.0.0" tuning file -- the Redmi K40's, an SM8250's:
camtuning.py dispatches by the file's header and comes here for V2.

usage: camtuning_v2.py TUNED.bin OUT.isp     (camtuning_v2.py TUNED.bin -   lists what is there only)

A V2 module is read by camsensor_v2.py beside this one: the symbols are 64-bit, and so is every scalar
field of a structure -- a float in the low half of its eight bytes -- while arrays of floats stay packed.
The trees are Chromatix's: mod_<m>_led_idx_data { led, regions, symbol } (24 bytes, the flash first),
mod_<m>_aec_data { lux index from, to, gain from, to, ranges, symbol } (48 bytes) and
mod_<m>_cct_data { CCT from, to, then the values, packed }.

The two modules taken are cc13 (the colour matrix) and lsc34 (lens shading), as camtuning.py takes them
of a V3 file: the first tree that is not the identity -- a V2 file holds a module once for each of its
uses, the IPE's and the IFE's. The AWB's reference lights (refPtV1) are taken where there are the ten
known, each with its colour temperature; else none.

OUT.isp: "RWCISP02"; the number of the matrices' light ranges and per range { lux index from, to (two
floats), the number of temperature ranges, per range { CCT from, to, the matrix (9 floats) } }; the same
for the lens shading, with per temperature range { CCT from, to, R, Gr, Gb, B grids (17 x 13 floats
each) }; the number of reference lights and each { R/G, B/G, CCT }.
"""
import struct
import sys
from pathlib import Path

import camsensor_v2 as v2

GRID = 17 * 13
REFERENCE_CCTS = (10000, 7500, 6500, 5000, 4150, 4000, 3800, 2850, 2300, 1900)


def slot_float(q):
    """A V2 scalar: a float in the low 32 bits of its 64-bit slot."""
    return struct.unpack('<f', struct.pack('<I', q & 0xffffffff))[0]


def trees(data, pool, syms, name, floats):
    """Every tree of the module: [(lux from, lux to, [(cct from, cct to, values)])], without the flash."""
    out = []
    for sid, s in sorted(syms.items()):
        if s['name'] != 'mod_%s_led_idx_data' % name:
            continue
        led = v2.value(data, pool, s)
        entry = next((e for e in struct.iter_unpack('<3Q', led) if e[0] == 0), None)
        if entry is None:
            continue
        _, regions, aec_sid = entry
        aec = v2.value(data, pool, syms[aec_sid])
        tree = []
        for i in range(regions):
            lux_from, lux_to, _, _, n, cct_sid = struct.unpack_from('<6Q', aec, 48 * i)
            cct = v2.value(data, pool, syms[cct_sid])
            size = len(cct) // n
            ranges = []
            for j in range(n):
                c_from, c_to = struct.unpack_from('<2Q', cct, size * j)
                values = struct.unpack_from('<%df' % floats, cct, size * j + 16)
                ranges.append((slot_float(c_from), slot_float(c_to), values))
            tree.append((slot_float(lux_from), slot_float(lux_to), ranges))
        out.append(tree)
    return out


def references(data, pool, syms):
    """[(R/G, B/G, CCT)] of the AWB's reference lights, or [] where they are not the ten known."""
    s = next((s for s in syms.values() if s['name'] == 'refPtV1'), None)
    if s is None:
        return []
    q = struct.unpack('<%dQ' % (s['size'] // 8), v2.value(data, pool, s))
    f = [slot_float(x) for x in q]
    points = [(f[i], f[i + 1]) for i in range(6, len(f) - 1, 2) if f[i] > 0 and f[i + 1] > 0]
    if len(points) != len(REFERENCE_CCTS):
        return []
    return [(rg, bg, cct) for (rg, bg), cct in zip(points, REFERENCE_CCTS)]


def identity(m):
    return all(abs(m[i] - (1.0 if i in (0, 4, 8) else 0.0)) < 1e-4 for i in range(9))


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    data, pool, _, syms = v2.load_module(argv[0])
    ccm = next((t for t in trees(data, pool, syms, 'cc13', 9)
                if not all(identity(v) for _, _, r in t for _, _, v in r)), [])
    # (V2 keeps each channel's grid as 222 floats: the 17 x 13 and one more; R, Gr, Gb, B, as camtuning.py has them)
    lsc = [[(lf, lt, [(cf, ct, tuple(x for c in range(4) for x in v[c * (GRID + 1):c * (GRID + 1) + GRID]))
                      for cf, ct, v in r]) for lf, lt, r in t] for t in trees(data, pool, syms, 'lsc34', 4 * (GRID + 1))]
    lsc = next((t for t in lsc if not all(abs(x - 1.0) < 1e-4 for _, _, r in t for _, _, v in r for x in v)), [])
    refs = references(data, pool, syms)
    for what, tree in (('colour matrix', ccm), ('lens shading', lsc)):
        for lux_from, lux_to, ranges in tree:
            for cct_from, cct_to, v in ranges:
                shown = (' '.join('%.3f' % x for x in v) if what == 'colour matrix' else
                         'corner gains R %.2f Gr %.2f Gb %.2f B %.2f' % tuple(v[c * GRID] for c in range(4)))
                print('%-13s lux index %4.0f-%-4.0f CCT %5.0f-%-5.0f %s' % (what, lux_from, lux_to, cct_from, cct_to, shown))
    print('reference lights: %d' % len(refs))
    if argv[1] == '-':
        return
    out = bytearray(b'RWCISP02')
    for tree in (ccm, lsc):
        out += struct.pack('<I', len(tree))
        for lux_from, lux_to, ranges in tree:
            out += struct.pack('<2fI', lux_from, lux_to, len(ranges))
            for cct_from, cct_to, v in ranges:
                out += struct.pack('<2f%df' % len(v), cct_from, cct_to, *v)
    out += struct.pack('<I', len(refs))
    for ref in refs:
        out += struct.pack('<3f', *ref)
    Path(argv[1]).write_bytes(out)
    print('camtuning_v2: %s: %u bytes' % (argv[1], len(out)))


if __name__ == '__main__':
    main(sys.argv[1:])
