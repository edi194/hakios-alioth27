#!/usr/bin/env python3
"""camsensor_v2.py on a Parameter Parser V2 module made here: the driver's probe fields, one mode, the
power sequences (CUSTOM3/RESET renumbered as RWCTAB02 has them), stream/group-hold tables and the
test pattern exported, and read back as the kernel reads them (struct ctab_head and the rest,
drivers/board/camera.c). Nothing of a phone's module is needed: the vendor's are never in the tree.
"""
import struct
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'components/camera/tools'))
import camsensor_v2

HEADER = b'QTI Chromatix Header'
V2 = b'Parameter Parser V2.0.0'


class Module:
    """A V2 module: the symbols and the data they point into, laid out as the reader expects."""

    def __init__(self):
        self.symbols = []
        self.pool = bytearray()

    def add(self, name, blob):
        sid = len(self.symbols) + 1
        ref = len(self.pool)
        self.pool += blob
        self.symbols.append((sid, name, ref, len(blob)))
        return sid

    def bytes(self):
        sym = b''.join(struct.pack('<Q', sid) + name.encode().ljust(40, b'\0') + struct.pack('<QQQ', 0, ref, size)
                       for sid, name, ref, size in self.symbols)
        sym_at, pool_at = 0x100, 0x100 + len(sym)
        data = bytearray(pool_at + len(self.pool))
        data[:len(HEADER)] = HEADER
        data[0x50:0x50 + len(V2)] = V2
        struct.pack_into('<II', data, 0x98, 0xA0, 3)
        struct.pack_into('<QQQ', data, 0xA0, 0, sym_at, len(sym))
        struct.pack_into('<QQQ', data, 0xA0 + 24, 1, pool_at, len(self.pool))
        struct.pack_into('<QQQ', data, 0xA0 + 48, 2, 0, 0)
        data[sym_at:sym_at + len(sym)] = sym
        data[pool_at:] = self.pool
        return bytes(data)


def module():
    m = Module()
    regs = m.add('registerData', struct.pack('<2Q', 0x1234, 0x5678))
    delay = m.add('delayUs', struct.pack('<Q', 7))
    entry = struct.pack('<10Q', 0, 0, 0x0100, 2, regs, 2, 2, 0, 1, delay)
    regsetting = m.add('regSetting', entry)
    stream = m.add('streamConfiguration', struct.pack('<8Q', 0, 0x2b, 0, 0, 4000, 3000, 10, 0))
    resolution = bytearray(0x130)
    words = [0] * 38
    words[0], words[1], words[2] = 3, 1, stream       # RGGB, one stream
    words[3], words[4], words[7] = 4000, 3300, 100000000
    words[11], words[14], words[15] = 4, 20, 0         # four D-PHY lanes, settle 20
    words[18], words[19] = 1, regsetting
    struct.pack_into('<38Q', resolution, 0, *words)
    struct.pack_into('<d', resolution, 80, 30.0)
    resdata = m.add('resolutionData', bytes(resolution))
    version = m.add('sensorVersion', struct.pack('<Q', 0))
    resinfo = m.add('resolutionInfo', struct.pack('<4Q', 0, version, 1, resdata))
    init = m.add('initSettings', struct.pack('<3Q', 0, 1, regsetting))
    gain = m.add('regToRealGain', struct.pack('<Q', 0))
    power = m.add('powerSetting', struct.pack('<3Q', 0, 19200000, 1) + struct.pack('<3Q', 9, 1, 2))
    power_down = m.add('powerSetting', struct.pack('<3Q', 9, 0, 2) + struct.pack('<3Q', 0, 0, 1))
    lanes = m.add('laneAssign', struct.pack('<Q', 0x3210))
    tpg = m.add('testPatternData', struct.pack('<3Q', 0, 1, regsetting))
    name = m.add('sensorName', b'test\0')
    driver = [name, 0x20, 2, 2, 0x16, 0x582, 0xffff, 0, 2, power, 2, power_down, 1, resinfo, 1, init, gain,
              1, regsetting, 1, regsetting, 1, regsetting, 1, regsetting, tpg]
    m.add('sensorDriverData', struct.pack(f'<{len(driver)}Q', *driver))
    return m


def main():
    with tempfile.TemporaryDirectory() as tmp:
        path, out = Path(tmp) / 'module.bin', Path(tmp) / 'out.tab'
        path.write_bytes(module().bytes())
        camsensor_v2.export(path, out)
        d = out.read_bytes()
        assert d[:8] == b'RWCTAB02', d[:8]
        slave, ab, db, ida, cid, mask, lane, modes = struct.unpack_from('<8I', d, 8)
        assert (slave, ab, db, ida, cid, mask, lane, modes) == (0x20, 2, 2, 0x16, 0x582, 0xffff, 0x3210, 1), \
            (slave, ab, db, ida, cid, mask, lane, modes)
        mode = struct.unpack_from('<12I', d, 40)
        assert mode[:2] == (4000, 3000) and mode[4] == 4 and mode[10] == 30000 and mode[11] == 0x2b, mode
        at = 40 + 48 * modes
        for want, steps in (('pwrup', [(0, 19200, 1000), (8, 1, 2000)]), ('pwrdn', [(8, 0, 2000), (0, 0, 1000)])):
            name = d[at:at + 8].rstrip(b'\0').decode()
            count = struct.unpack_from('<I', d, at + 8)[0]
            got = [struct.unpack_from('<HHBBBBI', d, at + 12 + 12 * i)[:2] + (struct.unpack_from('<HHBBBBI', d, at + 12 + 12 * i)[6],)
                   for i in range(count)]
            assert name == want and got == steps, (name, got)
            at += 12 + count * 12
        tables = struct.unpack_from('<I', d, at)[0]
        at += 4
        names = {}
        for _ in range(tables):
            name, count = d[at:at + 8].rstrip(b'\0').decode(), struct.unpack_from('<I', d, at + 8)[0]
            names[name] = count
            for i in range(count):
                address, value, abytes, dbytes, operation, zero, delay_us = struct.unpack_from('<HHBBBBI', d, at + 12 + 12 * i)
                assert (abytes, dbytes, operation, zero, delay_us) == (2, 2, 0, 0, 7), (address, value, abytes, dbytes, operation, zero, delay_us)
            at += 12 + count * 12
        assert names == {'res0': 2, 'init': 2, 'on': 2, 'off': 2, 'holdon': 2, 'holdoff': 2, 'tpgon': 2}, names
        assert at == len(d), (at, len(d))
        print('camsensor_v2_test: ok')


main()
