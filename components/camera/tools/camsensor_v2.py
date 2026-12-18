#!/usr/bin/env python3
"""The register tables of a camera sensor from a CamX "Parameter Parser V2.0.0" module file, as
camsensor.py makes them from a V3 one (the same "RWCTAB02" the kernel's camera driver reads).

camsensor.py dispatches by the file's header: V2 modules (the Redmi K40's, an SM8250's) come here.
A V2 module is a "QTI Chromatix Header" / "Parameter Parser V2.0.0" file: at 0x98 a directory of three
sections { type, offset, size } -- symbols, the data they point into, and a third. A symbol is 72
bytes { id u64, name[40], kind u64, ?, ref u64, size u64 }, its data at pool + ref; the sensor
driver's structure is a 64-bit word array at the start of the data, its strings and arrays named by
symbol ids. A register setting ("regSetting") is an array of 80-byte elements { slave present, slave
symbol, address, data count, data symbol, address bytes, data bytes, operation (0 write), delay
present, delay symbol }, the values and the delay found through their symbols.

The driver data's sensor versions (resolutionInfo) each have their modes and an initialisation table
(initSettings, selected by the same version); without --sensor-version the lowest is taken. After
regToRealGain come stream on and off and group hold on and off; after testPatternData the sensor's
own colour bars where it has them.

usage: camsensor_v2.py MODULE.bin OUT.tab [--sensor-version N]
       camsensor_v2.py MODULE.bin -          (lists what would be written)
"""
import struct
import sys
from pathlib import Path

HEADER = b'QTI Chromatix Header'
V2 = b'Parameter Parser V2.0.0'
SYMBOL_SIZE = 72
SYMBOL_NAME_SIZE = 40
RESOLUTION_SIZE = 0x130
REGSETTING_SIZE = 80

# Android's cam_sensor power types, as RWCTAB02 has them (0 MCLK, 1 VANA, 2 VDIG, 3 VIO, 6 CUSTOM1, 8 RESET)
POWER_NAMES = {0: 'MCLK', 1: 'VANA', 2: 'VDIG', 3: 'VIO', 4: 'VAF', 5: 'VAF_PWDM', 6: 'CUSTOM1', 7: 'CUSTOM2',
               8: 'CUSTOM3', 9: 'RESET', 10: 'STANDBY'}


def is_v2(data):
    """Is this a Parameter Parser V2 module file (rather than a V3 one)?"""
    return data.startswith(HEADER) and V2 in data[:0x80]


def u64(data, offset):
    return struct.unpack_from('<Q', data, offset)[0]


def load_module(path):
    """The data, the pool's offset and size, and the symbols { id: { name, kind, ref, size } }."""
    data = Path(path).read_bytes()
    if not is_v2(data):
        raise ValueError('not a Qualcomm CamX Parameter Parser V2.0.0 module')
    directory, count = struct.unpack_from('<II', data, 0x98)
    if directory != 0xA0 or count != 3:
        raise ValueError('unsupported V2 section directory')
    sections = [struct.unpack_from('<QQQ', data, directory + i * 24) for i in range(count)]
    if [section[0] for section in sections] != [0, 1, 2]:
        raise ValueError('unexpected V2 section types')
    symbols_offset, symbols_size = sections[0][1:]
    pool_offset, pool_size = sections[1][1:]
    if symbols_size % SYMBOL_SIZE or symbols_offset + symbols_size > len(data) or pool_offset + pool_size > len(data):
        raise ValueError('invalid V2 section bounds')
    symbols = {}
    for i in range(symbols_size // SYMBOL_SIZE):
        offset = symbols_offset + i * SYMBOL_SIZE
        sid = u64(data, offset)
        name = data[offset + 8:offset + 8 + SYMBOL_NAME_SIZE].split(b'\0', 1)[0].decode('latin1')
        kind, ref, size = struct.unpack_from('<QQQ', data, offset + 48)
        if sid in symbols:
            raise ValueError(f'duplicate symbol id {sid}')
        if ref > pool_size or size > pool_size - ref:
            raise ValueError(f'symbol {sid} ({name}) lies outside the data section')
        symbols[sid] = {'name': name, 'kind': kind, 'ref': ref, 'size': size}
    return data, pool_offset, pool_size, symbols


def value(data, pool, symbol):
    return data[pool + symbol['ref']:pool + symbol['ref'] + symbol['size']]


def named(symbols, name):
    return [(sid, symbol) for sid, symbol in symbols.items() if symbol['name'] == name]


def as_words(blob):
    if len(blob) % 8:
        raise ValueError('expected a 64-bit word array')
    return struct.unpack(f'<{len(blob) // 8}Q', blob)


def probe_fields(data, pool, symbols):
    """The sensor driver's word array and where its probe fields start (after the sensor's name)."""
    drivers = named(symbols, 'sensorDriverData')
    if not drivers:
        return None
    driver = value(data, pool, drivers[0][1])
    if len(driver) % 8:
        return None
    fields = as_words(driver)
    names = {sid for sid, _ in named(symbols, 'sensorName')}
    name_index = next((i for i, word in enumerate(fields) if word in names), None)
    if name_index is None or len(fields) < name_index + 12:
        return None
    first = name_index + 1
    slave, address_bytes, data_bytes, id_address, chip_id, id_mask = fields[first:first + 6]
    if not (0 < slave <= 0xff and address_bytes in (1, 2, 3, 4) and data_bytes in (1, 2, 3, 4)
            and id_address <= 0xffff and chip_id <= 0xffff):
        return None
    return fields, first


def resolution_modes(data, pool, symbols, resolution):
    """A resolutionData symbol's modes: streams, size, timings, lanes and its own register table."""
    blob = value(data, pool, resolution)
    if len(blob) % RESOLUTION_SIZE:
        raise ValueError(f'unsupported {len(blob)}-byte resolutionData layout')
    modes = []
    for offset in range(0, len(blob), RESOLUTION_SIZE):
        words = struct.unpack_from('<38Q', blob, offset)
        stream_count, stream_id = words[1:3]
        if not 0 < stream_count <= 8 or not 0 < words[11] <= 4 or words[15] not in (0, 1):
            raise ValueError(f'mode at {offset:#x}: unsupported stream or lane configuration')
        stream_symbol = symbols.get(stream_id)
        table_count, table_id = words[18:20]
        table_symbol = symbols.get(table_id)
        if not stream_symbol or stream_symbol['name'] != 'streamConfiguration':
            raise ValueError(f'mode at {offset:#x}: invalid streamConfiguration reference')
        if stream_symbol['size'] != stream_count * 64:
            raise ValueError(f'mode at {offset:#x}: stream count does not match its array')
        if not table_symbol or table_symbol['name'] != 'regSetting' or table_symbol['size'] != table_count * REGSETTING_SIZE:
            raise ValueError(f'mode at {offset:#x}: register count does not match its array')
        streams = []
        raw = value(data, pool, stream_symbol)
        for stream_offset in range(0, len(raw), 64):
            stream = struct.unpack_from('<8Q', raw, stream_offset)
            streams.append({'vc': stream[0], 'data_type': stream[1], 'x': stream[2], 'y': stream[3],
                            'width': stream[4], 'height': stream[5], 'bit_width': stream[6]})
        modes.append({'streams': streams, 'cfa': words[0], 'line_length': words[3], 'frame_length': words[4],
                      'pixel_clock': words[7], 'fps': struct.unpack_from('<d', blob, offset + 80)[0],
                      'lanes': words[11], 'settle': words[14], 'cphy': words[15], 'table_id': table_id})
    return modes


def table_entries(data, pool, symbols, sid):
    """A regSetting symbol's writes: (address, value, address bytes, data bytes, operation, delay in us) each."""
    symbol = symbols.get(sid)
    if not symbol or symbol['name'] != 'regSetting' or symbol['size'] % REGSETTING_SIZE:
        return None
    entries = []
    for offset in range(0, symbol['size'], REGSETTING_SIZE):
        words = struct.unpack_from('<10Q', data, pool + symbol['ref'] + offset)
        slave_present, slave_sid, address, count, data_sid, address_bytes, data_bytes, operation, delay_present, delay_sid = words
        data_symbol = symbols.get(data_sid)
        delay_symbol = symbols.get(delay_sid) if delay_present else None
        if not data_symbol or data_symbol['name'] != 'registerData':
            return None
        values = as_words(value(data, pool, data_symbol))
        if count > len(values):
            return None
        delay = 0
        if delay_symbol:
            delays = as_words(value(data, pool, delay_symbol))
            delay = delays[0] if delays else 0
        entries.extend((address, v, address_bytes, data_bytes, operation, delay) for v in values[:count])
    return entries


def settings(data, pool, symbols, sid, expected=None):
    """A regSetting symbol's writes, checked: no slave override, a write, and a delay where it says so."""
    symbol = symbols.get(sid)
    if not symbol or symbol['name'] != 'regSetting' or symbol['size'] % REGSETTING_SIZE:
        raise ValueError(f'invalid register table {sid}')
    if expected is not None and symbol['size'] != expected * REGSETTING_SIZE:
        raise ValueError(f'register table {sid}: count mismatch')
    for offset in range(0, symbol['size'], REGSETTING_SIZE):
        words = struct.unpack_from('<10Q', data, pool + symbol['ref'] + offset)
        if words[0] or words[7] != 0:
            raise ValueError(f'register table {sid}: a slave override or an operation not known here')
        if words[8] and (words[9] not in symbols or symbols[words[9]]['name'] != 'delayUs'):
            raise ValueError(f'register table {sid}: invalid delay reference')
    entries = table_entries(data, pool, symbols, sid)
    if entries is None:
        raise ValueError(f'cannot decode register table {sid}')
    return entries


def export(path, output, version=None):
    """Write OUT.tab (RWCTAB02) for one sensor version of the module; '-' only lists it."""
    data, pool, pool_size, symbols = load_module(path)
    probe = probe_fields(data, pool, symbols)
    if probe is None:
        raise ValueError('unrecognized sensor probe layout')
    driver, first = probe

    def array(name, record_words):
        refs = [(i, symbols[word]) for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == name]
        if len(refs) != 1 or refs[0][0] == 0:
            raise ValueError(f'ambiguous {name} reference in sensorDriverData')
        index, symbol = refs[0]
        blob = value(data, pool, symbol)
        if len(blob) != driver[index - 1] * record_words * 8:
            raise ValueError(f'{name}: count does not match array size')
        return [struct.unpack_from(f'<{record_words}Q', blob, offset) for offset in range(0, len(blob), record_words * 8)]

    variants = {}
    for has_version, version_id, count, resolution_id in array('resolutionInfo', 4):
        resolution = symbols.get(resolution_id)
        if not resolution or resolution['name'] != 'resolutionData':
            raise ValueError('invalid resolutionData reference')
        key = 0
        if has_version:
            vs = symbols.get(version_id)
            if not vs or vs['name'] != 'sensorVersion':
                raise ValueError('invalid sensorVersion reference')
            words = as_words(value(data, pool, vs))
            if len(words) != 1:
                raise ValueError('ambiguous sensorVersion')
            key = words[0]
        if key in variants:
            raise ValueError(f'sensor version {key} twice')
        modes = resolution_modes(data, pool, symbols, resolution)
        if len(modes) != count:
            raise ValueError('resolutionInfo: mode count mismatch')
        variants[key] = modes
    if version is None:
        version = min(variants)
    if version not in variants:
        raise ValueError(f'sensor version {version} is absent; there are {sorted(variants)}')
    modes = variants[version]
    init = [(c, sid) for selected, c, sid in array('initSettings', 3) if selected == version]
    if len(init) != 1:
        raise ValueError('the sensor version must select exactly one initialisation table')

    tables = [(f'res{i}', settings(data, pool, symbols, m['table_id'])) for i, m in enumerate(modes)]
    tables.append(('init', settings(data, pool, symbols, init[0][1], init[0][0])))
    gain = [i for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == 'regToRealGain']
    if len(gain) != 1:
        raise ValueError('unrecognized stream/group-hold layout')
    for i, name in enumerate(('on', 'off', 'holdon', 'holdoff')):
        count, sid = driver[gain[0] + 1 + 2 * i:gain[0] + 3 + 2 * i]
        tables.append((name, settings(data, pool, symbols, sid, count) if count else []))
    tpg = [i for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == 'testPatternData']
    if len(tpg) == 1:
        blob = value(data, pool, symbols[driver[tpg[0]]])
        # testPatternData: { the pattern's kind, its table's count, its table } per pattern; the colour bars' first
        for offset in range(0, len(blob) - len(blob) % 24, 24):
            kind, count, sid = struct.unpack_from('<3Q', blob, offset)
            if count and sid in symbols and symbols[sid]['name'] == 'regSetting':
                try:
                    tables.append(('tpgon', settings(data, pool, symbols, sid, count)))
                except ValueError:
                    pass
                break

    lanes = named(symbols, 'laneAssign')
    if len(lanes) != 1:
        raise ValueError('ambiguous lane assignment')
    lane_assignment, = as_words(value(data, pool, lanes[0][1]))
    out = bytearray(b'RWCTAB02')
    out += struct.pack('<8I', *driver[first:first + 6], lane_assignment, len(modes))
    for mode in modes:
        stream = mode['streams'][0]
        out += struct.pack('<12I', stream['width'], stream['height'], stream['x'], stream['y'], mode['lanes'], mode['cphy'],
                           mode['settle'], mode['pixel_clock'], mode['line_length'], mode['frame_length'],
                           int(round(mode['fps'] * 1000)), stream['data_type'])
    power = []
    for name, index in (('pwrup', first + 7), ('pwrdn', first + 9)):
        count, sid = driver[index:index + 2]
        symbol = symbols.get(sid)
        if not symbol or symbol['name'] != 'powerSetting' or symbol['size'] != count * 24:
            raise ValueError(f'invalid {name} sequence')
        out += name.encode().ljust(8, b'\0') + struct.pack('<I', count)
        blob = value(data, pool, symbol)
        steps = []
        for offset in range(0, len(blob), 24):
            kind, setting, delay = struct.unpack_from('<3Q', blob, offset)
            # Xiaomi's V2 enum puts CUSTOM3 where RWCTAB02 has RESET: 9 and 10 become 8 and 9
            if kind == 8 or kind > 10:
                raise ValueError(f'power type {kind} is not representable in RWCTAB02')
            if kind >= 9:
                kind -= 1
            if kind == 0:
                if setting % 1000:
                    raise ValueError('MCLK must be representable in kHz')
                setting //= 1000
            out += struct.pack('<HHBBBBI', kind, setting, 0, 0, 0, 0, delay * 1000)
            steps.append((kind, setting, delay))
        power.append((name, steps))
    out += struct.pack('<I', len(tables))
    for name, entries in tables:
        out += name.encode().ljust(8, b'\0') + struct.pack('<I', len(entries))
        for address, register_value, address_bytes, data_bytes, operation, delay in entries:
            out += struct.pack('<HHBBBBI', address, register_value, address_bytes, data_bytes, operation, 0, delay)
    print(f'{Path(path).name}: sensor version {version} of {sorted(variants)}; slave {driver[first]:#x}, id {driver[first + 4]:#x} at '
          f'{driver[first + 3]:#x}; lanes {lane_assignment:#x}; {len(modes)} modes; ' +
          ', '.join(f'{n} {len(e)}' for n, e in tables))
    for name, steps in power:
        print(f'  {name}: ' + ' '.join(f'{k}={s}+{d}ms' for k, s, d in steps))
    if output != '-':
        if Path(output).resolve() == Path(path).resolve():
            raise ValueError('the output must differ from the module')
        Path(output).write_bytes(out)
        print(f'  {output}: {len(out)} bytes')


def main(argv):
    args = list(argv)
    version = None
    if '--sensor-version' in args:
        i = args.index('--sensor-version')
        version = int(args[i + 1], 0)
        del args[i:i + 2]
    if len(args) != 2:
        sys.exit(__doc__)
    try:
        export(args[0], args[1], version)
    except (OSError, ValueError, struct.error) as error:
        sys.exit(f'{Path(args[0]).name}: {error}')


if __name__ == '__main__':
    main(sys.argv[1:])
