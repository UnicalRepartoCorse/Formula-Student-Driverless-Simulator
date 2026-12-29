"""Converts simulator/layouts/*.json to FSDS custom maps and lists them in the main menu "Level" drop down.

usage: python maps/install_layouts.py [simulator folder]     (then restart the simulator)

Writes <simulator>/CustomMaps/<track>.csv and FSOnline/Content/Paks/FSOnline-Layouts_P.pak, a patch pak with a
modified MainMenuUi widget and a larger customMap world. While customMap is open, writing the path of another csv in
<simulator>/CustomMaps/next_track.txt loads that track without restarting the simulator. The original pak is only read: delete the patch pak to get the original menu back.
Tied to the assets of fsds-v2.2.0: with another version it stops before writing anything.
"""
import hashlib
import json
import math
import re
import struct
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIM = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'simulator/fsds-v2.2.0-windows'
PAKS = SIM / 'FSOnline/Content/Paks'
MENU = 'FSOnline/Plugins/AirSim/Content/MainMenuUi'
WORLD = 'FSOnline/Content/customMap'
CONES = 'FSOnline/Plugins/AirSim/Content/Blueprints/custom_cones'
PAK_MAGIC = 0x5A6F12E1
BUILTIN = ['TrainingMap', 'Acceleration', 'Skidpad', 'CompetitionMapTestday1', 'CompetitionMapTestday2',
           'CompetitionMapTestday3', 'CompetitionMap1', 'CompetitionMap2', 'CompetitionMap3', 'CustomMap']
MENU_SHA1 = '53ed79f0f697059dbb6496300363113e41a18092'
WORLD_SHA1 = 'fc140b4f416fd9703ebb60c038daa05c18ce5973'
CONES_SHA1 = '1ea00cd6f3befa4b18d77d8ce00a5ff486643b09'
WORLD_SCALE = 1.5
WALL = (-95.8, 99.3, -124.2, 119.5)  # original tire wall in csv axes: x min, x max, y min, y max [m]


# --- tracks ---------------------------------------------------------------------------------------------------

def convert(layout):
    """CSV text in the car start frame: the car always spawns at the origin of the custom map, looking along +x."""
    sx, sy = layout['start_position']
    a = math.radians(layout['start_orientation'])
    c, s = math.cos(a), math.sin(a)

    def local(x, y):
        return (x - sx) * c + (y - sy) * s, -(x - sx) * s + (y - sy) * c

    cones = {1: [], 2: [], 3: [], 4: []}  # yellow (right), blue (left), small orange, big orange
    for x, y, color in zip(layout['x'], layout['y'], layout['color'], strict=True):
        cones[color].append(local(x, y))
    # The simulator puts its only start/finish line in the middle of the big orange cones and needs 2 or 4 of them.
    line = local(*layout['timing_line_position'])
    orange = sorted(cones[4], key=lambda p: math.dist(p, line))[:4]
    assert len(orange) in (2, 4), f'{len(orange)} big orange cones'
    orange.sort(key=lambda p: -p[1])
    # shortcut: small orange cones are left out, the simulator's csv loader has no tag for them
    margin = 3.0
    for x, y in cones[1] + cones[2] + orange:
        assert (WALL[0] * WORLD_SCALE + margin < x < WALL[1] * WORLD_SCALE - margin
                and WALL[2] * WORLD_SCALE + margin < y < WALL[3] * WORLD_SCALE - margin), 'track larger than the world'
    return ''.join(f'{tag},{x:.4f},{y:.4f},0.0,0.0,0.0,0.0\n'
                   for tag, pts in (('blue', cones[2]), ('yellow', cones[1]), ('big_orange', orange)) for x, y in pts)


def track_name(path):
    clash = path.stem.lower() in (b.lower() for b in BUILTIN)
    return path.stem + '_layout' if clash else path.stem


# --- pak files ------------------------------------------------------------------------------------------------

def read_pak(path, names):
    """Reads files from a version 11 pak (UE 4.26/4.27), not encrypted, stored or zlib."""
    with open(path, 'rb') as f:
        f.seek(-221, 2)
        info = f.read()
        encrypted, magic, version, offset, _ = struct.unpack_from('<BIIQQ', info, 16)
        assert (magic, version, encrypted) == (PAK_MAGIC, 11, 0), f'{path}: unsupported pak'
        f.seek(offset)
        index = f.read(struct.unpack_from('<Q', info, 33)[0])
        p = 4 + struct.unpack_from('<i', index)[0] + 12  # mount point, entry count, path hash seed
        p += 40 if struct.unpack_from('<I', index, p)[0] else 4
        dir_offset, dir_size = struct.unpack_from('<QQ', index, p + 4)
        encoded = p + 44
        f.seek(dir_offset)
        d = f.read(dir_size)
        pos = 0

        def integer():
            nonlocal pos
            pos += 4
            return struct.unpack_from('<i', d, pos - 4)[0]

        def string():
            nonlocal pos
            n = integer()
            size, codec = (n, 'latin1') if n >= 0 else (-2 * n, 'utf-16le')
            pos += size
            return d[pos - size:pos].decode(codec).rstrip('\0')

        where = {}
        for _ in range(integer()):
            folder = string()
            for _ in range(integer()):
                name = string()
                where[folder + name] = integer()

        out = []
        for name in names:
            e = encoded + where[name]
            flags, = struct.unpack_from('<I', index, e)
            e += 8 if flags & 0x3F == 0x3F else 4
            entry, = struct.unpack_from('<I' if flags >> 31 else '<Q', index, e)
            f.seek(entry)
            _, _, size, method = struct.unpack('<QQQI', f.read(28))
            f.seek(entry + 48)
            if method == 0:
                f.seek(entry + 53)
                data = f.read(size)
            else:
                assert info[61:93].rstrip(b'\0') == b'Zlib' and method == 1, 'unsupported compression'
                count, = struct.unpack('<I', f.read(4))
                blocks = [struct.unpack('<QQ', f.read(16)) for _ in range(count)]
                data = b''
                for start, end in blocks:
                    f.seek(entry + start)
                    data += zlib.decompress(f.read(end - start))
            assert len(data) == size, name
            out.append(data)
        return out


def make_pak(files):
    """Uncompressed version 4 pak, the simplest one UE 4.27 still mounts."""
    def string(s):
        return struct.pack('<i', len(s) + 1) + s.encode('ascii') + b'\0'

    def entry(offset, data):
        return struct.pack('<QQQI', offset, len(data), len(data), 0) + hashlib.sha1(data).digest() + bytes(5)

    body, index = b'', string('../../../') + struct.pack('<i', len(files))
    for name, data in files.items():
        index += string(name) + entry(len(body), data)
        body += entry(0, data) + data
    return (body + index + b'\0' + struct.pack('<IIQQ', PAK_MAGIC, 4, len(body), len(index))
            + hashlib.sha1(index).digest())


# --- cooked assets ---------------------------------------------------------------------------------------------

def split_exports(uasset, uexp):
    count, table = struct.unpack_from('<ii', uasset, 57)
    rows = [struct.unpack_from('<qq', uasset, table + 104 * i + 28) for i in range(count)]
    return [bytearray(uexp[offset - len(uasset):offset - len(uasset) + size]) for size, offset in rows]


def join_exports(uasset, uexp, exports):
    uasset = bytearray(uasset)
    table, = struct.unpack_from('<i', uasset, 61)
    offset = len(uasset)
    for i, data in enumerate(exports):
        struct.pack_into('<qq', uasset, table + 104 * i + 28, len(data), offset)
        offset += len(data)
    struct.pack_into('<q', uasset, 169, offset)     # BulkDataStartOffset
    return bytes(uasset), b''.join(exports) + uexp[-4:]


def text_const(s):
    """Bytecode pieces are (bytes on disk, size in memory), jumps use the size in memory."""
    return b'\x1f' + s.encode('ascii') + b'\0', len(s) + 2


def call(function, *args):
    return function + b''.join(a[0] for a in args) + b'\x16', 10 + sum(a[1] for a in args)


def jump(target):
    return b'\x06' + struct.pack('<I', target), 5


# --- main menu widget -----------------------------------------------------------------------------------------

def patch_menu(uasset, uexp, tracks):
    """Adds the tracks to the drop down, and a branch to the two "Run simulation" buttons that opens them.

    Existing bytecode does not move: the branch is appended, and only the buttons' entry points change. The offsets
    below are those of the fsds-v2.2.0 widget, guarded by the hash.
    """
    assert hashlib.sha1(uasset + uexp).hexdigest() == MENU_SHA1, 'the main menu is not the one of fsds-v2.2.0'
    exports = split_exports(uasset, uexp)
    graph, run_local, run_server, selector = 0, 4, 5, 27

    # Drop down: DefaultOptions is the first property, its size is at 16 and the string count at 33.
    options = exports[selector]
    text = b''.join(struct.pack('<i', len(t) + 1) + t.encode('ascii') + b'\0' for t in tracks)
    old_size, = struct.unpack_from('<i', options, 16)
    options[33 + old_size:33 + old_size] = text
    struct.pack_into('<i', options, 16, old_size + len(text))
    struct.pack_into('<i', options, 33, len(BUILTIN) + len(tracks))

    script = 1364 + 8
    memory, disk = struct.unpack_from('<ii', exports[graph], script - 8)
    code = bytes(exports[graph][script:script + disk])
    selected = code[892:909], 9                     # CallFunc_GetSelectedOption_ReturnValue
    get_selected = code[875:953], 50                # selected = levelselector.GetSelectedOption()
    set_path, concat, equal = (code[a:a + 5] for a in (187, 1241, 1672))
    open_custom_map = code[18:34]                   # OpenLevel(self, 'CustomMap', true, <options>

    new, at = [], memory - 1                        # the final end-of-script token moves after the new code

    def emit(piece):
        nonlocal at
        new.append(piece[0])
        at += piece[1]

    for button, original, level_options in (run_local, 607, ''), (run_server, 163, 'listen'):
        assert exports[button][32:38] == b'\x46\x01\0\0\0\x1d'
        struct.pack_into('<i', exports[button], 38, at)
        emit(get_selected)
        for name in BUILTIN:                        # if selected == name: run the original code
            test = call(equal, selected, text_const(name))
            emit((b'\x07' + struct.pack('<I', at + 5 + test[1] + 5) + test[0], 5 + test[1]))
            emit(jump(original))
        # Relative to FSOnline/Binaries/Win64, the working directory of the simulator.
        path = call(concat, call(concat, text_const('../../../CustomMaps/'), selected), text_const('.csv'))
        emit(call(set_path, path))
        options_const = text_const(level_options)
        emit((open_custom_map + options_const[0] + b'\x16', 25 + options_const[1]))
        emit((b'\x04\x0b', 2))                      # return
    code = code[:-1] + b''.join(new) + code[-1:]
    exports[graph][script - 8:script + disk] = struct.pack('<ii', at + 1, len(code)) + code

    return join_exports(uasset, uexp, exports)


def patch_cones(uasset, uexp):
    """Makes custom_cones, the actor that reads the csv, look at CustomMaps/next_track.txt every second.

    If the file holds a path other than the loaded one, it does SetCustomMapPath <path> and opens customMap again.
    The code goes in UserConstructionScript, which does nothing useful in the original and can be called by a timer.
    """
    assert hashlib.sha1(uasset + uexp).hexdigest() == CONES_SHA1, 'custom_cones is not the one of fsds-v2.2.0'
    exports = split_exports(uasset, uexp)

    # New names and imported functions go at the end of their tables: the existing indices stay valid.
    names, _ = struct.unpack_from('<ii', uasset, 41)
    imports, import_table = struct.unpack_from('<ii', uasset, 65)
    export_table, = struct.unpack_from('<i', uasset, 61)
    new_names = ['K2_SetTimer', 'OpenLevel', 'SetCustomMapPath', 'customMap']
    name_data = b''.join(struct.pack('<i', len(n) + 1) + n.encode('ascii') + bytes(5) for n in new_names)
    # class package, class name (a function, as in the import of FileLoadString), outer class, name
    import_data = b''.join(struct.pack('<7i', 10, 0, 114, 0, outer, names + i, 0)
                           for i, outer in enumerate((-16, -12, -7)))  # KismetSystemLibrary, GameplayStatics, loader
    header = bytearray(uasset[:import_table] + name_data + uasset[import_table:export_table] + import_data
                       + uasset[export_table:])
    for at in 24, 61, 69, 73, 165, 189:             # header size, exports, imports, depends, asset registry, preload
        value, = struct.unpack_from('<i', uasset, at)
        shift = len(name_data) + (len(import_data) if value >= export_table else 0)
        struct.pack_into('<i', header, at, value + shift)
    for at in 41, 117:
        struct.pack_into('<i', header, at, names + len(new_names))
    struct.pack_into('<i', header, 65, imports + 3)
    set_timer, open_level, set_path = (b'\x68' + struct.pack('<i', -imports - 1 - i) for i in range(3))
    load_file, get_path, equal = (b'\x68' + struct.pack('<i', i) for i in (-24, -25, -48))

    self_ref, true = (b'\x17', 1), (b'\x27', 1)
    begin_play, script = exports[2], exports[3]

    def seconds(value):
        return b'\x1e' + struct.pack('<f', value), 5

    timer = call(set_timer, self_ref, text_const('UserConstructionScript'), seconds(1.0), true, seconds(0.0), seconds(0.0))
    memory, disk = struct.unpack_from('<ii', begin_play, 24)
    code = timer[0] + bytes(begin_play[32:32 + disk])
    begin_play[24:32 + disk] = struct.pack('<ii', memory + timer[1], len(code)) + code

    _, disk = struct.unpack_from('<ii', script, 165)
    text = bytes(script[173 + 17:173 + 34]), 9      # the string variable of the actor used by the original code
    load = call(load_file, text_const('../../../CustomMaps/next_track.txt'), text)
    same = call(equal, text, call(get_path))
    change = call(set_path, text)
    reload = call(open_level, self_ref, (b'\x21' + struct.pack('<ii', names + 3, 0), 13), true, text_const(''))
    go = 5 + load[1] + 5 + same[1] + 5
    end = go + change[1] + reload[1]
    code = (b'\x07' + struct.pack('<I', end) + load[0] + b'\x07' + struct.pack('<I', go) + same[0] + jump(end)[0]
            + change[0] + reload[0] + b'\x04\x0b\x53')
    script[165:173 + disk] = struct.pack('<ii', end + 3, len(code)) + code
    return join_exports(bytes(header), uexp, exports)


def enlarge_world(umap, uexp):
    """Scales the floor and the positions of the tires around it in customMap: some tracks cross the original wall.

    The car cannot start elsewhere, so the wall moves instead of the tracks. Values are overwritten in place.
    """
    assert hashlib.sha1(umap + uexp).hexdigest() == WORLD_SHA1, 'customMap is not the one of fsds-v2.2.0'
    uexp = bytearray(uexp)

    def scale(export, name, axes):
        size, offset = struct.unpack_from('<qq', umap, 12206 + 104 * export + 28)
        offset -= len(umap)
        tag = struct.pack('<8i', name, 0, 304, 0, 12, 0, 319, 0)  # StructProperty, 12 bytes, Vector
        at = uexp.find(tag, offset, offset + size)
        if at < 0:
            return 0
        at += 49
        value = struct.unpack_from('<3f', uexp, at)
        struct.pack_into('<3f', uexp, at, *(v * a for v, a in zip(value, axes)))
        return 1

    flat = (WORLD_SCALE, WORLD_SCALE, 1)
    tires = [i for i in range(780) if struct.unpack_from('<i', umap, 12206 + 104 * i + 12)[0] == 51]
    moved = sum(scale(i, 251, flat) for i in tires)      # RelativeLocation
    assert moved == 724 and scale(53, 253, flat) == 1    # RelativeScale3D of the floor
    return bytes(uexp)


def main():
    layouts = sorted((ROOT / 'maps/layouts').glob('*.json'),
                     key=lambda p: [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', p.stem)])
    tracks = {track_name(p): convert(json.loads(p.read_text())) for p in layouts}
    assert tracks, 'no layouts found'
    menu = [MENU + '.uasset', MENU + '.uexp']
    uasset, uexp, umap, world = read_pak(PAKS / 'FSOnline-WindowsNoEditor.pak', menu + [WORLD + '.umap', WORLD + '.uexp'])
    files = dict(zip(menu, patch_menu(uasset, uexp, list(tracks))))
    cones = [CONES + '.uasset', CONES + '.uexp']
    files |= zip(cones, patch_cones(*read_pak(PAKS / 'FSOnline-WindowsNoEditor.pak', cones)))
    pak = make_pak(files | {WORLD + '.uexp': enlarge_world(umap, world)})

    (SIM / 'CustomMaps').mkdir(exist_ok=True)
    for name, csv in tracks.items():
        (SIM / 'CustomMaps' / f'{name}.csv').write_text(csv, newline='\n')
    (PAKS / 'FSOnline-Layouts_P.pak').write_bytes(pak)
    print(f'{len(tracks)} tracks installed, restart the simulator to see them')


if __name__ == '__main__':
    main()
