"""Apply the V2 changes to a copy of the clone schematic.

Usage: python make_v2_sch.py tools_dir in.kicad_sch out.kicad_sch v2_result.json
"""
import json, sys, uuid
sys.path.insert(0, sys.argv[1])
import build_sch as bs
from build_sch import parse, dump, q, prop, lib_symbol, pins_of, U, G, Str
from common import sym_uuid

tools, src, dst, res_path = sys.argv[1:5]
res = json.load(open(res_path))
sch = parse(open(src, encoding='utf-8').read())
OLDP, NEWP = 'RobotBaseH743', 'RobotBaseH743_V2'
RENAME = {'TIM5CHAN3': 'TIM2CHAN3', 'TIM5CHAN4': 'TIM2CHAN4'}
ROOT = bs.ROOT


def walk(node):
    if isinstance(node, list):
        yield node
        for c in node:
            yield from walk(c)


def head(n):
    return n[0] if isinstance(n, list) and n else None


def kv(n, key):
    return next((c for c in n[1:] if isinstance(c, list) and c and c[0] == key), None)


# 1. project name in instances, TIM5 -> TIM2 label renames
nren = 0
for n in walk(sch):
    if head(n) == 'project' and len(n) > 1 and n[1] == OLDP:
        n[1] = Str(NEWP)
    if head(n) in ('global_label', 'label') and n[1] in RENAME:
        n[1] = Str(RENAME[n[1]])
        nren += 1

# 2. pin positions of MPU6050.12 and the chosen U1 pin -> replace their no_connect by a MPU_INT label
symbols = {}
for n in sch[1:]:
    if head(n) == 'symbol':
        ref = next(c[2] for c in n if head(c) == 'property' and c[1] == 'Reference')
        symbols[ref] = n
libs = {c[1]: c for c in kv(sch, 'lib_symbols')[1:]}


def pin_xy(ref, num):
    s = symbols[ref]
    at = kv(s, 'at')
    X, Y = float(at[1]), float(at[2])
    for (pn, nm, px, py, ang, hid) in pins_of(libs[kv(s, 'lib_id')[1]]):
        if pn == num:
            return round(X + px, 4), round(Y - py, 4), int(ang) % 360
    raise KeyError((ref, num))


int_pin = res['mpu_int_pin']['pin']
added = []
for ref, num in (('MPU6050', '12'), ('U1', int_pin)):
    x, y, ang = pin_xy(ref, num)
    nc = [n for n in sch[1:] if head(n) == 'no_connect'
          and abs(float(kv(n, 'at')[1]) - x) < 0.01 and abs(float(kv(n, 'at')[2]) - y) < 0.01]
    assert len(nc) == 1, (ref, num, len(nc))
    sch.remove(nc[0])
    la = {0: 180, 180: 0, 90: 270, 270: 90}[ang]
    just = 'right' if la in (180, 270) else 'left'
    added.append(['label', q('MPU_INT'), ['at', x, y, la],
                  ['effects', ['font', ['size', G, G]], ['justify', just, 'bottom']], ['uuid', U()]])

# 3. new parts: R6-R9 pull-ups, R10 // C26 shield filter, in a "Corrections V2" block under the sheet content
ys = [float(kv(n, 'at')[2]) for n in sch[1:] if head(n) in ('symbol', 'label', 'global_label', 'text') and kv(n, 'at')]
y0 = bs.snap(max(ys) + 20)
x0 = 20.32
added.append(['text', q('Corrections V2'), ['exclude_from_sim', 'no'], ['at', x0, y0, 0],
              ['effects', ['font', ['size', 3.0, 3.0], ['bold', 'yes']], ['justify', 'left', 'bottom']], ['uuid', U()]])
added.append(['text', q('Pull-ups I2C2/I2C3 (absentes en V1), filtre du blindage USB vers GND, INT du MPU6050 '
                         f'câblée sur U1.{int_pin}. Servo1/Servo2 : PA2/PA3 en TIM2_CH3/CH4 (nets renommés).'),
              ['exclude_from_sim', 'no'], ['at', x0, y0 + 6, 0],
              ['effects', ['font', ['size', G, G]], ['justify', 'left', 'bottom']], ['uuid', U()]])
for lid in ('Device:R', 'Device:C'):
    if lid not in libs:
        lib, name = lid.split(':')
        s2 = list(lib_symbol(lib, name))
        s2[1] = q(lid)
        kv(sch, 'lib_symbols').append(s2)
        libs[lid] = s2
x = x0 + 12.7
for ref, part in sorted(res['parts'].items(), key=lambda kvp: int(kvp[0][1:])):
    lid = 'Device:R' if ref.startswith('R') else 'Device:C'
    X, Y = bs.snap(x), bs.snap(y0 + 25.4)
    x += 30.48
    node = ['symbol', ['lib_id', q(lid)], ['at', X, Y, 0], ['unit', 1], ['body_style', 1],
            ['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes'], ['in_pos_files', 'yes'], ['dnp', 'no'],
            ['uuid', q(sym_uuid(ref))],
            prop('Reference', ref, X + 2.54, Y - 1.27, justify='left'),
            prop('Value', part['value'], X + 2.54, Y + 1.27, justify='left'),
            prop('Footprint', part['fp'], X, Y, hide=True),
            prop('Datasheet', '', X, Y, hide=True)]
    for (pn, nm, px, py, ang, hid) in pins_of(libs[lid]):
        node.append(['pin', q(pn), ['uuid', U()]])
    node.append(['instances', ['project', q(NEWP), ['path', q('/' + ROOT), ['reference', q(ref)], ['unit', 1]]]])
    added.append(node)
    pins = {p[0]: p for p in pins_of(libs[lid])}
    for pn, netname in zip(('1', '2'), part['nets']):
        _, _, px, py, ang, _ = pins[pn]
        ax, ay = round(X + px, 4), round(Y - py, 4)
        la = {0: 180, 180: 0, 90: 270, 270: 90}[int(ang) % 360]
        just = 'right' if la in (180, 270) else 'left'
        if netname.startswith('/'):
            added.append(['label', q(netname[1:]), ['at', ax, ay, la],
                          ['effects', ['font', ['size', G, G]], ['justify', just, 'bottom']], ['uuid', U()]])
        else:
            added.append(['global_label', q(netname), ['shape', 'passive'], ['at', ax, ay, la], ['fields_autoplaced', 'yes'],
                          ['effects', ['font', ['size', G, G]], ['justify', just]], ['uuid', U()],
                          prop('Intersheetrefs', '${INTERSHEET_REFS}', ax, ay, hide=True)])

# insert before sheet_instances
k = next(i for i, n in enumerate(sch) if head(n) == 'sheet_instances')
sch[k:k] = added

# 4. title block
tb = kv(sch, 'title_block')
kv(tb, 'title')[1] = Str('RobotBaseH743 V2 — clone corrigé (pull-ups I2C, INT IMU, blindage USB, TIM2 servos)')
kv(tb, 'rev')[1] = Str('V2')
kv(tb, 'date')[1] = Str('2026-12-13')
# paper may need to grow if the new block runs past the frame
open(dst, 'w', encoding='utf-8').write(dump(sch) + '\n')
print(f'labels renamed={nren} added items={len(added)} block at y={y0} paper={kv(sch, "paper")[1]}')
