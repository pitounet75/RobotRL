"""Generate RobotBaseH743.kicad_sch (KiCad 10) from the Gerber netlist, with library symbols
and net labels on every pin.

Usage: python build_sch.py model.json choices.json out.kicad_sch
"""
import json, os, re, sys, uuid, collections, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import net_kind, value, sym_uuid, FP_OVERRIDE, NS, pin_name

SYMDIR = r'C:/Program Files/KiCad/10.0/share/kicad/symbols'
PROJECT = 'RobotBaseH743'
ROOT = str(uuid.uuid5(NS, 'root-sheet'))
G = 1.27

# ---------------------------------------------------------------- s-expressions
TOK = re.compile(r'\s*(?:(\()|(\))|("(?:[^"\\]|\\.)*")|([^\s()"]+))')


def parse(text):
    stack, cur = [], []
    pos = 0
    while True:
        m = TOK.match(text, pos)
        if not m:
            break
        pos = m.end()
        if m.group(1):
            stack.append(cur)
            cur = []
        elif m.group(2):
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif m.group(3) is not None:
            cur.append(Str(m.group(3)[1:-1].replace('\\"', '"').replace('\\\\', '\\')))
        else:
            cur.append(m.group(4))
    return cur[0]


class Str(str):
    pass


def q(s):
    return Str(s)


def dump(node, ind=0):
    if not isinstance(node, list):
        if isinstance(node, Str):
            return '"' + node.replace('\\', '\\\\').replace('"', '\\"') + '"'
        if isinstance(node, float):
            return ('%.4f' % node).rstrip('0').rstrip('.')
        return str(node)
    simple = all(not isinstance(x, list) for x in node)
    if simple:
        return '(' + ' '.join(dump(x) for x in node) + ')'
    out = '(' + ' '.join(dump(x) for x in node if not isinstance(x, list))
    for x in node:
        if isinstance(x, list):
            out += '\n' + '\t' * (ind + 1) + dump(x, ind + 1)
    return out + '\n' + '\t' * ind + ')'


def find(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]


def first(node, key):
    r = find(node, key)
    return r[0] if r else None


# ---------------------------------------------------------------- library access
_libtext = {}


def lib_symbol(lib, name):
    path = os.path.join(SYMDIR, lib + '.kicad_sym')
    if lib not in _libtext:
        _libtext[lib] = open(path, encoding='utf-8').read()
    t = _libtext[lib]
    i = t.find('\n\t(symbol "%s"\n' % name)
    if i < 0:
        raise KeyError(f'{lib}:{name}')
    i += 1
    depth, j = 0, i
    while True:
        c = t[j]
        if c == '"':
            j += 1
            while t[j] != '"':
                j += 2 if t[j] == '\\' else 1
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                break
        j += 1
    node = parse(t[i:j + 1])
    ext = first(node, 'extends')
    if ext:
        parent = lib_symbol(lib, ext[1])
        props = {p[1]: p for p in find(node, 'property')}
        merged = []
        for x in parent:
            if isinstance(x, list) and x[0] == 'property' and x[1] in props:
                merged.append(props.pop(x[1]))
            elif isinstance(x, list) and x[0] == 'symbol':
                sub = list(x)
                sub[1] = q(sub[1].replace(ext[1], name, 1))
                merged.append(sub)
            else:
                merged.append(x)
        merged[1] = q(name)
        # remaining child-only properties go after the last property
        k = max(i for i, x in enumerate(merged) if isinstance(x, list) and x[0] == 'property')
        for p in props.values():
            k += 1
            merged.insert(k, p)
        node = merged
    return node


def pins_of(sym):
    """[(number, name, x, y, angle, hidden)] for unit 1 / common, body style 1."""
    out = []
    for sub in find(sym, 'symbol'):
        m = re.search(r'_(\d+)_(\d+)$', sub[1])
        unit, style = int(m.group(1)), int(m.group(2))
        if unit not in (0, 1) or style not in (0, 1):
            continue
        for p in find(sub, 'pin'):
            at = first(p, 'at')
            num = first(p, 'number')[1]
            nm = first(p, 'name')[1]
            hidden = 'hide' in p or any(isinstance(x, list) and x[0] == 'hide' and x[1] == 'yes' for x in p)
            out.append((num, nm, float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0, hidden))
    return out


def bbox_of(sym):
    xs, ys = [], []
    for sub in find(sym, 'symbol'):
        for r in find(sub, 'rectangle'):
            for k in ('start', 'end'):
                pt = first(r, k)
                xs.append(float(pt[1])); ys.append(float(pt[2]))
        for c in find(sub, 'circle'):
            ct, rad = first(c, 'center'), float(first(c, 'radius')[1])
            xs += [float(ct[1]) - rad, float(ct[1]) + rad]; ys += [float(ct[2]) - rad, float(ct[2]) + rad]
        for pl in find(sub, 'polyline'):
            for xy in find(first(pl, 'pts'), 'xy'):
                xs.append(float(xy[1])); ys.append(float(xy[2]))
    for (_, _, x, y, _, _) in pins_of(sym):
        xs.append(x); ys.append(y)
    return min(xs), min(ys), max(xs), max(ys)   # library frame (y up)


# ---------------------------------------------------------------- what to place
SYMBOL = {
    'U1': ('MCU_ST_STM32H7', 'STM32H743VGTx'), 'U2': ('Regulator_Linear', 'AMS1117-3.3'),
    'U4': ('Driver_Motor', 'TB6612FNG'), 'MPU6050': ('Sensor_Motion', 'MPU-6050'),
    'C112972': ('Device', 'Crystal_GND24'), 'J1': ('Connector', 'USB_B_Micro'),
    'SW1': ('Switch', 'SW_SPDT'), 'D1': ('Device', 'LED'), 'FB1': ('Device', 'FerriteBead'),
}


def symbol_for(ref, npins, has_mp):
    if ref in SYMBOL:
        return SYMBOL[ref]
    if re.match(r'^D[234]$', ref):
        return ('Device', 'D_Schottky')
    if re.match(r'^C\d+$', ref):
        return ('Device', 'C')
    if re.match(r'^R\d+$', ref):
        return ('Device', 'R')
    if re.match(r'^H\d+$', ref):
        return ('Mechanical', 'MountingHole')
    # MP (mounting) pads had no net in the original: plain connector symbols, as in the original design
    return ('Connector_Generic', f'Conn_01x{npins:02d}')


GROUPS = [  # placement order, one row-group per function
    ('MCU', ['U1']),
    ('Horloge, reset, boot', ['C112972', 'C11', 'C12', 'C10', 'SW1', 'R1', 'Debug1']),
    ('Découplage MCU', ['C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'C19', 'C24', 'C9', 'FB1', 'C7', 'C8', 'C20', 'C21']),
    ('Alimentation', ['J3', 'D4', 'J1', 'D2', 'R3', 'U2', 'C13', 'C14', 'D1', 'R2']),
    ('Moteurs', ['U4', 'MOTOR_PS1', 'D3', 'C22', 'C23', 'C25', 'Motors1']),
    ('IMU', ['MPU6050', 'C15', 'C16', 'C17', 'C18', 'R4', 'R5']),
    ('Connecteurs', ['Encoder1', 'Encoder2', 'UART_1', 'UART_2', 'I2C_2', 'I2C_3', 'SPI_2', 'Screen1',
                     'GPIO1', 'gound1', 'Servo1', 'Servo2', 'Servo3', 'ServoAlim1']),
    ('Mécanique', ['H1', 'H2', 'H3', 'H4']),
]


def U():
    return q(str(uuid.uuid4()))


def eff(justify=None, hide=False, size=G):
    e = ['effects', ['font', ['size', size, size]]]
    if justify:
        e.append(['justify'] + justify.split())
    out = []
    if hide:
        out.append(['hide', 'yes'])
    return out, e


def prop(name, val, x, y, ang=0, justify=None, hide=False):
    h, e = eff(justify, hide)
    return ['property', q(name), q(val), ['at', x, y, ang]] + h + [['show_name', 'no'], ['do_not_autoplace', 'no'], e]


def snap(v):
    return round(round(v / 2.54) * 2.54, 4)


def main(model_path, choices_path, out):
    m = json.load(open(model_path))
    choices = json.load(open(choices_path))
    gnet = {}
    gpins = collections.defaultdict(set)
    for p in m['layers']['F_Cu']['pads']:
        if 'ref' in p:
            pn = pin_name(p['ref'], p['pin'])
            gnet[(p['ref'], pn)] = p['net'] or ''
            if pn:                      # SW1 mounting pads have an empty number
                gpins[p['ref']].add(pn)
    for i in range(1, 5):
        gpins[f'H{i}'] = set()

    def footprint_id(ref):
        if ref.startswith('H'):
            return 'MountingHole:MountingHole_2.2mm_M2'
        if ref in FP_OVERRIDE:
            return FP_OVERRIDE[ref][0] + ':' + FP_OVERRIDE[ref][1]
        c = choices[ref]
        name = c['fp'].replace('_Horizontal', '_Vertical') if c['lib'] == 'Connector_PinHeader_2.54mm' else c['fp']
        return c['lib'] + ':' + name

    libsyms, items, report = {}, [], []
    label_count = collections.Counter()

    def use_lib(lid, sym):
        if lid not in libsyms:
            s2 = list(sym)
            s2[1] = q(lid)
            libsyms[lid] = s2

    # ---- phase 1: measure every symbol cell (symbol + its labels)
    groups = []
    for gname, refs in GROUPS:
        cells = []
        for ref in refs:
            pins_needed = gpins[ref]
            npins = len({p for p in pins_needed if p != 'MP'})
            lib, name = symbol_for(ref, npins, 'MP' in pins_needed)
            sym = lib_symbol(lib, name)
            lid = f'{lib}:{name}'
            use_lib(lid, sym)
            pins = pins_of(sym)
            bx0, by0, bx1, by1 = bbox_of(sym)
            mx = {d: 2.54 for d in ('l', 'r', 't', 'b')}
            for (num, nm, px, py, ang, hid) in pins:
                kind, text, _ = net_kind(gnet.get((ref, num), ''))
                L = 2.54 if kind == 'nc' else len(text) * 1.05 + 5
                side = {0: 'l', 180: 'r', 90: 'b', 270: 't'}[int(ang) % 360]
                mx[side] = max(mx[side], L)
            mx['t'] += 3.0          # reference text
            mx['b'] += 3.0          # value text
            w = (bx1 - bx0) + mx['l'] + mx['r'] + 5.08
            h = (by1 - by0) + mx['t'] + mx['b'] + 5.08
            cells.append(dict(ref=ref, lid=lid, sym=sym, pins=pins, bb=(bx0, by0, bx1, by1), mx=mx, w=w, h=h,
                              pins_needed=pins_needed))
        groups.append((gname, cells))

    def pack_block(cells, maxw):
        x = y = rowh = bw = 0.0
        pos = []
        for c in cells:
            if x > 0 and x + c['w'] > maxw:
                x, y, rowh = 0.0, y + rowh, 0.0
            pos.append((x, y))
            x += c['w']
            rowh = max(rowh, c['h'])
            bw = max(bw, x)
        return pos, bw, y + rowh + 10.0          # + title

    def layout(Wp, Hp):
        blocks = []
        for gname, cells in groups:
            pos, bw, bh = pack_block(cells, 1e9 if gname == 'MCU' else 230.0)
            blocks.append([gname, cells, pos, bw, bh])
        blocks.append(['Nets d\'alimentation', [], [], 140.0, 35.0])
        mcu = blocks[0]
        mcu.append((20.32, 20.32))
        rx0 = 20.32 + mcu[3] + 20.0
        x, y, rowh = rx0, 20.32, 0.0
        for b in blocks[1:]:
            if x > rx0 and x + b[3] > Wp - 20:
                x, y, rowh = rx0, y + rowh + 10.0, 0.0
            b.append((x, y))
            x += b[3] + 15.0
            rowh = max(rowh, b[4])
        bottom = max(y + rowh, 20.32 + mcu[4])
        return blocks, bottom

    for paper, Wp, Hp in (('A2', 594.0, 420.0), ('A1', 841.0, 594.0), ('A0', 1189.0, 841.0)):
        blocks, bottom = layout(Wp, Hp)
        if bottom < Hp - 45:
            break

    # ---- phase 2: emit
    for gname, cells, pos, bw, bh, (ox, oy) in blocks:
        items.append(['text', q(gname), ['exclude_from_sim', 'no'], ['at', snap(ox), snap(oy + 5), 0],
                      ['effects', ['font', ['size', 3.0, 3.0], ['bold', 'yes']], ['justify', 'left', 'bottom']], ['uuid', U()]])
        for c, (cx, cy) in zip(cells, pos):
            ref, lid, pins, mx = c['ref'], c['lid'], c['pins'], c['mx']
            bx0, by0, bx1, by1 = c['bb']
            X = snap(ox + cx + mx['l'] - bx0 + 2.54)
            Y = snap(oy + 10.0 + cy + mx['t'] + by1 + 2.54)
            su = sym_uuid(ref)
            node = ['symbol', ['lib_id', q(lid)], ['at', X, Y, 0], ['unit', 1], ['body_style', 1],
                    ['exclude_from_sim', 'no'], ['in_bom', 'no' if ref.startswith('H') else 'yes'], ['on_board', 'yes'],
                    ['in_pos_files', 'yes'], ['dnp', 'no'], ['uuid', q(su)],
                    prop('Reference', ref, round(X + bx0, 2), round(Y - by1 - 1.5, 2), justify='left'),
                    prop('Value', value(ref), round(X + bx0, 2), round(Y - by0 + 2.5, 2), justify='left'),
                    prop('Footprint', footprint_id(ref), X, Y, hide=True),
                    prop('Datasheet', '', X, Y, hide=True)]
            sym_pin_nums = {p[0] for p in pins}
            for num in sorted(sym_pin_nums):
                node.append(['pin', q(num), ['uuid', U()]])
            node.append(['instances', ['project', q(PROJECT), ['path', q('/' + ROOT), ['reference', q(ref)], ['unit', 1]]]])
            items.append(node)
            missing = sorted(p for p in c['pins_needed'] if p not in sym_pin_nums and p != 'MP')
            if missing:
                report.append(f'!! {ref} ({lid}): pads without symbol pin {missing}')
            for (num, nm, px, py, ang, hid) in pins:
                ax, ay = round(X + px, 4), round(Y - py, 4)
                kind, text, _ = net_kind(gnet.get((ref, num), ''))
                if kind == 'nc':
                    items.append(['no_connect', ['at', ax, ay], ['uuid', U()]])
                    continue
                la = {0: 180, 180: 0, 90: 270, 270: 90}[int(ang) % 360]
                just = 'right' if la in (180, 270) else 'left'
                label_count[text] += 1
                if kind == 'local':
                    items.append(['label', q(text), ['at', ax, ay, la],
                                  ['effects', ['font', ['size', G, G]], ['justify', just, 'bottom']], ['uuid', U()]])
                else:
                    items.append(['global_label', q(text), ['shape', 'passive'], ['at', ax, ay, la],
                                  ['fields_autoplaced', 'yes'],
                                  ['effects', ['font', ['size', G, G]], ['justify', just]], ['uuid', U()],
                                  prop('Intersheetrefs', '${INTERSHEET_REFS}', ax, ay, hide=True)])
        if gname.startswith('Nets'):
            # GND and +3.3V are already driven by power-output pins (J1 GND, U2 VO): no PWR_FLAG there
            PWR = [('+3.3VA', '+3.3VA'), ('VBUS', 'VBUS'), ('VMOT', 'VBUS')]
            for i, (netname, psym) in enumerate(PWR):
                X, Y = snap(ox + 10 + i * 43.18), snap(oy + 25.4)
                for lid_name, val, ref in ((psym, netname, f'#PWR0{i + 1}'), ('PWR_FLAG', 'PWR_FLAG', f'#FLG0{i + 1}')):
                    sym = lib_symbol('power', lid_name)
                    lid = 'power:' + lid_name
                    use_lib(lid, sym)
                    flag = lid_name == 'PWR_FLAG'
                    items.append(['symbol', ['lib_id', q(lid)], ['at', X, Y, 180 if flag else 0], ['unit', 1],
                                  ['body_style', 1], ['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes'],
                                  ['in_pos_files', 'yes'], ['dnp', 'no'], ['uuid', U()],
                                  prop('Reference', ref, X, Y + 6, hide=True),
                                  prop('Value', val, X + 2, Y + 6 if flag else Y - 6, justify='left'),
                                  prop('Footprint', '', X, Y, hide=True), prop('Datasheet', '', X, Y, hide=True),
                                  ['pin', q('1'), ['uuid', U()]],
                                  ['instances', ['project', q(PROJECT), ['path', q('/' + ROOT), ['reference', q(ref)], ['unit', 1]]]]])
                items.append(['wire', ['pts', ['xy', X, Y], ['xy', X + 10.16, Y]], ['stroke', ['width', 0], ['type', 'default']], ['uuid', U()]])
                items.append(['global_label', q(netname), ['shape', 'passive'], ['at', X + 10.16, Y, 0], ['fields_autoplaced', 'yes'],
                              ['effects', ['font', ['size', G, G]], ['justify', 'left']], ['uuid', U()],
                              prop('Intersheetrefs', '${INTERSHEET_REFS}', X + 10.16, Y, hide=True)])

    sch = ['kicad_sch', ['version', 20260306], ['generator', q('eeschema')], ['generator_version', q('10.0')],
           ['uuid', q(ROOT)], ['paper', q(paper)],
           ['title_block', ['title', q('RobotBaseH743 — clone reconstruit depuis les Gerbers JLCPCB 6555536A_Y2')],
            ['date', q('2026-12-12')], ['rev', q('clone-1')],
            ['comment', 1, q('Netlist exacte (attributs Gerber X2). Valeurs des passifs supposées : à vérifier.')]],
           ['lib_symbols'] + list(libsyms.values())] + items + \
          [['sheet_instances', ['path', q('/'), ['page', q('1')]]], ['embedded_fonts', 'no']]
    open(out, 'w', encoding='utf-8').write(dump(sch) + '\n')
    print('\n'.join(report) or 'all pads have a symbol pin')
    print(f'paper={paper} bottom={bottom:.0f}mm symbols placed, labels={sum(label_count.values())}, distinct nets labelled={len(label_count)}')


if __name__ == '__main__':
    main(*sys.argv[1:4])
