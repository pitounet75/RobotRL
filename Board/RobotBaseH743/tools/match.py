"""Match every Gerber component to a KiCad library footprint (position + rotation fit).

Usage: python match.py model.json choices.json
"""
import json, math, os, sys, collections, re
import pcbnew

FPDIR = r'C:/Program Files/KiCad/10.0/share/kicad/footprints'
LIBS = ['Capacitor_SMD', 'Resistor_SMD', 'LED_SMD', 'Diode_SMD', 'Inductor_SMD', 'Crystal',
        'Package_QFP', 'Package_SO', 'Package_DFN_QFN', 'Sensor_Motion', 'Package_TO_SOT_SMD',
        'Connector_JST', 'Connector_PinHeader_2.54mm', 'Connector_USB', 'Button_Switch_SMD']
# Restrict the search per reference prefix to keep it fast and sensible
PREFIX_LIBS = {
    'C': ['Capacitor_SMD', 'Crystal'], 'R': ['Resistor_SMD'], 'D': ['LED_SMD', 'Diode_SMD'],
    'FB': ['Inductor_SMD', 'Resistor_SMD', 'Capacitor_SMD'],
    'U1': ['Package_QFP'], 'U2': ['Package_TO_SOT_SMD'], 'U4': ['Package_SO'],
    'MPU': ['Sensor_Motion', 'Package_DFN_QFN'], 'J1': ['Connector_USB'],
    'SW': ['Button_Switch_SMD'],
}
CONN_LIBS = ['Connector_JST', 'Connector_PinHeader_2.54mm']
MM = 1e-6


def libs_for(ref):
    if ref == 'C112972':
        return ['Crystal']
    for k in ('U1', 'U2', 'U4', 'J1', 'MPU', 'FB', 'SW'):
        if ref.startswith(k):
            return PREFIX_LIBS[k]
    m = re.match(r'^([A-Z]+)\d+$', ref)
    if m and m.group(1) in PREFIX_LIBS and ref not in ('J3',):
        return PREFIX_LIBS[m.group(1)]
    return CONN_LIBS


_cache = {}


def lib_fps(lib):
    if lib in _cache:
        return _cache[lib]
    path = os.path.join(FPDIR, lib + '.pretty')
    out = []
    for name in pcbnew.FootprintEnumerate(path):
        fp = pcbnew.FootprintLoad(path, name)
        pads = []
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            s = p.GetSize(pcbnew.F_Cu)
            pos = p.GetPosition()
            pads.append((p.GetNumber(), pos.x * MM, pos.y * MM, s.x * MM, s.y * MM, p.GetOrientationDegrees()))
        out.append((name, pads))
    _cache[lib] = out
    return out


def rot(x, y, deg):
    # KiCad orientation is CCW in a Y-down frame: (x, y) -> (x cos + y sin, -x sin + y cos)
    a = math.radians(deg)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def fit(gpads, lpads):
    if len(gpads) != len(lpads):
        return None
    best = None
    gby = collections.defaultdict(list)
    for g in gpads:
        gby[g['pin']].append(g)
    lby = collections.defaultdict(list)
    for l in lpads:
        lby[l[0]].append(l)
    if sorted((k, len(v)) for k, v in gby.items()) != sorted((k, len(v)) for k, v in lby.items()):
        return None
    anchor = min(gby, key=lambda k: (len(gby[k]), k))
    g0 = gby[anchor][0]
    for r in (0, 90, 180, 270):
        for l0 in lby[anchor]:
            lx, ly = rot(l0[1], l0[2], r)
            tx, ty = g0['x'] - lx, g0['y'] - ly
            err, serr = 0.0, 0.0
            for g in gpads:
                cands = []
                for l in lby[g['pin']]:
                    x, y = rot(l[1], l[2], r)
                    cands.append((math.hypot(x + tx - g['x'], y + ty - g['y']), l))
                d, l = min(cands, key=lambda c: c[0])
                err = max(err, d)
                o = (l[5] + r) % 180
                w, h = (l[3], l[4]) if abs(o) < 1 or abs(o - 180) < 1 else (l[4], l[3])
                serr = max(serr, abs(w - g['w']), abs(h - g['h']))
            if best is None or (err, serr) < (best[0], best[1]):
                best = (err, serr, r, tx, ty)
    return best


def main(model_path, out_path):
    m = json.load(open(model_path))
    comp = collections.defaultdict(dict)
    for p in m['layers']['F_Cu']['pads']:
        if 'ref' in p:
            comp[p['ref']][(p['pin'], p['x'], p['y'])] = p
    choices = {}
    for ref in sorted(comp):
        gpads = list(comp[ref].values())
        results = []
        for lib in libs_for(ref):
            for name, lpads in lib_fps(lib):
                f = fit(gpads, lpads)
                if f and f[0] < 0.05:
                    results.append((f[0] + f[1] * 0.2, lib, name, f))
        results.sort()
        if results:
            sc, lib, name, f = results[0]
            choices[ref] = {'lib': lib, 'fp': name, 'pos_err': round(f[0], 4), 'size_err': round(f[1], 4),
                            'rot': f[2], 'x': round(f[3], 4), 'y': round(f[4], 4),
                            'alts': [r[2] for r in results[1:4]]}
            print(f"{ref:10} {lib}:{name:55} rot={f[2]:3} pos_err={f[0]:.4f} size_err={f[1]:.3f}  alts={[r[2] for r in results[1:3]]}")
        else:
            choices[ref] = None
            print(f"{ref:10} -- NO MATCH ({len(gpads)} pads)")
    json.dump(choices, open(out_path, 'w'), indent=1)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
