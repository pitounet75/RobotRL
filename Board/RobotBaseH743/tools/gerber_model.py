"""Parse KiCad-exported Gerber X2 + Excellon into a JSON board model.

Coordinates are converted to KiCad space: mm, Y down (KiCad Gerbers flip Y).
Usage: python gerber_model.py <gerber_dir> <out.json>
"""
import json, math, os, re, sys, glob

def num(s):
    return float(s)

class Aperture:
    def __init__(self, code, kind, params, func):
        self.code, self.kind, self.params, self.func = code, kind, params, func

    def shape(self):
        k, p = self.kind, self.params
        if k == 'C':
            return {'shape': 'circle', 'w': p[0], 'h': p[0], 'rot': 0.0}
        if k == 'R':
            return {'shape': 'rect', 'w': p[0], 'h': p[1], 'rot': 0.0}
        if k == 'O':
            return {'shape': 'oval', 'w': p[0], 'h': p[1], 'rot': 0.0}
        if k == 'RoundRect':
            r = p[0]
            pts = [(p[1], p[2]), (p[3], p[4]), (p[5], p[6]), (p[7], p[8])]
            # corner centres are inset by r; full pad = edges + 2r
            e1 = math.dist(pts[0], pts[1])
            e2 = math.dist(pts[1], pts[2])
            ang = math.degrees(math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0]))
            w, h = e1 + 2 * r, e2 + 2 * r
            ang = round(ang / 90.0) * 90.0 if abs(ang - round(ang / 90.0) * 90.0) < 0.5 else ang
            # normalise to w along X
            a = ang % 180.0
            if abs(a - 90.0) < 0.5:
                w, h, a = h, w, 0.0
            return {'shape': 'roundrect', 'w': w, 'h': h, 'rot': -a, 'r': r,
                    'ratio': r / min(w, h) if min(w, h) else 0}
        return {'shape': 'unknown:' + k, 'w': 0, 'h': 0, 'rot': 0.0}


def parse_gerber(path):
    txt = open(path, encoding='utf-8', errors='replace').read()
    ff = re.search(r'%TF\.FileFunction,([^*]*)\*%', txt)
    out = {'file': os.path.basename(path), 'function': ff.group(1) if ff else '',
           'pads': [], 'tracks': [], 'regions': [], 'lines': [], 'arcs': []}
    m = re.search(r'%FSLAX(\d)(\d)Y(\d)(\d)\*%', txt)
    dec = int(m.group(2))
    sc = 10.0 ** dec
    aps, cur_func = {}, None
    ap = None
    x = y = 0.0
    mode = 'G01'
    region = False
    contour = []
    P = N = None
    # tokenise into extended commands %...% and word commands ...*
    for tok in re.finditer(r'%([^%]*)%|([^%*\s][^%*]*)\*', txt):
        ext, word = tok.group(1), tok.group(2)
        if ext is not None:
            for cmd in ext.split('*'):
                cmd = cmd.strip()
                if not cmd:
                    continue
                if cmd.startswith('TA.AperFunction,'):
                    cur_func = cmd.split(',', 1)[1]
                elif cmd == 'TD' or cmd.startswith('TD.'):
                    what = cmd[3:] if cmd.startswith('TD.') else ''
                    if what in ('', 'AperFunction'):
                        cur_func = None
                    if what in ('', 'P'):
                        P = None
                    if what in ('', 'N'):
                        N = None
                elif cmd.startswith('TO.P,'):
                    P = cmd[5:].split(',')
                elif cmd.startswith('TO.N,'):
                    N = cmd[5:]
                elif cmd.startswith('AD'):
                    mm = re.match(r'ADD(\d+)([A-Za-z_]+),?(.*)', cmd)
                    if mm:
                        params = [float(v) for v in mm.group(3).split('X')] if mm.group(3) else []
                        aps[int(mm.group(1))] = Aperture(int(mm.group(1)), mm.group(2), params, cur_func)
            continue
        w = word.strip()
        if w.startswith('G04') or w in ('G75', 'M02', 'G74'):
            continue
        if w in ('G01', 'G02', 'G03'):
            mode = w
            continue
        if w == 'G36':
            region, contour = True, []
            continue
        if w == 'G37':
            if len(contour) > 2:
                out['regions'].append({'net': N, 'pts': contour})
            region, contour = False, []
            continue
        mm = re.match(r'^(G0[123])?(?:X(-?\d+))?(?:Y(-?\d+))?(?:I(-?\d+))?(?:J(-?\d+))?(D0[123])?$', w)
        dm = re.match(r'^D(\d+)$', w)
        if dm and int(dm.group(1)) >= 10:
            ap = aps[int(dm.group(1))]
            continue
        if not mm:
            continue
        if mm.group(1):
            mode = mm.group(1)
        nx = int(mm.group(2)) / sc if mm.group(2) else x
        ny = int(mm.group(3)) / sc if mm.group(3) else y
        i = int(mm.group(4)) / sc if mm.group(4) else 0.0
        j = int(mm.group(5)) / sc if mm.group(5) else 0.0
        d = mm.group(6)
        K = lambda a, b: (round(a, 6), round(-b, 6))   # to KiCad space
        if d == 'D03':
            s = ap.shape()
            rec = {'x': K(nx, ny)[0], 'y': K(nx, ny)[1], 'func': ap.func, 'net': N, **s}
            if P:
                rec['ref'], rec['pin'] = P[0], P[1]
                rec['pinfunc'] = P[2] if len(P) > 2 else ''
            out['pads'].append(rec)
        elif d == 'D01':
            if region:
                if not contour:
                    contour.append(K(x, y))
                contour.append(K(nx, ny))
            elif mode == 'G01':
                width = ap.params[0] if ap and ap.kind == 'C' else 0
                seg = {'a': K(x, y), 'b': K(nx, ny), 'w': width, 'net': N, 'func': ap.func if ap else None}
                (out['tracks'] if ap and ap.func and ap.func.startswith('Conductor') else out['lines']).append(seg)
            else:
                out['arcs'].append({'a': K(x, y), 'b': K(nx, ny), 'c': K(x + i, y + j),
                                    'cw': mode == 'G02', 'w': ap.params[0] if ap else 0})
        elif d == 'D02':
            if region and contour:
                if len(contour) > 2:
                    out['regions'].append({'net': N, 'pts': contour})
                contour = []
        x, y = nx, ny
    return out


def parse_drill(path):
    holes, tools, func = [], {}, {}
    cur = None
    last_func = None
    route = None
    for line in open(path, encoding='utf-8', errors='replace'):
        line = line.strip()
        m = re.match(r'; #@! TA\.AperFunction,(.*)', line)
        if m:
            last_func = m.group(1)
            continue
        m = re.match(r'^T(\d+)C([\d.]+)$', line)
        if m:
            tools[int(m.group(1))] = float(m.group(2))
            func[int(m.group(1))] = last_func
            continue
        m = re.match(r'^T(\d+)$', line)
        if m:
            cur = int(m.group(1))
            continue
        m = re.match(r'^G00X(-?[\d.]+)Y(-?[\d.]+)$', line)
        if m:
            route = (float(m.group(1)), -float(m.group(2)))
            continue
        m = re.match(r'^G01X(-?[\d.]+)Y(-?[\d.]+)$', line)
        if m and route:
            holes.append({'x': route[0], 'y': route[1], 'x2': float(m.group(1)), 'y2': -float(m.group(2)),
                          'd': tools[cur], 'func': func[cur], 'slot': True})
            continue
        if line in ('M15', 'M16', 'M17', 'G05'):
            if line == 'M16':
                route = None
            continue
        m = re.match(r'^X(-?[\d.]+)Y(-?[\d.]+)$', line)
        if m and cur:
            holes.append({'x': float(m.group(1)), 'y': -float(m.group(2)), 'd': tools[cur],
                          'func': func[cur], 'slot': False})
            continue
        m = re.match(r'^X(-?[\d.]+)Y(-?[\d.]+)G85X(-?[\d.]+)Y(-?[\d.]+)$', line)
        if m and cur:
            holes.append({'x': float(m.group(1)), 'y': -float(m.group(2)), 'x2': float(m.group(3)),
                          'y2': -float(m.group(4)), 'd': tools[cur], 'func': func[cur], 'slot': True})
    return holes


def main(src, dst):
    model = {'layers': {}, 'drill': []}
    for f in sorted(glob.glob(os.path.join(src, '*.gbr'))):
        name = os.path.basename(f).split('-', 1)[1][:-4]
        model['layers'][name] = parse_gerber(f)
    for f in glob.glob(os.path.join(src, '*.drl')):
        model['drill'] += parse_drill(f)
    json.dump(model, open(dst, 'w'), indent=0)
    for n, L in model['layers'].items():
        print(f"{n:16} {L['function']:28} pads={len(L['pads']):4} tracks={len(L['tracks']):4} "
              f"regions={len(L['regions']):3} lines={len(L['lines']):5} arcs={len(L['arcs'])}")
    print('drill holes', len(model['drill']), 'slots', sum(h['slot'] for h in model['drill']))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
