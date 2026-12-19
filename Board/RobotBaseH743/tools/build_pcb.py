"""Build RobotBaseH743.kicad_pcb from the Gerber model + footprint choices.

Usage: python build_pcb.py model.json choices.json out.kicad_pcb
"""
import json, math, os, sys, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
import match
from common import pcb_net, value, sym_uuid, FP_OVERRIDE, pin_name

FPDIR = match.FPDIR
V = lambda x, y: pcbnew.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6)))
LAYERS = {'F_Cu': pcbnew.F_Cu, 'GROUND': pcbnew.In1_Cu, 'POWER': pcbnew.In2_Cu, 'B_Cu': pcbnew.B_Cu}
SHAPES = {'rect': pcbnew.PAD_SHAPE_RECT, 'roundrect': pcbnew.PAD_SHAPE_ROUNDRECT,
          'oval': pcbnew.PAD_SHAPE_OVAL, 'circle': pcbnew.PAD_SHAPE_CIRCLE}


def main(model_path, choices_path, out):
    m = json.load(open(model_path))
    choices = json.load(open(choices_path))
    board = pcbnew.CreateEmptyBoard()
    board.SetCopperLayerCount(4)
    board.SetLayerName(pcbnew.In1_Cu, 'GROUND')
    board.SetLayerName(pcbnew.In2_Cu, 'POWER')

    nets = {}

    def net(orig):
        name = pcb_net(orig)
        if not name:
            return None
        if name not in nets:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]

    holes = m['drill']

    def hole_at(x, y):
        for h in holes:
            cx, cy = (h['x'] + h['x2']) / 2 if h['slot'] else h['x'], (h['y'] + h['y2']) / 2 if h['slot'] else h['y']
            if abs(cx - x) < 0.01 and abs(cy - y) < 0.01:
                return h
        return None

    used_holes = set()

    # ---------- footprints ----------
    gpads = collections.defaultdict(dict)
    for p in m['layers']['F_Cu']['pads']:
        if 'ref' in p:
            p = dict(p, pin=pin_name(p['ref'], p['pin']))
            gpads[p['ref']][(p['pin'], p['x'], p['y'])] = p
    report = []
    for ref in sorted(gpads):
        g = list(gpads[ref].values())
        if ref in FP_OVERRIDE:
            lib, name, ren = FP_OVERRIDE[ref]
        else:
            lib, name, ren = choices[ref]['lib'], choices[ref]['fp'], {}
            if lib == 'Connector_PinHeader_2.54mm':
                name = name.replace('_Horizontal', '_Vertical')
        fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + '.pretty'), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        for p in fp.Pads():
            if p.GetNumber() in ren:
                p.SetNumber(ren[p.GetNumber()])
        lp = []
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            s, pos = p.GetSize(pcbnew.F_Cu), p.GetPosition()
            lp.append((p.GetNumber(), pos.x * 1e-6, pos.y * 1e-6, s.x * 1e-6, s.y * 1e-6, p.GetOrientationDegrees()))
        f = match.fit(g, lp)
        if not f or f[0] > 0.5:
            raise SystemExit(f'{ref}: footprint {lib}:{name} does not fit ({f})')
        err, serr, rdeg, tx, ty = f
        pads = list(fp.Pads())
        silk = [it for it in fp.GraphicalItems() if it.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS)]
        fp.SetOrientationDegrees(rdeg)
        fp.SetPosition(V(tx, ty))
        fp.SetReference(ref)
        fp.SetValue(value(ref))
        fp.SetPath(pcbnew.KIID_PATH('/' + sym_uuid(ref)))
        fp.GetField(pcbnew.FIELD_T_REFERENCE).SetVisible(False)       # original silkscreen is imported as graphics
        # pad-by-pad copy of the original copper
        free = list(g)
        for p in pads:
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                continue
            pp = p.GetPosition()
            cands = [q for q in free if q['pin'] == p.GetNumber()]
            q = min(cands, key=lambda q: math.hypot(q['x'] - pp.x * 1e-6, q['y'] - pp.y * 1e-6))
            free.remove(q)
            p.SetPosition(V(q['x'], q['y']))
            tot = (p.GetOrientationDegrees()) % 180
            w, h = (q['w'], q['h']) if abs(tot) < 1 or abs(tot - 180) < 1 else (q['h'], q['w'])
            for layer in (pcbnew.F_Cu,):
                p.SetShape(layer, SHAPES[q['shape']])
                p.SetSize(layer, V(w, h))
                if q['shape'] == 'roundrect':
                    p.SetRoundRectRadiusRatio(layer, min(0.5, q['r'] / min(w, h)))
            n = net(q['net'])
            if n:
                p.SetNet(n)
            hole = hole_at(q['x'], q['y'])
            if hole:
                used_holes.add(id(hole))
                if hole['slot']:
                    L = math.hypot(hole['x2'] - hole['x'], hole['y2'] - hole['y']) + hole['d']
                    vertical = abs(hole['x2'] - hole['x']) < 1e-6
                    horiz_in_pad = vertical == (abs(tot - 90) < 1)
                    p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_OBLONG)
                    p.SetDrillSize(V(L, hole['d']) if horiz_in_pad else V(hole['d'], L))
                else:
                    p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_CIRCLE)
                    p.SetDrillSize(V(hole['d'], hole['d']))
        for p in pads:   # NPTH of the footprint: mark matching drill holes as used
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                pp = p.GetPosition()
                h = hole_at(pp.x * 1e-6, pp.y * 1e-6)
                if h:
                    used_holes.add(id(h))
        board.Add(fp)
        for it in silk:   # keep library silk off the real silkscreen (original silk is imported below)
            it.SetLayer(pcbnew.User_9)
        report.append(f'{ref:10} {lib}:{name} rot={rdeg} lib_fit_err={err:.3f}')

    # mounting holes = remaining NPTH
    hn = 0
    for h in holes:
        if id(h) in used_holes or h['func'].startswith('Plated'):
            continue
        hn += 1
        lib, name = 'MountingHole', 'MountingHole_2.2mm_M2' if abs(h['d'] - 2.2) < 0.01 else None
        if not name:
            report.append(f'!! unassigned NPTH {h}')
            continue
        fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + '.pretty'), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetPosition(V(h['x'], h['y']))
        fp.SetReference(f'H{hn}')
        fp.SetValue(value(f'H{hn}'))
        fp.GetField(pcbnew.FIELD_T_REFERENCE).SetVisible(False)
        fp.SetPath(pcbnew.KIID_PATH('/' + sym_uuid(f'H{hn}')))
        board.Add(fp)
        for it in silk:   # keep library silk off the real silkscreen (original silk is imported below)
            it.SetLayer(pcbnew.User_9)
        report.append(f'H{hn:<9} {lib}:{name} at ({h["x"]}, {h["y"]})')

    # ---------- vias ----------
    nv = 0
    for p in m['layers']['F_Cu']['pads']:
        if p['func'] and p['func'].startswith('ViaPad'):
            h = hole_at(p['x'], p['y'])
            v = pcbnew.PCB_VIA(board)
            board.Add(v)
            v.SetViaType(pcbnew.VIATYPE_THROUGH)
            v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
            v.SetPosition(V(p['x'], p['y']))
            v.SetWidth(int(round(p['w'] * 1e6)))
            v.SetDrill(int(round((h['d'] if h else 0.4) * 1e6)))
            if h:
                used_holes.add(id(h))
            n = net(p['net'])
            if n:
                v.SetNet(n)
            nv += 1

    # ---------- tracks ----------
    nt = 0
    for lname, layer in LAYERS.items():
        for t in m['layers'][lname]['tracks']:
            if t['a'] == t['b']:
                continue
            tr = pcbnew.PCB_TRACK(board)
            board.Add(tr)
            tr.SetStart(V(*t['a']))
            tr.SetEnd(V(*t['b']))
            tr.SetWidth(int(round(t['w'] * 1e6)))
            tr.SetLayer(layer)
            n = net(t['net'])
            if n:
                tr.SetNet(n)
            nt += 1

    # ---------- outline ----------
    edge = m['layers']['Edge_Cuts']
    xs, ys = [], []
    for s in edge['lines']:
        sh = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        sh.SetStart(V(*s['a']))
        sh.SetEnd(V(*s['b']))
        sh.SetLayer(pcbnew.Edge_Cuts)
        sh.SetWidth(int(round(s['w'] * 1e6)))
        board.Add(sh)
        xs += [s['a'][0], s['b'][0]]
        ys += [s['a'][1], s['b'][1]]
    for a in edge['arcs']:
        (ax, ay), (bx, by), (cx, cy) = a['a'], a['b'], a['c']
        r = math.hypot(ax - cx, ay - cy)
        mx, my = (ax + bx) / 2 - cx, (ay + by) / 2 - cy
        k = r / math.hypot(mx, my)
        sh = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_ARC)
        sh.SetArcGeometry(V(ax, ay), V(cx + mx * k, cy + my * k), V(bx, by))
        sh.SetLayer(pcbnew.Edge_Cuts)
        sh.SetWidth(int(round(a['w'] * 1e6)))
        board.Add(sh)

    # ---------- planes ----------
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    for layer, netname, prio in ((pcbnew.In1_Cu, 'GND', 0), (pcbnew.In2_Cu, '+3.3V', 0)):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(net(netname))
        z.SetAssignedPriority(prio)
        z.SetZoneName(f'{netname}_plane')
        ol = z.Outline()
        ol.NewOutline()
        for (px, py) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            ol.Append(int(round(px * 1e6)), int(round(py * 1e6)))
        board.Add(z)

    # ---------- original silkscreen ----------
    ns = 0
    for s in m['layers']['F_Silkscreen']['lines']:
        if s['a'] == s['b']:
            continue
        sh = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        sh.SetStart(V(*s['a']))
        sh.SetEnd(V(*s['b']))
        sh.SetLayer(pcbnew.F_SilkS)
        sh.SetWidth(int(round(s['w'] * 1e6)))
        board.Add(sh)
        ns += 1

    # zones are filled afterwards by kicad-cli (ZONE_FILLER crashes in standalone Python)
    leftover = [h for h in holes if id(h) not in used_holes]
    board.Save(out)
    print('\n'.join(report))
    print(f'nets={len(nets)} vias={nv} tracks={nt} silk={ns} footprints={len(board.GetFootprints())}')
    print('unused drill holes:', [(h['x'], h['y'], h['d'], h['func']) for h in leftover if not h['func'].startswith('NonPlated')]
          + [(h['x'], h['y'], h['d']) for h in leftover if h['func'].startswith('NonPlated') and abs(h['d'] - 2.2) > 0.01])


if __name__ == '__main__':
    main(*sys.argv[1:4])
