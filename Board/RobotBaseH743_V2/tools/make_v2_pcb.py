"""Apply the V2 fixes to a copy of the clone PCB.

Usage: python make_v2_pcb.py in.kicad_pcb out.kicad_pcb result.json
1. MPU6050 INT -> a free U1 EXTI-capable pin (router picks the reachable one).
2. 4.7k pull-ups on I2C2/I2C3 SDA/SCL near their connectors.
3. USB shield -> GND through 1M // 4.7nF near J1.
"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
from pcbtools import Grid, route, path_to_copper, find_spots, add_via, F, B, V, mm, MM

FPLIB = r'C:/Program Files/KiCad/10.0/share/kicad/footprints'
TRACK, VIA_D, VIA_DRILL, CLR = 0.25, 0.6, 0.3, 0.2

src, dst, res_path = sys.argv[1:4]
board = pcbnew.LoadBoard(src)
fps = {f.GetReference(): f for f in board.GetFootprints()}
result = {'parts': {}, 'routes': {}}


def net(name):
    n = board.FindNet(name)
    if n is None:
        n = pcbnew.NETINFO_ITEM(board, name)
        board.Add(n)
    return n


def pad(ref, num):
    return next(p for p in fps[ref].Pads() if p.GetNumber() == num)


def pad_cells(grid, p, L, acc=0.0):
    bb = p.GetBoundingBox()
    i0, j0 = grid.idx(mm(bb.GetLeft()) - acc, mm(bb.GetTop()) - acc)
    i1, j1 = grid.idx(mm(bb.GetRight()) + acc, mm(bb.GetBottom()) + acc)
    out = set()
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            x, y = grid.xy(i, j)
            if p.HitTest(V(x, y), int(acc * MM)) and 0 <= i < grid.nx and 0 <= j < grid.ny:
                out.add((L, i, j))
    return out


def box_around(*pts, margin=9.0):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    x0 = math.floor((min(xs) - margin) * 40) / 40 + 0.025   # cells land on x.x25 / x.x75 (U1/MPU pad centres)
    y0 = math.floor((min(ys) - margin) * 40) / 40 + 0.025
    return (x0, y0, max(xs) + margin, max(ys) + margin)


def pos(p):
    return mm(p.GetPosition().x), mm(p.GetPosition().y)


def plan_pad(p, netname, targets=None, via_ok=True):
    """Dry run: return a plan (cost, grid, path, via_end) or None. Nothing is written to the board."""
    nt = board.FindNet(netname)
    p.SetNet(nt)
    px, py = pos(p)
    tpos = [pos(t) for t in targets] if targets else []
    orig = []
    for t in targets or []:          # targets temporarily join the net so their clearance does not block the approach
        orig.append((t, t.GetNet()))
        t.SetNet(nt)
    grid = Grid(board, box_around((px, py), *tpos, margin=6.0), netname, res=0.05, clearance=CLR, track_w=TRACK, via_d=VIA_D)
    for t, n0 in orig:
        t.SetNet(n0)
        # target pads keep blocking vias (their clearance was waived only for tracks)
        bb = t.GetBoundingBox()
        r = CLR + VIA_D / 2
        i0, j0 = grid.idx(mm(bb.GetLeft()) - r - 0.05, mm(bb.GetTop()) - r - 0.05)
        i1, j1 = grid.idx(mm(bb.GetRight()) + r + 0.05, mm(bb.GetBottom()) + r + 0.05)
        for j in range(max(j0, 0), min(j1, grid.ny - 1) + 1):
            for i in range(max(i0, 0), min(i1, grid.nx - 1) + 1):
                x, y = grid.xy(i, j)
                dx = max(mm(bb.GetLeft()) - x, 0, x - mm(bb.GetRight()))
                dy = max(mm(bb.GetTop()) - y, 0, y - mm(bb.GetBottom()))
                if math.hypot(dx, dy) < r:
                    grid.vblock[j * grid.nx + i] = 1
    start = pad_cells(grid, p, F)
    if targets:
        goal = set()
        for t in targets:
            goal |= pad_cells(grid, t, F)
        goal_fn = lambda L, i, j: (L, i, j) in goal
    else:
        excl = pad_cells(grid, p, F, 0.15) | pad_cells(grid, p, B, 0.15)
        goal_fn = lambda L, i, j: (L, i, j) not in excl and grid.own[L][j * grid.nx + i]
    plans = []
    path = route(grid, list(start), goal_fn, allow_vias=True, max_expand=400_000)
    if path:
        nv = sum(1 for a, b_ in zip(path, path[1:]) if a[0] != b_[0])
        plans.append((len(path) * grid.res + 2.0 * nv, grid, path, False))
    if via_ok:      # alternative: short stub to a via into the plane
        def vgoal(L, i, j):
            x, y = grid.xy(i, j)
            return L == F and not grid.vblock[j * grid.nx + i] and math.hypot(x - px, y - py) >= 0.95
        vpath = route(grid, list(start), vgoal, allow_vias=False, max_expand=400_000)
        if vpath:
            plans.append((len(vpath) * grid.res + 1.5, grid, vpath, True))
    return (min(plans, key=lambda t: t[0]), (px, py)) if plans else None


def commit(plan, netname, tag):
    (cost, grid, path, via_end), start_xy = plan
    nt = board.FindNet(netname)
    path_to_copper(board, grid, path, nt, width=TRACK, via_d=VIA_D, via_drill=VIA_DRILL, start_xy=start_xy)
    nv = sum(1 for a, b_ in zip(path, path[1:]) if a[0] != b_[0])
    if via_end:
        L, i, j = path[-1]
        add_via(board, *grid.xy(i, j), nt, VIA_D, VIA_DRILL)
        nv += 1
    result['routes'][tag] = f'{netname}: {len(path) * grid.res:.2f} mm, {nv} via(s)'
    return path[-1], grid


def place_and_route(ref, lib, name, value, near, nets, routes, radius=6.0, tries=60, keep=4):
    """Place a 2-pad part at the best routable spot near `near`.
    routes: [(pad_number, netname, via_ok)] routed in that order."""
    fp = pcbnew.FootprintLoad(os.path.join(FPLIB, lib + '.pretty'), name)
    fp.SetReference(ref)
    fp.SetValue(value)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    offs = [(mm(p.GetPosition().x), mm(p.GetPosition().y), mm(p.GetSize(F).x), mm(p.GetSize(F).y)) for p in fp.Pads()]
    xs, ys = [], []
    for it in fp.GraphicalItems():
        if it.GetLayer() == pcbnew.F_CrtYd:
            bb = it.GetBoundingBox()
            xs += [mm(bb.GetLeft()), mm(bb.GetRight())]
            ys += [mm(bb.GetTop()), mm(bb.GetBottom())]
    court = (max(abs(min(xs)), max(xs)), max(abs(min(ys)), max(ys)))
    spots = find_spots(board, offs, court, near, radius=radius, step=0.25, clearance=CLR + 0.05)
    for it in fp.GraphicalItems():          # library silkscreen -> User.9 like the clone; reference on F.Fab
        if it.GetLayer() == pcbnew.F_SilkS:
            it.SetLayer(pcbnew.User_9)
    fp.Reference().SetLayer(pcbnew.F_Fab)
    pads = {p.GetNumber(): p for p in fp.Pads()}
    for num, n in zip(sorted(pads), nets):
        pads[num].SetNet(net(n))
    fp.SetPosition(V(*spots[0][1:3]))
    board.Add(fp)
    fps[ref] = fp
    best = None
    ok = 0
    for (dist, x, y, rot) in spots[:tries]:
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(V(x, y))
        plans = []
        for num, netname, via_ok in routes:
            pl = plan_pad(pads[num], netname, via_ok=via_ok)
            if pl is None:
                break
            plans.append(pl)
        else:
            cost = sum(pl[0][0] for pl in plans) + dist
            if best is None or cost < best[0]:
                best = (cost, x, y, rot)
            ok += 1
            if ok >= keep:
                break
    if best is None and radius < 9:      # widen the search once
        more = [sp for sp in find_spots(board, offs, court, near, radius=9.0, step=0.25, clearance=CLR + 0.05)
                if sp[0] > radius - 0.01 or sp not in spots[:tries]]
        for (dist, x, y, rot) in more[:400]:
            fp.SetOrientationDegrees(rot)
            fp.SetPosition(V(x, y))
            if all(plan_pad(pads[num], netname, via_ok=via_ok) for num, netname, via_ok in routes):
                best = (0, x, y, rot)
                break
    if best is None:
        board.Save(dst)
        raise SystemExit(f'no routable spot for {ref} near {near} ({len(spots)} spots)')
    cost, x, y, rot = best
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(V(x, y))
    for num, netname, via_ok in routes:      # re-plan on the final spot, then commit pad by pad
        pl = plan_pad(pads[num], netname, via_ok=via_ok)
        if pl is None:
            board.Save(dst)
            raise SystemExit(f'route vanished for {ref}.{num}')
        commit(pl, netname, f'{ref}.{num}')
    result['parts'][ref] = {'value': value, 'fp': f'{lib}:{name}', 'x': round(x, 3), 'y': round(y, 3), 'rot': rot, 'nets': nets}


# ---------------------------------------------------------------- 1. MPU6050 INT
net('/MPU_INT')
mpu_int = pad('MPU6050', '12')
# EXTI-capable free pins on U1's top edge, closest first (LQFP100: 84=PD3 85=PD4 83=PD2 82=PD1 81=PD0 88=PD7 ...)
CAND = ['84', '85', '83', '82', '81', '80', '79', '78', '88', '90', '91', '96']
cands = [pad('U1', n) for n in CAND if pad('U1', n).GetNetname().startswith('unconnected') or not pad('U1', n).GetNetname()]
pl = None
for c in cands:                     # one candidate at a time: only the chosen pin loses its clearance
    pl = plan_pad(mpu_int, '/MPU_INT', targets=[c], via_ok=False)
    if pl is not None:
        cands = [c]
        break
if pl is None:
    raise SystemExit('MPU_INT route failed')
end, grid = commit(pl, '/MPU_INT', 'MPU_INT')
L, i, j = end
ex, ey = grid.xy(i, j)
hit = next(p for p in cands if p.HitTest(V(ex, ey)))
hit.SetNet(board.FindNet('/MPU_INT'))
result['mpu_int_pin'] = {'pin': hit.GetNumber(), 'name': hit.GetPinFunction()}

# ---------------------------------------------------------------- 2. I2C pull-ups
PULL = [('R6', 'I2C_2', '2', '/I2C2_SDA'), ('R7', 'I2C_2', '3', '/I2C2_SCL'),
        ('R8', 'I2C_3', '2', '/I2C3_SDA'), ('R9', 'I2C_3', '3', '/I2C3_SCL')]
for ref, conn, pin, sig in PULL:
    cx, cy = pos(pad(conn, pin))
    place_and_route(ref, 'Resistor_SMD', 'R_0402_1005Metric', '4.7k', (cx, cy + 2.5), ['+3.3V', sig],
                    [('2', sig, False), ('1', '+3.3V', True)])

# ---------------------------------------------------------------- 3. USB shield RC
shield = [p for p in fps['J1'].Pads() if p.GetNumber() == 'SH']
sx, sy = pos(shield[2])           # lower-right shield tab
for ref, lib, name, val in (('R10', 'Resistor_SMD', 'R_0402_1005Metric', '1M'),
                            ('C26', 'Capacitor_SMD', 'C_0402_1005Metric', '4.7nF')):
    place_and_route(ref, lib, name, val, (sx + 2.5, sy + 1.0), ['/USB_SHIELD', 'GND'],
                    [('1', '/USB_SHIELD', False), ('2', 'GND', True)], radius=7.0)

board.Save(dst)
json.dump(result, open(res_path, 'w'), indent=1)
print(json.dumps(result, indent=1))
