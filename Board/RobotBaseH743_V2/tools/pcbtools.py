"""Small placement + grid router helpers on top of pcbnew (KiCad 10).

Grid router: 2 layers (F.Cu / B.Cu), 8 directions, vias allowed, turn penalty.
Obstacles = every copper item of another net, inflated by clearance + half track width.
"""
import heapq, math
import pcbnew

MM = 1e6
F, B = pcbnew.F_Cu, pcbnew.B_Cu
LAYERS = (F, B)


def mm(v):
    return v / MM


def V(x, y):
    return pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _rect_dist(px, py, x0, y0, x1, y1):
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def copper_items(board):
    """Yield (layer, kind, geom, netname). kind: seg (ax,ay,bx,by,hw) | rect (x0,y0,x1,y1) | circ (cx,cy,r)."""
    out = []
    for t in board.GetTracks():
        n = t.GetNetname()
        if t.GetClass() == 'PCB_VIA':
            p = t.GetPosition()
            for L in LAYERS:
                out.append((L, 'circ', (mm(p.x), mm(p.y), mm(t.GetWidth(F)) / 2), n))
        else:
            s, e = t.GetStart(), t.GetEnd()
            out.append((t.GetLayer() if t.GetLayer() in LAYERS else 'IN', 'seg',
                        (mm(s.x), mm(s.y), mm(e.x), mm(e.y), mm(t.GetWidth()) / 2), n))
    for fp in board.GetFootprints():
        for p in fp.Pads():
            n = p.GetNetname()
            for L in LAYERS:
                if not p.IsOnLayer(L):
                    continue
                bb = p.GetBoundingBox()
                if p.GetShape(L) == pcbnew.PAD_SHAPE_CIRCLE:
                    c = p.GetPosition()
                    out.append((L, 'circ', (mm(c.x), mm(c.y), mm(p.GetSize(L).x) / 2), n))
                else:
                    out.append((L, 'rect', (mm(bb.GetLeft()), mm(bb.GetTop()), mm(bb.GetRight()), mm(bb.GetBottom())), n))
            if p.HasHole():   # drilled hole blocks both layers (even NPTH without copper)
                c = p.GetPosition()
                ds = p.GetDrillSize()
                r = max(mm(ds.x), mm(ds.y)) / 2
                for L in LAYERS:
                    out.append((L, 'circ', (mm(c.x), mm(c.y), r), n or '#hole'))
    return out


def item_dist(kind, g, x, y):
    if kind == 'seg':
        return _seg_dist(x, y, *g[:4]) - g[4]
    if kind == 'rect':
        return _rect_dist(x, y, *g)
    return math.hypot(x - g[0], y - g[1]) - g[2]


def item_bbox(kind, g):
    if kind == 'seg':
        return min(g[0], g[2]) - g[4], min(g[1], g[3]) - g[4], max(g[0], g[2]) + g[4], max(g[1], g[3]) + g[4]
    if kind == 'rect':
        return g
    return g[0] - g[2], g[1] - g[2], g[0] + g[2], g[1] + g[2]


class Grid:
    def __init__(self, board, box, net, res=0.05, clearance=0.22, track_w=0.25, via_d=0.8, edge=0.5):
        self.x0, self.y0, x1, y1 = box
        self.res = res
        self.nx = int((x1 - self.x0) / res) + 1
        self.ny = int((y1 - self.y0) / res) + 1
        self.net = net
        items = copper_items(board)
        self.items = items
        hw = track_w / 2
        self.block = {L: bytearray(self.nx * self.ny) for L in LAYERS}
        self.vblock = bytearray(self.nx * self.ny)
        self.own = {L: bytearray(self.nx * self.ny) for L in LAYERS}
        dmax = clearance + max(hw, via_d / 2)
        for (L, kind, g, n) in items:
            bx0, by0, bx1, by1 = item_bbox(kind, g)
            i0, j0 = self.idx(bx0 - dmax, by0 - dmax)
            i1, j1 = self.idx(bx1 + dmax, by1 + dmax)
            same = (n == net) and n != ''
            for j in range(max(j0, 0), min(j1, self.ny - 1) + 1):
                y = self.y0 + j * res
                for i in range(max(i0, 0), min(i1, self.nx - 1) + 1):
                    x = self.x0 + i * res
                    d = item_dist(kind, g, x, y)
                    k = j * self.nx + i
                    if same:
                        if d <= -0.02 and L != 'IN':
                            self.own[L][k] = 1
                        continue
                    if L != 'IN' and d < clearance + hw:
                        self.block[L][k] = 1
                    if d < clearance + via_d / 2:
                        self.vblock[k] = 1
        # board edge
        bb = board.GetBoardEdgesBoundingBox()
        ex0, ey0, ex1, ey1 = mm(bb.GetLeft()) + edge, mm(bb.GetTop()) + edge, mm(bb.GetRight()) - edge, mm(bb.GetBottom()) - edge
        for j in range(self.ny):
            for i in range(self.nx):
                x, y = self.x0 + i * res, self.y0 + j * res
                if not (ex0 <= x <= ex1 and ey0 <= y <= ey1):
                    k = j * self.nx + i
                    self.block[F][k] = self.block[B][k] = self.vblock[k] = 1

    def idx(self, x, y):
        return int(round((x - self.x0) / self.res)), int(round((y - self.y0) / self.res))

    def xy(self, i, j):
        return self.x0 + i * self.res, self.y0 + j * self.res

    def free(self, L, i, j):
        if not (0 <= i < self.nx and 0 <= j < self.ny):
            return False
        k = j * self.nx + i
        return not self.block[L][k] or self.own[L][k]


DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def route(grid, starts, goal_fn, via_cost=40.0, turn_cost=3.0, allow_vias=True, max_expand=3_000_000):
    """starts: [(L,i,j)]; goal_fn(L,i,j)->bool. Returns list of (L,i,j) or None."""
    pq, best, prev = [], {}, {}
    for s in starts:
        st = (s[0], s[1], s[2], -1)
        best[st] = 0.0
        heapq.heappush(pq, (0.0, st))
    n = 0
    while pq:
        c, st = heapq.heappop(pq)
        if c > best.get(st, 1e18):
            continue
        L, i, j, d = st
        if goal_fn(L, i, j) and st not in [(s[0], s[1], s[2], -1) for s in starts]:
            path = [st]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return [(p[0], p[1], p[2]) for p in reversed(path)]
        n += 1
        if n > max_expand:
            return None
        for di, (dx, dy) in enumerate(DIRS):
            ni, nj = i + dx, j + dy
            if not grid.free(L, ni, nj):
                continue
            if dx and dy and not (grid.free(L, i + dx, j) and grid.free(L, i, j + dy)):
                continue
            nc = c + (1.4142 if dx and dy else 1.0) + (turn_cost if d not in (-1, di) else 0.0)
            ns = (L, ni, nj, di)
            if nc < best.get(ns, 1e18):
                best[ns] = nc
                prev[ns] = st
                heapq.heappush(pq, (nc, ns))
        if allow_vias and not grid.vblock[j * grid.nx + i]:
            OL = B if L == F else F
            ns = (OL, i, j, -1)
            nc = c + via_cost
            if grid.free(OL, i, j) and nc < best.get(ns, 1e18):
                best[ns] = nc
                prev[ns] = st
                heapq.heappush(pq, (nc, ns))
    return None


def path_to_copper(board, grid, path, net, width=0.25, via_d=0.8, via_drill=0.4, start_xy=None, end_xy=None):
    """Convert a grid path to tracks + vias; returns (n_tracks, n_vias)."""
    pts = [(L, *grid.xy(i, j)) for (L, i, j) in path]
    if start_xy:
        pts.insert(0, (pts[0][0], *start_xy))
    if end_xy:
        pts.append((pts[-1][0], *end_xy))
    # split by layer, add vias at layer changes
    nt = nv = 0
    runs, cur = [], [pts[0]]
    for p in pts[1:]:
        if p[0] != cur[-1][0]:
            runs.append(cur)
            v = pcbnew.PCB_VIA(board)
            board.Add(v)
            v.SetViaType(pcbnew.VIATYPE_THROUGH)
            v.SetLayerPair(F, B)
            v.SetPosition(V(p[1], p[2]))
            v.SetWidth(int(via_d * MM))
            v.SetDrill(int(via_drill * MM))
            v.SetNet(net)
            nv += 1
            cur = [p]
        else:
            cur.append(p)
    runs.append(cur)
    for run in runs:
        # merge collinear points
        simp = [run[0]]
        for k in range(1, len(run) - 1):
            a, b_, c = simp[-1], run[k], run[k + 1]
            cross = (b_[1] - a[1]) * (c[2] - b_[2]) - (b_[2] - a[2]) * (c[1] - b_[1])
            if abs(cross) > 1e-9:
                simp.append(b_)
        if len(run) > 1:
            simp.append(run[-1])
        for a, b_ in zip(simp, simp[1:]):
            if math.hypot(a[1] - b_[1], a[2] - b_[2]) < 1e-6:
                continue
            t = pcbnew.PCB_TRACK(board)
            board.Add(t)
            t.SetLayer(a[0])
            t.SetStart(V(a[1], a[2]))
            t.SetEnd(V(b_[1], b_[2]))
            t.SetWidth(int(width * MM))
            t.SetNet(net)
            nt += 1
    return nt, nv


def add_via(board, x, y, net, via_d=0.8, drill=0.4):
    v = pcbnew.PCB_VIA(board)
    board.Add(v)
    v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(F, B)
    v.SetPosition(V(x, y))
    v.SetWidth(int(via_d * MM))
    v.SetDrill(int(drill * MM))
    v.SetNet(net)
    return v


def courtyards(board, skip=()):
    out = []
    for fp in board.GetFootprints():
        if fp.GetReference() in skip:
            continue
        xs, ys = [], []
        for it in fp.GraphicalItems():
            if it.GetLayer() == pcbnew.F_CrtYd:
                bb = it.GetBoundingBox()
                xs += [mm(bb.GetLeft()), mm(bb.GetRight())]
                ys += [mm(bb.GetTop()), mm(bb.GetBottom())]
        if xs:
            out.append((fp.GetReference(), min(xs), min(ys), max(xs), max(ys)))
    return out


def find_spots(board, pad_offsets, court, near, radius=6.0, step=0.1, clearance=0.22, extra_free=()):
    """Find (x, y, rot) for a small SMD part.
    pad_offsets: [(dx, dy, w, h)] at rot 0; court: (half_w, half_h) courtyard at rot 0.
    Requires pads clear of other copper on F.Cu and courtyard clear of other courtyards."""
    silk = []          # original silkscreen strokes: keep new pads off them (clearance 0.15)
    for d in board.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS and d.GetClass() == 'PCB_SHAPE' and d.GetShape() == pcbnew.SHAPE_T_SEGMENT:
            s0, e0 = d.GetStart(), d.GetEnd()
            if math.hypot(mm(s0.x) - near[0], mm(s0.y) - near[1]) < radius + 8:
                silk.append(('seg', (mm(s0.x), mm(s0.y), mm(e0.x), mm(e0.y), mm(d.GetWidth()) / 2 + 0.15 - clearance)))
    items = [(k, g) for (L, k, g, n) in copper_items(board) if L == F
             and _rect_dist(near[0], near[1], *item_bbox(k, g)) < radius + 3]
    cys = courtyards(board)
    found = []
    nx = int(radius / step)
    for dj in range(-nx, nx + 1):
        for di in range(-nx, nx + 1):
            x, y = near[0] + di * step, near[1] + dj * step
            dist = math.hypot(x - near[0], y - near[1])
            if dist > radius:
                continue
            for rot in (0, 90):
                hw, hh = court if rot == 0 else (court[1], court[0])
                if any(not (x + hw < c[1] or x - hw > c[3] or y + hh < c[2] or y - hh > c[4]) for c in cys):
                    continue
                ok = True
                for (dx, dy, w, h) in pad_offsets:
                    px, py = (x + dx, y + dy) if rot == 0 else (x + dy, y - dx)
                    pw, ph = (w, h) if rot == 0 else (h, w)
                    r = (px - pw / 2, py - ph / 2, px + pw / 2, py + ph / 2)
                    for (k, g) in items + silk:
                        bx0, by0, bx1, by1 = item_bbox(k, g)
                        if bx1 < r[0] - 1 or bx0 > r[2] + 1 or by1 < r[1] - 1 or by0 > r[3] + 1:
                            continue
                        # distance between rect r and item: sample the rect outline
                        for sx, sy in ((r[0], r[1]), (r[2], r[1]), (r[0], r[3]), (r[2], r[3]), (px, py),
                                       (px, r[1]), (px, r[3]), (r[0], py), (r[2], py)):
                            if item_dist(k, g, sx, sy) < clearance:
                                ok = False
                                break
                        if not ok:
                            break
                    if not ok:
                        break
                if ok:
                    found.append((dist, x, y, rot))
    found.sort()
    return found
