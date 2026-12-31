#!/usr/bin/env python3
"""Places the Pheme-RX RF front-end board (80 x 65 mm, 4 layers) from the schematic.

python3 gen_pcb.py            -> ../rf_frontend.kicad_pcb (placement, filter tracks, ground vias)
python3 route.py              -> autoroute the rest (freerouting), pours, checks
Run gen_sch.py first; the netlist is exported with kicad-cli.
"""
import json, math, os, subprocess, sys, tempfile
import pcbnew
from pcblib import read_netlist, load_fp, courtyard, mm, V, PRJ, HERE
import chain, gen_sch

W, H = 80.0, 65.0            # board size
OX, OY = 100.0, 50.0         # board origin on the sheet
EDGE = 0.35                  # copper keep-away from the board edge
GAP = 0.15                   # courtyard gap
HOLES = [(4.0, 4.0), (W - 4.0, 4.0), (4.0, H - 4.0), (W - 4.0, H - 4.0)]
RF_W = 0.36                  # 50 ohm microstrip, 0.21 mm prepreg (JLC04161H-7628), er 4.4
VIA_D, VIA_DR = 0.6, 0.3

def P(x, y):
    return V(OX + x, OY + y)

def xy(v):
    return (v.x / 1e6 - OX, v.y / 1e6 - OY)

# ---------------------------------------------------------------------------
class Board:
    def __init__(self):
        self.b = pcbnew.BOARD()
        self.b.SetCopperLayerCount(4)
        self.fps = {}
        self.nets = {}
        self.rects = {'F': [], 'B': []}
        self.tracks = []
        self.vpts = []           # via centres: bottom pads keep clear of them

    def net(self, name):
        if name not in self.nets:
            n = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(n)
            self.nets[name] = n
        return self.nets[name]

    # occupied rectangles per side, board-relative mm
    def free(self, side, r, m=GAP):
        x0, y0, x1, y1 = r
        if x0 < EDGE or y0 < EDGE or x1 > W - EDGE or y1 > H - EDGE:
            return False
        for a in self.rects[side]:
            if x0 < a[2] + m and x1 > a[0] - m and y0 < a[3] + m and y1 > a[1] - m:
                return False
        return True

    def reserve(self, side, r):
        for s in (('F', 'B') if side == 'FB' else (side,)):
            self.rects[s].append(r)

    def crt(self, fp, side):
        lay = pcbnew.F_CrtYd if side == 'F' else pcbnew.B_CrtYd
        fp.BuildCourtyardCaches()
        c = fp.GetCourtyard(lay)
        bb = c.BBox() if c.OutlineCount() else fp.GetBoundingBox(False)
        x0, y0 = xy(bb.GetOrigin()); x1, y1 = xy(bb.GetEnd())
        return (x0, y0, x1, y1)

    def move(self, ref, x, y, rot=0, side='F'):
        fp = self.fps[ref]
        if fp.IsFlipped():
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetOrientationDegrees(0)
        fp.SetPosition(P(x, y))
        fp.SetOrientationDegrees(rot)
        if side == 'B':
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        return self.crt(fp, side)

    def place(self, ref, x, y, rot=0, side='F', check=False):
        r = self.move(ref, x, y, rot, side)
        if check and not self.free(side, r):
            return None
        self.reserve('FB' if self.is_tht(ref) else side, r)
        self.fps[ref].placed = True
        return r

    def is_tht(self, ref):
        return any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in self.fps[ref].Pads())

    def near(self, ref, x, y, side='F', rots=(0, 90, 180, 270), step=0.25, rmax=40):
        """first free spot on a square spiral around (x, y)"""
        n = int(rmax / step)
        for k in range(n):
            ring = [(i, j) for i in range(-k, k + 1) for j in range(-k, k + 1) if max(abs(i), abs(j)) == k]
            ring.sort(key=lambda ij: ij[0] ** 2 + ij[1] ** 2)
            for i, j in ring:
                for rot in rots:
                    xx, yy = x + i * step, y + j * step
                    r = self.move(ref, xx, yy, rot, side)
                    if self.free(side, r) and self.pads_clear(ref):
                        self.reserve('FB' if self.is_tht(ref) else side, r)
                        self.fps[ref].placed = True
                        return xx, yy, rot
        raise RuntimeError(f'no room for {ref} near {x},{y}')

    def try_near(self, ref, *a, **k):
        try:
            return self.near(ref, *a, **k)
        except RuntimeError as e:
            print(e)
            self.move(ref, -20, -20)

    def pads_clear(self, ref, m=0.5):
        """pads of a footprint keep clear of foreign vias"""
        for p in self.fps[ref].Pads():
            px, py = xy(p.GetPosition())
            hx, hy = p.GetSize().x / 2e6 + m, p.GetSize().y / 2e6 + m
            for vx, vy, vn in self.vpts:
                if abs(vx - px) < max(hx, hy) and abs(vy - py) < max(hx, hy) and vn != p.GetNetname():
                    return False
        return True

    def via_ok(self, x, y, net, m=0.2):
        """a through via at (x, y) keeps clear of foreign pads (both sides) and tracks"""
        rv = VIA_D / 2 + m
        for f in self.fps.values():
            if not f.placed: continue
            for p in f.Pads():
                if p.GetNetname() == net: continue
                px, py = xy(p.GetPosition())
                hx, hy = p.GetBoundingBox().GetWidth() / 2e6, p.GetBoundingBox().GetHeight() / 2e6
                if abs(px - x) < hx + rv and abs(py - y) < hy + rv:
                    return False
        for t in self.tracks:
            if t.GetNetname() == net: continue
            a = xy(t.GetStart()); b = xy(t.GetEnd())
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy or 1e-9
            u = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
            if math.hypot(a[0] + u * dx - x, a[1] + u * dy - y) < t.GetWidth() / 2e6 + rv:
                return False
        for vx, vy, vn in self.vpts:
            if vn != net and math.hypot(vx - x, vy - y) < VIA_D + m:
                return False
        return True

    def pad(self, ref, num):
        for p in self.fps[ref].Pads():
            if p.GetNumber() == num:
                return p
        raise KeyError(ref + '.' + num)

    def track(self, a, b, width, layer=pcbnew.F_Cu, net=None, lock=True):
        if abs(a[0] - b[0]) < 1e-4 and abs(a[1] - b[1]) < 1e-4:
            return
        t = pcbnew.PCB_TRACK(self.b)
        t.SetStart(P(*a)); t.SetEnd(P(*b))
        t.SetWidth(mm(width)); t.SetLayer(layer)
        if net is not None: t.SetNet(net)
        t.SetLocked(lock)
        self.b.Add(t)
        self.tracks.append(t)
        return t

    def via(self, x, y, net, lock=True):
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(P(x, y))
        v.SetWidth(mm(VIA_D)); v.SetDrill(mm(VIA_DR))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetNet(net)
        v.SetLocked(lock)
        self.b.Add(v)
        self.vpts.append((x, y, net.GetNetname()))
        return v

    def text(self, s, x, y, size=1.0, layer=pcbnew.F_SilkS, rot=0, bold=False):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(s); t.SetPosition(P(x, y)); t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
        t.SetTextThickness(mm(size * (0.2 if bold else 0.15)))
        t.SetTextAngleDegrees(rot)
        if layer in (pcbnew.B_SilkS, pcbnew.B_Fab):
            t.SetMirrored(True)
        self.b.Add(t)
        return t

# ---------------------------------------------------------------------------
def build(B, comps, nets):
    for ref, c in sorted(comps.items()):
        if not c['fp']:
            continue
        fp = load_fp(c['fp'])
        fp.SetReference(ref); fp.SetValue(c['value'])
        fp.SetPath(pcbnew.KIID_PATH(c['tstamps'] + c['uuid']))
        fp.SetSheetname(c['names']); fp.SetSheetfile(c['props'].get('Sheetfile', ''))
        if c['dnp']:
            fp.SetDNP(True)
        fp.placed = False
        B.b.Add(fp)
        B.fps[ref] = fp
    for name, nodes in nets.items():
        n = B.net(name)
        for ref, pin in nodes:
            if ref not in B.fps: continue
            for p in B.fps[ref].Pads():
                if p.GetNumber() == pin:
                    p.SetNet(n)

def outline(B):
    pts = [(0, 0), (W, 0), (W, H), (0, H)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        s = pcbnew.PCB_SHAPE(B.b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(*a)); s.SetEnd(P(*b))
        s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(mm(0.1))
        B.b.Add(s)

# ---------------------------------------------------------------------------
def parts_by_block():
    P_ = json.load(open(os.path.join(HERE, 'parts.json')))
    blk = {}
    for p in P_:
        blk.setdefault(p['blk'], []).append(p)
    return blk

def place_filter(B, blk, ps, name, x0, yline, flip=False):
    """chain placement; x0 = left edge of the block, yline = line y. Returns pre-route info."""
    r = chain.place_chain(name, ps)
    bx0 = r['bbox'][0]
    sgn = -1 if flip else 1
    out = {}
    for p in ps:
        lx, ly, rot = r['place'][p['ref']]
        x = x0 + (lx - bx0); y = yline + sgn * ly
        if flip and rot in (90, 270): rot = 360 - rot
        B.place(p['ref'], x, y, rot)
        out[p['ref']] = (x, y)
    vias = [(x0 + (vx - bx0), yline + sgn * vy) for vx, vy in r['vias']]
    return dict(ps=ps, vias=vias, ox=x0 - bx0, yline=yline, sgn=sgn, r=r, name=name)

def preroute_filter(B, info):
    """series pads joined on the line, shunt columns to the line, far pads to ground vias"""
    ps = {p['ref']: p for p in info['ps']}
    els = json.load(open(os.path.join(HERE, 'values', info['name'] + '.json')))
    yl = info['yline']
    gnd = B.net('GND')
    def pc(ref, num):
        return xy(B.pad(ref, num).GetPosition())
    # series parts in line order
    series = sorted([p for p in info['ps'] if p['tag']['t'] in chain.SERIES and p['tag'].get('n', 0) == 0],
                    key=lambda p: p['tag']['el'])
    seg = {}   # element index of a shunt -> (xa, xb) line segment of its node
    order = [(e, i) for i, e in enumerate(els)]
    for k, (e, i) in enumerate(order):
        if e['type'] in chain.SERIES: continue
        prev = [s for s in series if s['tag']['el'] < i]
        nxt = [s for s in series if s['tag']['el'] > i]
        xa = pc(prev[-1]['ref'], '2')[0] if prev else None
        xb = pc(nxt[0]['ref'], '1')[0] if nxt else None
        seg[i] = (xa, xb)
    # line between consecutive series parts
    for a, b in zip(series, series[1:]):
        pa = B.pad(a['ref'], '2'); pb = B.pad(b['ref'], '1')
        if pa.GetNetname() == pb.GetNetname():
            B.track(xy(pa.GetPosition()), xy(pb.GetPosition()), RF_W, net=pa.GetNet())
    # series extras (parallel caps) to the main part
    for s in series:
        for p in info['ps']:
            if p['tag']['el'] == s['tag']['el'] and p['tag'].get('n', 0) > 0 and p['tag']['t'] in chain.SERIES:
                for num in ('1', '2'):
                    pa = B.pad(s['ref'], num); pb = B.pad(p['ref'], num)
                    B.track(xy(pa.GetPosition()), xy(pb.GetPosition()), 0.3, net=pa.GetNet())
    # shunt columns
    cols = {}
    beside = info['r']['beside']
    for p in info['ps']:
        t = p['tag']
        if t['t'] in chain.SERIES or p['ref'] in beside: continue
        x, y = xy(B.fps[p['ref']].GetPosition())
        cols.setdefault((t['el'], round(x, 2), y > yl), []).append(p)
    vias = list(info['vias'])
    for (ei, x, _), col in cols.items():
        col.sort(key=lambda p: abs(xy(B.fps[p['ref']].GetPosition())[1] - yl))
        xa, xb = seg[ei]
        p0 = col[0]
        near = min(B.fps[p0['ref']].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl))
        nx, ny = xy(near.GetPosition())
        lo = xa if xa is not None else nx
        hi = xb if xb is not None else nx
        if lo > hi: lo, hi = hi, lo
        tx = min(max(nx, lo), hi)
        if math.hypot(tx - nx, yl - ny) > 2.5:
            print('long stub', info['name'], p0['ref'], near.GetNumber(), (round(nx, 2), round(ny, 2)), (round(tx, 2), round(yl, 2)), seg[ei])
        B.track((nx, ny), (tx, yl), RF_W if abs(ny - yl) < 2 else 0.3, net=near.GetNet())
        if xa is None and xb is None:
            pass
        prev_far = None
        for p in col:
            pads = sorted(B.fps[p['ref']].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl))
            if prev_far is not None:
                B.track(xy(prev_far.GetPosition()), xy(pads[0].GetPosition()), 0.3, net=pads[0].GetNet())
            prev_far = pads[-1]
        if prev_far.GetNetname() == 'GND':
            fx, fy = xy(prev_far.GetPosition())
            v = min(vias, key=lambda v: (v[0] - fx) ** 2 + (v[1] - fy) ** 2)
            vias.remove(v)
            B.via(*v, gnd)
            B.track((fx, fy), v, 0.4, net=gnd)
    # extra caps of L-C series shunts: top pad to the first cap's top pad, bottom pad to a via
    for ref, c0 in beside.items():
        a = min(B.fps[ref].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl))
        b0 = min(B.fps[c0].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl))
        B.track(xy(a.GetPosition()), xy(b0.GetPosition()), 0.3, net=a.GetNet())
        far = max(B.fps[ref].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl))
        fx, fy = xy(far.GetPosition())
        v = min(vias, key=lambda v: (v[0] - fx) ** 2 + (v[1] - fy) ** 2)
        vias.remove(v)
        B.via(*v, gnd)
        B.track((fx, fy), v, 0.4, net=gnd)
    # first/last node with no series part on one side: join columns of that node on the line
    for ei, (xa, xb) in seg.items():
        if xa is None or xb is None:
            xs = [xy(min(B.fps[p['ref']].Pads(), key=lambda q: abs(xy(q.GetPosition())[1] - yl)).GetPosition())[0]
                  for (e2, _, _s), col in cols.items() if e2 == ei for p in col[:1]]
            end = xb if xa is None else xa
            pts = sorted(xs + [end])
            n = B.pad(series[0]['ref'] if xa is None else series[-1]['ref'], '1' if xa is None else '2').GetNet()
            for a, b in zip(pts, pts[1:]):
                B.track((a, yl), (b, yl), RF_W, net=n)

def gnd_vias(B, refs, side='F'):
    """a ground via next to every ground pad of the given parts (outside the courtyard if possible)"""
    gnd = B.net('GND')
    for ref in refs:
        fp = B.fps[ref]
        cx, cy = xy(fp.GetPosition())
        for p in fp.Pads():
            if p.GetNetname() != 'GND' or p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH: continue
            px, py = xy(p.GetPosition())
            sx, sy = p.GetSize().x / 1e6, p.GetSize().y / 1e6
            # direction away from the footprint centre
            dx, dy = px - cx, py - cy
            if abs(dx) < 0.05 and abs(dy) < 0.05:     # exposed pad: via in the middle
                B.via(px, py, gnd)
                continue
            if abs(dx) * sy >= abs(dy) * sx:
                cand = [(px + math.copysign(sx / 2 + 0.45, dx), py)]
            else:
                cand = [(px, py + math.copysign(sy / 2 + 0.45, dy))]
            for vx, vy in cand:
                r = (vx - 0.35, vy - 0.35, vx + 0.35, vy + 0.35)
                if B.free(side, r, 0.05) and B.via_ok(vx, vy, 'GND'):
                    B.via(vx, vy, gnd)
                    B.track((px, py), (vx, vy), 0.4, layer=pcbnew.F_Cu if side == 'F' else pcbnew.B_Cu, net=gnd)
                    B.reserve(side, r)
                    break

# ---------------------------------------------------------------------------
def place_amp(B, ps, x0, yl, bottom_anchor):
    """MMIC on the line, DC blocks either side, first choke under the output node; bias on the bottom"""
    role = {}
    for p in ps:
        t = p['tag']
        role[(t.get('role'), t.get('side'), t.get('n'))] = p['ref']
    gnd = []
    dc_in = role[('dc', 'in', 0)]
    ph = chain.pad_half(B.fps[dc_in].GetFPID().GetLibItemName().wx_str())
    w_in = courtyard(B.fps[dc_in].GetFPID().GetUniStringLibId())[0]
    B.place(dc_in, x0 + w_in / 2, yl, 0)
    if ('dc', 'in', 1) in role:
        B.place(role[('dc', 'in', 1)], x0 + w_in / 2, yl - 1.75, 0)
    u = role[('mmic', None, None)]
    B.move(u, 0, 0, 90)
    p1 = xy(B.pad(u, '1').GetPosition()); p3 = xy(B.pad(u, '3').GetPosition())
    c0 = B.crt(B.fps[u], 'F')
    ux = x0 + w_in + GAP - c0[0]
    uy = yl - p1[1]
    B.place(u, ux, uy, 90)
    p3 = xy(B.pad(u, '3').GetPosition())
    ucrt = B.crt(B.fps[u], 'F')
    dc_out = role[('dc', 'out', 0)]
    w_out = courtyard(B.fps[dc_out].GetFPID().GetUniStringLibId())[0]
    xo = ucrt[2] + GAP + w_out / 2
    B.place(dc_out, xo, yl, 0)
    if ('dc', 'out', 1) in role:
        B.place(role[('dc', 'out', 1)], xo, yl - 1.75, 0)
    ch0 = role[('choke', None, 0)]
    Lc = courtyard(B.fps[ch0].GetFPID().GetUniStringLibId())[0]
    B.place(ch0, (p3[0] + xo - w_out / 2) / 2 + 0.2, yl + chain.LINE + Lc / 2, 90)
    # RF tracks
    def T(a, an, b, bn, w=RF_W):
        pa = B.pad(a, an); pb = B.pad(b, bn)
        B.track(xy(pa.GetPosition()), xy(pb.GetPosition()), w, net=pa.GetNet())
    T(dc_in, '2', u, '1')
    T(u, '3', dc_out, '1')
    pc = xy(B.pad(ch0, '2').GetPosition())
    B.track(pc, (pc[0], yl), 0.3, net=B.pad(ch0, '2').GetNet())
    for k in ('in', 'out'):
        if ('dc', k, 1) in role:
            m = role[('dc', k, 0)]; e = role[('dc', k, 1)]
            for num in ('1', '2'):
                T(m, num, e, num, 0.3)
    # the rest on the bottom, near the amplifier
    ax, ay = bottom_anchor
    order = [('choke', None, 1), ('rbias', None, None), ('dec', None, 0), ('dec', None, 1), ('dec', None, 2),
             ('fb', None, None), ('q', None, None), ('rg', None, None)]
    for k in order:
        if k in role:
            B.near(role[k], ax, ay, 'B')
    return dict(mmic=u, end=xo + w_out / 2)

def place_relay(B, ref, anchor=None, region=None):
    """relay on the bottom: the spot and rotation with the shortest contact connections"""
    fp = B.fps[ref]
    contact = [p for p in fp.Pads() if p.GetNumber() not in ('A1', 'A2') and p.GetNetname() not in ('', 'GND')]
    targets = {}
    for p in contact:
        n = p.GetNetname()
        pts = []
        for f in B.fps.values():
            if f is fp or not f.placed: continue
            for q in f.Pads():
                if q.GetNetname() == n:
                    pts.append(xy(q.GetPosition()))
        targets[p.GetNumber()] = pts
    if anchor is None:
        allp = [q for v in targets.values() for q in v]
        anchor = (sum(q[0] for q in allp) / len(allp), sum(q[1] for q in allp) / len(allp)) if allp else (W / 2, H / 2)
    best = None
    for rot in (0, 90, 180, 270):
        try:
            x, y, _ = B.near(ref, anchor[0], anchor[1], 'B', rots=(rot,), rmax=25)
        except RuntimeError:
            continue
        B.rects['B'].pop()
        cost = 0.0
        for num, pts in targets.items():
            pp = xy(B.pad(ref, num).GetPosition())
            if pts:
                cost += min(math.hypot(pp[0] - q[0], pp[1] - q[1]) for q in pts)
        cost += 0.5 * math.hypot(x - anchor[0], y - anchor[1])
        if best is None or cost < best[0]:
            best = (cost, x, y, rot)
    _, x, y, rot = best
    B.place(ref, x, y, rot, 'B')

def refs_to_fab(B):
    """two-pin passives: reference on the fab layer (assembly drawing), silk stays readable"""
    for r, f in B.fps.items():
        t = f.Reference()
        if len(f.Pads()) <= 3 and r[0] in 'CRLDF' and not r.startswith('FL'):
            t.SetLayer(pcbnew.B_Fab if f.IsFlipped() else pcbnew.F_Fab)
            t.SetTextSize(pcbnew.VECTOR2I(mm(0.5), mm(0.5)))
            t.SetTextThickness(mm(0.08))
            t.SetPosition(f.GetPosition())
            t.SetTextAngleDegrees(0)
        else:
            t.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
            t.SetTextThickness(mm(0.12))
        f.Value().SetVisible(False) if hasattr(f.Value(), 'SetVisible') else None

def silk(B):
    S = pcbnew.F_SilkS
    B.text('ANT', 7.4, 8.2, 1.0, bold=True)
    B.text('ADC', W - 7.6, 8.2, 1.0, bold=True)
    B.text('Pheme-RX RF front-end  rev draft', 40, 1.6, 1.0)
    B.text('Pheme-RX RF front-end  rev draft', 40, 1.6, 1.0, layer=pcbnew.B_SilkS)

def main():
    net = os.path.join(tempfile.gettempdir(), 'rf_frontend.net')
    subprocess.run(['kicad-cli', 'sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', net,
                    os.path.join(PRJ, 'rf_frontend.kicad_sch')], check=True, capture_output=True)
    comps, nets = read_netlist(net)
    B = Board()
    build(B, comps, nets)
    outline(B)
    blk = parts_by_block()
    refs_of = lambda b: [p['ref'] for p in blk[b]]
    val = {r: comps[r]['value'] for r in comps}
    # ---- mounting holes and wire pads (both sides)
    hs = sorted([r for r in B.fps if r.startswith('H')], key=lambda r: int(r[1:]))
    for r, (x, y) in zip(hs, HOLES):
        B.place(r, x, y)
    jref = {val[r]: r for r in B.fps if r.startswith('J')}
    B.place(jref['SMA ANT'], 4.76, 14, 0)
    B.place(jref['SMA OUT (ADC)'], W - 4.76, 14, 180)
    B.place(jref['PWR/I2C'], 2.6, 23.0, 0)
    B.place(jref['EXT OUT'], 2.6, 39.6, 0)
    B.place(jref['EXT IO'], 7.4, 38.0, 0)
    # ---- HF row, line y = 14
    yl = 14.0
    ins = {p['tag'].get('role'): p for p in blk['in']}
    inp = {p['ref']: p for p in blk['in']}
    r100k = [r for r in inp if r.startswith('R')][0]
    dcs = sorted([p for p in blk['in'] if p['tag'].get('role') == 'dc'], key=lambda p: p['tag']['n'])
    diodes = [r for r in inp if r.startswith('D')]
    B.place(dcs[0]['ref'], 10.5, yl, 0)
    B.place(dcs[1]['ref'], 10.5, yl - 1.95, 0)
    B.place(r100k, 8.9, yl + chain.LINE + 1.53, 270)
    B.place(diodes[0], 13.4, yl + chain.LINE + 1.4, 90)
    B.place(diodes[1], 13.4, yl - chain.LINE - 1.4, 270)
    att = {p['ref']: p for p in blk['att']}
    u_att = [r for r in att if r.startswith('U')][0]
    B.move(u_att, 0, 0, 0)
    p2 = xy(B.pad(u_att, '2').GetPosition())
    B.place(u_att, 16.4 - p2[0] - 2.0 + 2.0, yl - p2[1], 0)
    for r in sorted(att):
        if r != u_att:
            B.try_near(r, 16.4, yl + 4.2 if r.startswith('C') else yl - 4.0, 'F', rots=(0, 90))
    x = B.crt(B.fps[u_att], 'F')[2] + 0.3
    for r_ in sorted(att):
        if r_ != u_att and B.fps[r_].placed:
            pass
    hb = place_filter(B, 'hpf_bcb', blk['hpf_bcb'], 'hpf_bcb', x, 11.4)
    x = max(B.crt(B.fps[p['ref']], 'F')[2] for p in blk['hpf_bcb']) + 0.3
    lp = place_filter(B, 'lpf30', blk['lpf30'], 'lpf30', x, yl)
    x = max(B.crt(B.fps[p['ref']], 'F')[2] for p in blk['lpf30']) + 0.3
    hfa = place_amp(B, blk['hfa'], x, yl, (x + 5.0, 20.0))
    print('HF row ends at', round(hfa['end'], 2), '(out block starts at 68.9)')
    outp = sorted([p for p in blk['out'] if p['tag'].get('role') == 'dc'], key=lambda p: p['tag']['n'])
    B.place(outp[0]['ref'], 70.6, yl, 0)
    B.place(outp[1]['ref'], 70.6, yl - 1.95, 0)
    # ---- middle band
    hv = place_filter(B, 'hpf_vhf', blk['hpf_vhf'], 'hpf_vhf', 5.0, 26.0)
    nf = place_filter(B, 'bsf_fm', blk['bsf_fm'], 'bsf_fm', 14.2, 26.0)
    l1 = place_amp(B, blk['lna1'], 35.0, 27.0, (40.0, 31.0))
    l2 = place_amp(B, blk['lna2'], 61.0, 27.0, (66.0, 31.0))
    # ---- bank: column-major serpentine, F1 top-left; cells packed per row
    cells = [(0, 0), (0, 1), (1, 1), (1, 0), (2, 0), (2, 1), (3, 1), (3, 0)]
    rowc = [43.5, 55.5]
    X0, X1 = 25.0, 77.0
    sizes = {}
    for i in range(8):
        name = gen_sch.BANK[i][0]
        if name == 'saw':
            sizes[i] = (5.7, None)
        else:
            r = chain.place_chain(name, blk[f'bank{i + 1}'])
            sizes[i] = (r['bbox'][2] - r['bbox'][0], r)
    xpos = {}
    for rw in (0, 1):
        idx = sorted([i for i, (c, w) in enumerate(cells) if w == rw], key=lambda i: cells[i][0])
        tot = sum(sizes[i][0] for i in idx)
        x1 = X1 if rw == 0 else 72.3          # bottom-right corner: mounting hole
        gap = (x1 - X0 - tot) / (len(idx) - 1)
        if gap < 0.3: print('bank row', rw, 'too long by', round(0.3 * 3 - (x1 - X0 - tot), 2))
        x = X0
        for i in idx:
            xpos[i] = x
            x += sizes[i][0] + gap
    bank = []
    centers = {}
    for i, (c, rw) in enumerate(cells):
        name = gen_sch.BANK[i][0]
        b = f'bank{i + 1}'
        w, r = sizes[i]
        if name == 'saw':
            ref = refs_of(b)[0]
            B.place(ref, xpos[i] + w / 2, rowc[rw], 90)
            bank.append(None)
        else:
            y0, y1 = r['bbox'][1], r['bbox'][3]
            bank.append(place_filter(B, b, blk[b], name, xpos[i], rowc[rw] - (y0 + y1) / 2))
        centers[i] = (xpos[i] + w / 2, rowc[rw])
        B.text(f'F{i + 1}', xpos[i] + w / 2, rowc[rw] - 6.2 if rw == 0 else rowc[rw] + 6.2, 0.9, bold=True)
    # ---- filter tracks and ground vias (before the bottom side, so relays keep clear of the vias)
    for info in [hb, lp, hv, nf] + [b for b in bank if b]:
        preroute_filter(B, info)
    for b in list(blk):
        pass
    # ---- relays on the bottom
    for i in range(8):
        place_relay(B, refs_of(f'k_bank{i + 1}')[0], anchor=centers[i])
    for k in ('k_split_in', 'k_bcb', 'k_hfa_in', 'k_hfa_out', 'k_split_out', 'k_notch', 'k_lna1_in', 'k_lna1_out'):
        for r in refs_of(k):
            if r.startswith('K'):
                place_relay(B, r)
    # bypass resistor of the optional MW HPF next to its relay
    for r in refs_of('k_bcb'):
        if r.startswith('R'):
            k = [q for q in refs_of('k_bcb') if q.startswith('K')][0]
            kx, ky = xy(B.fps[k].GetPosition())
            B.try_near(r, kx, ky, 'B', rots=(0, 90))
    # ---- control: expanders and pull-ups on top, drivers and pull-downs on the bottom
    ctl = {p['ref']: p for p in blk['ctl']}
    cv = lambda r: comps[r]['value']
    exp = sorted([r for r in ctl if cv(r) == 'PCA9555PW'], key=lambda r: int(r[1:]))
    drv = sorted([r for r in ctl if cv(r) == 'TBD62083AFWG'], key=lambda r: int(r[1:]))
    ldo = [r for r in ctl if cv(r).startswith('AP2112')][0]
    B.try_near(exp[0], 17.5, 42.0, 'F', rots=(0,))
    B.try_near(exp[1], 17.5, 54.5, 'F', rots=(0,))
    B.try_near(ldo, 7.0, 59.0, 'F', rots=(0, 90))
    B.try_near(drv[0], 17.5, 45.0, 'B', rots=(0,))
    B.try_near(drv[1], 41.0, 9.0, 'B', rots=(0, 90))
    rest = [r for r in ctl if r not in exp + drv + [ldo] and not r.startswith(('J', 'H'))]
    for r in sorted(rest, key=lambda r: (r[0], int(''.join(ch for ch in r if ch.isdigit())))):
        nets_r = {p.GetNetname() for p in B.fps[r].Pads()}
        side = 'B' if any(n.endswith('_D') for n in nets_r) else 'F'
        # anchor: the expander / driver it connects to
        tgt = None
        for f in exp + drv + [ldo]:
            if nets_r & {p.GetNetname() for p in B.fps[f].Pads()} - {'GND', '+5V', '+3V3'}:
                tgt = f; break
        if tgt is None:
            tgt = ldo if ('+3V3' in nets_r or '+5V' in nets_r) and side == 'F' else drv[0]
        tx, ty = xy(B.fps[tgt].GetPosition())
        B.try_near(r, tx, ty, side, rots=(0, 90))
    unplaced = [r for r, f in B.fps.items() if not f.placed]
    if unplaced:
        print('unplaced:', unplaced)
    # ---- ground vias for everything else
    for r, f in B.fps.items():
        if r.startswith(('H', 'J')): continue
        side = 'B' if f.IsFlipped() else 'F'
        if any(r in info['r']['place'] for info in [hb, lp, hv, nf] + [b for b in bank if b]): continue
        gnd_vias(B, [r], side)
    refs_to_fab(B)
    silk(B)
    out = os.path.join(PRJ, 'rf_frontend.kicad_pcb')
    B.b.SetFileName(out)
    pcbnew.SaveBoard(out, B.b)
    print('saved', out, len(B.fps), 'footprints,', len(B.tracks), 'tracks')

if __name__ == '__main__':
    main()
