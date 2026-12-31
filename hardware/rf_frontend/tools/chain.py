"""Compact placement of a ladder filter: series parts on a straight line, shunt parts
in short columns beside it, a ground via at the far end of every shunt column."""
import json, os
from pcblib import Packer, courtyard, HERE

SERIES = ('seC', 'seL', 'seLCp')
GAP = 0.15          # courtyard to courtyard
LINE = 0.95        # shunt columns start this far from the line centre (series courtyard 0.775 + gap)
VIA = 0.8           # space reserved for a ground via (0.6 mm via + margin)

def pad_half(fpid):
    return {'0402': 0.48, '0603': 0.775, '0805': 0.95, '1210': 1.4, '1206': 1.5}[next(k for k in ('0402', '0603', '0805', '1210', '1206') if k in fpid)]

def place_chain(name, parts):
    """parts: list of parts.json entries of one filter block.
    Returns dict(place={ref: (x, y, rot)}, vias=[(x, y)], bbox, pin=(x_in, x_out)) with the line at y = 0."""
    els = json.load(open(os.path.join(HERE, 'values', name + '.json')))
    by = {}
    for p in parts:
        t = p['tag']
        by.setdefault(t['el'], []).append(p)
    pk = Packer(GAP)
    place, vias = {}, []
    cursor = 0.0
    node_x = 0.0           # x of the current node's first pad on the line
    stubs = [0.0]
    x_in = None

    def rect(fp, x, y, rot):
        w, h, _, _ = courtyard(fp)
        if rot % 180: w, h = h, w
        return (x - w / 2, y - h / 2, x + w / 2, y + h / 2)

    def put(p, x, y, rot):
        place[p['ref']] = (x, y, rot)
        pk.add(*rect(p['fp'], x, y, rot))

    def column(stack, side, x0):
        """stack of parts from the line outwards; returns (x, ys) of the first free spot"""
        lens = [courtyard(p['fp'])[0] for p in stack]
        wid = max(courtyard(p['fp'])[1] for p in stack)
        x = x0
        while True:
            ys, y = [], LINE
            ok = True
            for L in lens:
                yc = y + L / 2
                ys.append(side * yc)
                y += L + GAP
            yv = y + VIA / 2 - GAP
            for p, yc in zip(stack, ys):
                r = rect(p['fp'], x, yc, 90)
                if not pk.free(*r): ok = False; break
            if ok and not pk.free(x - VIA / 2, side * yv - VIA / 2, x + VIA / 2, side * yv + VIA / 2):
                ok = False
            if ok:
                return x, ys, side * yv, wid
            x += 0.05

    beside = {}            # extra cap of an L-C series shunt -> the first cap it sits beside
    def has_extras(i):
        return 0 <= i < len(els) and els[i]['type'] in SERIES and len(by[i]) > 1
    for ei, e in enumerate(els):
        ps = by[ei]
        t = e['type']
        if t in SERIES:
            main = [p for p in ps if p['tag'].get('n', 0) == 0][0]
            extra = [p for p in ps if p['tag'].get('n', 0) > 0]
            ph = pad_half(main['fp'])
            x = max(cursor, max(stubs) - 0.45) + ph
            if x_in is None: x_in = x - ph
            hm = courtyard(main['fp'])[1]
            def stack_ys():
                ys, y = [], -hm / 2
                for p in extra:
                    h = courtyard(p['fp'])[1]
                    ys.append(y - GAP - h / 2); y -= GAP + h
                return ys
            eys = stack_ys()
            while True:
                if pk.free(*rect(main['fp'], x, 0, 0)) and all(pk.free(*rect(p['fp'], x, yk, 0)) for p, yk in zip(extra, eys)):
                    break
                x += 0.05
            put(main, x, 0, 0)
            for p, yk in zip(extra, eys):
                put(p, x, yk, 0)
            node_x = x + ph
            cursor = node_x - 2 * ph
            stubs = [node_x]
        else:
            if x_in is None: x_in = 0.0
            Ls = [p for p in ps if p['tag']['sub'] == 'L']
            Cs = sorted([p for p in ps if p['tag']['sub'] == 'C'], key=lambda p: (p['tag'].get('n', 0), p['tag'].get('depth', 0)))
            if t == 'shLCs':
                cols = [Ls + Cs[:1]]
                extra_c = Cs[1:]
            else:
                cols = [[p] for p in Ls + Cs]
                extra_c = []
            # keep the side of a neighbouring series part's parallel caps free
            sides_ok = (1, -1)
            for col in cols:
                best = None
                for side in (sides_ok if len(col) == 1 else (1,)):
                    x, ys, yv, wid = column(col, side, node_x - 0.45)
                    score = x
                    if best is None or score < best[0]:
                        best = (score, x, ys, yv, side)
                _, x, ys, yv, side = best
                for p, yc in zip(col, ys):
                    put(p, x, yc, 270 if side > 0 else 90)
                vias.append((x, yv))
                pk.add(x - VIA / 2, yv - VIA / 2, x + VIA / 2, yv + VIA / 2)
                stubs.append(x)
                if extra_c:
                    c0 = col[-1]; y0 = ys[-1]
                    xx = x
                    for c in extra_c:
                        w = courtyard(c['fp'])[1]
                        xx += w + GAP
                        while True:
                            r = rect(c['fp'], xx, y0, 270)
                            if pk.free(*r) and pk.free(xx - VIA / 2, yv - VIA / 2, xx + VIA / 2, yv + VIA / 2):
                                break
                            xx += 0.05
                        put(c, xx, y0, 270)
                        vias.append((xx, yv))
                        pk.add(xx - VIA / 2, yv - VIA / 2, xx + VIA / 2, yv + VIA / 2)
                        beside[c['ref']] = c0['ref']
            cursor = max(stubs) - 0.45
    x_out = max(cursor, max(stubs))
    bb = pk.bbox()
    return dict(place=place, vias=vias, bbox=bb, pin=(x_in, x_out), beside=beside)

if __name__ == '__main__':
    P = json.load(open(os.path.join(HERE, 'parts.json')))
    for blk in sorted({p['blk'] for p in P if p['tag'].get('el') is not None}):
        ps = [p for p in P if p['blk'] == blk]
        name = blk
        if blk.startswith('bank'):
            import gen_sch
            name = gen_sch.BANK[int(blk[4:]) - 1][0]
        r = place_chain(name, ps)
        b = r['bbox']
        print(f'{blk:8s} {name:11s} {b[2]-b[0]:5.1f} x {b[3]-b[1]:4.1f}  (y {b[1]:.1f}..{b[3]:.1f})  area {(b[2]-b[0])*(b[3]-b[1]):5.0f}')
