#!/usr/bin/env python3
"""RF front-end LC filter design: synthesis by optimisation against a mask,
snapping to standard values, analysis with finite component Q.

Run: python3 filters.py [name ...]   (no names = all filters)
Writes filters.json (chosen values) and plots/<name>.png next to this script.
"""
import json, math, sys, os
import numpy as np
from scipy.optimize import least_squares

R0 = 50.0
HERE = os.path.dirname(os.path.abspath(__file__))

# --------------------------------------------------------------------------
# two-port analysis (ABCD), elements:
#   ('shC',C) ('shL',L) ('seC',C) ('seL',L)
#   ('seLCp',L,C)  series arm, parallel tank      ('shLCs',L,C) shunt arm, series resonator
#   ('shLCp',L,C)  shunt arm, parallel tank       ('seLCs',L,C) series arm, series resonator
# --------------------------------------------------------------------------
def zl(w, L, QL):
    return (w * L / QL if QL else 0) + 1j * w * L

def zc(w, C, QC):
    x = -1 / (w * C)
    return (abs(x) / QC if QC else 0) + 1j * x

def abcd(elems, f, QL=None, QC=None):
    w = 2 * np.pi * f
    A = np.ones_like(w, dtype=complex); B = np.zeros_like(A); C = np.zeros_like(A); D = np.ones_like(A)
    for e in elems:
        k = e[0]
        if k == 'shC':   Y = 1 / zc(w, e[1], QC); Z = None
        elif k == 'shL': Y = 1 / zl(w, e[1], QL); Z = None
        elif k == 'seC': Z = zc(w, e[1], QC); Y = None
        elif k == 'seL': Z = zl(w, e[1], QL); Y = None
        elif k == 'seLCp': Z = 1 / (1 / zl(w, e[1], QL) + 1 / zc(w, e[2], QC)); Y = None
        elif k == 'seLCs': Z = zl(w, e[1], QL) + zc(w, e[2], QC); Y = None
        elif k == 'shLCs': Y = 1 / (zl(w, e[1], QL) + zc(w, e[2], QC)); Z = None
        elif k == 'shLCp': Y = 1 / zl(w, e[1], QL) + 1 / zc(w, e[2], QC); Z = None
        else: raise ValueError(k)
        if Z is not None:   # [[1,Z],[0,1]]
            A, B, C, D = A, A * Z + B, C, C * Z + D
        else:               # [[1,0],[Y,1]]
            A, B, C, D = A + B * Y, B, C + D * Y, D
    return A, B, C, D

def sparams(elems, f, QL=None, QC=None):
    A, B, C, D = abcd(elems, f, QL, QC)
    den = A + B / R0 + C * R0 + D
    s21 = 2 / den
    s11 = (A + B / R0 - C * R0 - D) / den
    return s21, s11

def db(x):
    return 20 * np.log10(np.maximum(np.abs(x), 1e-15))

# --------------------------------------------------------------------------
# parameter vector <-> element list
# --------------------------------------------------------------------------
def flatten(elems):
    v = []
    for e in elems: v += list(e[1:])
    return np.log(np.array(v))

def rebuild(tmpl, x):
    v = np.exp(x); out = []; i = 0
    for e in tmpl:
        n = len(e) - 1
        out.append((e[0],) + tuple(v[i:i + n])); i += n
    return out

# --------------------------------------------------------------------------
# mask: list of (f1, f2, kind, value)
#   kind 'pass': |S21| loss <= value dB and return loss >= rl
#   kind 'stop': loss >= value dB
# --------------------------------------------------------------------------
def residuals(x, tmpl, mask, rl, fixed, QL=None):
    el = rebuild(tmpl, x)
    for i, val in fixed.items():
        el[i] = val
    r = []
    for f1, f2, kind, val in mask:
        f = np.geomspace(f1, f2, 60)
        s21, s11 = sparams(el, f, QL=QL, QC=400 if QL else None)
        L = -db(s21)
        if kind == 'pass':
            r.append(np.maximum(L - val, 0) * 10)
            r.append(np.maximum(db(s11) + rl, 0))
        else:
            r.append(np.maximum(val - L, 0))
    return np.concatenate(r)

def optimise(tmpl, mask, rl=15, QL=None):
    x0 = flatten(tmpl)
    res = least_squares(residuals, x0, args=(tmpl, mask, rl, {}, QL), method='trf',
                        x_scale=1.0, max_nfev=20000)
    return rebuild(tmpl, res.x), float(np.sum(res.fun ** 2))

# --------------------------------------------------------------------------
# standard values
# --------------------------------------------------------------------------
E24 = [1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0, 3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2, 6.8, 7.5, 8.2, 9.1]
E12 = [1.0, 1.2, 1.5, 1.8, 2.2, 2.7, 3.3, 3.9, 4.7, 5.6, 6.8, 8.2]

def series_vals(base, lo, hi):
    out = []
    for d in range(-15, 0):
        for b in base:
            v = b * 10 ** d
            if lo <= v <= hi: out.append(v)
    return np.array(sorted(out))

CAPS = series_vals(E24, 0.5e-12, 100e-9)
# inductors: E12, plus the common 0603/0805 wire-wound in-betweens below 100 nH
INDS = np.array(sorted(set(list(series_vals(E12, 2e-9, 100e-6)) +
                           [v * 1e-9 for v in (3.9, 4.3, 5.1, 6.2, 7.5, 9.1, 11, 13, 16, 20, 24, 30, 36, 43, 51, 62, 75, 91)])))
# small caps below 10 pF also come in 0.1 pF steps (C0G 0603)
SMALLC = np.round(np.arange(0.5, 10.0, 0.1), 1) * 1e-12
CAPS = np.array(sorted(set(np.round(list(CAPS) + list(SMALLC), 15))))

def nearest(v, table):
    return float(table[np.argmin(np.abs(np.log(table / v)))])

def best_pair(v, table):
    """value as one cap or two in parallel; returns (list, error)"""
    one = nearest(v, table)
    best = ([one], abs(one / v - 1))
    t = table[(table < v) & (table > max(v * 0.02, 1e-12))]
    for a in t:
        if v - a < 1e-12: continue
        b = nearest(v - a, table)
        e = abs((a + b) / v - 1)
        if best[1] > 0.02 and e < best[1] * 0.5:
            best = ([float(a), b], e)
    return best

def snap(tmpl, mask, rl, QL=None):
    """inductors -> E12, re-optimise caps, caps -> E24 or 2-in-parallel."""
    el = [list(e) for e in tmpl]
    kinds = []
    for i, e in enumerate(el):
        k = e[0]
        if k in ('shL', 'seL'): kinds.append([(i, 1, 'L')])
        elif k in ('shC', 'seC'): kinds.append([(i, 1, 'C')])
        else: kinds.append([(i, 1, 'L'), (i, 2, 'C')])
    # 1) snap inductors
    for i, e in enumerate(el):
        for (ii, j, t) in kinds[i]:
            if t == 'L': el[ii][j] = nearest(el[ii][j], INDS)
    # 2) re-optimise capacitors only
    cidx = [(i, j) for g in kinds for (i, j, t) in g if t == 'C']
    def res_c(xc):
        e2 = [list(e) for e in el]
        for (i, j), v in zip(cidx, np.exp(xc)): e2[i][j] = v
        return residuals(flatten([tuple(e) for e in e2]), [tuple(e) for e in e2], mask, rl, {}, QL)
    x0 = np.log([el[i][j] for i, j in cidx])
    r = least_squares(res_c, x0, method='trf', max_nfev=20000)
    for (i, j), v in zip(cidx, np.exp(r.x)): el[i][j] = v
    # 3) snap capacitors
    parts = {}
    for (i, j) in cidx:
        lst, err = best_pair(el[i][j], CAPS)
        parts[(i, j)] = lst
        el[i][j] = sum(lst)
    return [tuple(e) for e in el], parts

# --------------------------------------------------------------------------
# prototypes
# --------------------------------------------------------------------------
def cheby_g(n, ripple_db):
    b = math.log(1 / math.tanh(ripple_db / 17.37))
    g2 = math.sinh(b / (2 * n))
    a = [math.sin((2 * k - 1) * math.pi / (2 * n)) for k in range(1, n + 1)]
    bb = [g2 ** 2 + math.sin(k * math.pi / n) ** 2 for k in range(1, n + 1)]
    g = [2 * a[0] / g2]
    for k in range(1, n):
        g.append(4 * a[k - 1] * a[k] / (bb[k - 1] * g[k - 1]))
    return g

def lpf_cauer_init(n, fc):
    """shunt C first; series arms are L||C with small C (zeros high)."""
    g = cheby_g(n, 0.1); w = 2 * math.pi * fc
    el = []
    for k, gk in enumerate(g):
        if k % 2 == 0: el.append(('shC', gk / (R0 * w)))
        else:
            L = gk * R0 / w
            el.append(('seLCp', L, 1 / ((w * (1.6 + 0.4 * k)) ** 2 * L)))
    return el

def hpf_cauer_init(n, fc):
    """series C first; shunt arms are L + C series traps (zeros low)."""
    g = cheby_g(n, 0.1); w = 2 * math.pi * fc
    el = []
    for k, gk in enumerate(g):
        if k % 2 == 0: el.append(('seC', 1 / (gk * R0 * w)))
        else:
            L = R0 / (gk * w)
            wz = w / (1.4 + 0.3 * k)
            el.append(('shLCs', L, 1 / (wz ** 2 * L)))
    return el

def bsf_init(n, f1, f2):
    """Chebyshev band-stop from LPF prototype, shunt first."""
    g = cheby_g(n, 0.1); w0 = 2 * math.pi * math.sqrt(f1 * f2); bw = 2 * math.pi * (f2 - f1)
    el = []
    for k, gk in enumerate(g):
        if k % 2 == 0:   # shunt C -> shunt series LC
            L = R0 / (gk * bw); C = 1 / (w0 ** 2 * L)
            el.append(('shLCs', L, C))
        else:            # series L -> series parallel LC
            L = gk * R0 * bw / w0 ** 2; C = 1 / (w0 ** 2 * L)
            el.append(('seLCp', L, C))
    return el

def bpf_topc_init(n, f1, f2, Lres):
    """top-C coupled shunt resonators: seC, shLCp, seC, shLCp, ..., seC."""
    g = cheby_g(n, 0.1)
    f0 = math.sqrt(f1 * f2); w0 = 2 * math.pi * f0; fbw = (f2 - f1) / f0
    Cr = 1 / (w0 ** 2 * Lres)
    ck = [Cr * fbw / math.sqrt(g[k] * g[k + 1]) for k in range(n - 1)]
    Qe = g[0] / fbw
    Rp = Qe * w0 * Lres
    cin = 1 / (w0 * math.sqrt(Rp * R0))
    el = [('seC', cin)]
    for k in range(n):
        c = Cr - (ck[k - 1] if k > 0 else cin) - (ck[k] if k < n - 1 else cin)
        el.append(('shLCp', Lres, max(c, Cr * 0.2)))
        el.append(('seC', ck[k] if k < n - 1 else cin))
    return el

# --------------------------------------------------------------------------
# filter specs
# --------------------------------------------------------------------------
M = 1e6
FILTERS = {
    # HF anti-alias: flat to 30 MHz, deep from 40 MHz (6 m, FM, VHF)
    'lpf30': dict(init=lambda: lpf_cauer_init(9, 31 * M), QL=50, rl=16,
                  mask=[(0.1 * M, 30 * M, 'pass', 1.0), (40 * M, 46 * M, 'stop', 50),
                        (46 * M, 400 * M, 'stop', 65)]),
    # MW broadcast cut: pass 160 m and up, stop below 1.5 MHz
    'hpf_bcb': dict(init=lambda: hpf_cauer_init(7, 1.7 * M), QL=35, rl=15,
                    mask=[(1.8 * M, 40 * M, 'pass', 1.2), (0.1 * M, 1.5 * M, 'stop', 35)]),
    # VHF entry: removes HF (zone 1) before the LNA, passes 6 m
    'hpf_vhf': dict(init=lambda: hpf_cauer_init(7, 46 * M), QL=50, rl=15,
                    mask=[(48 * M, 400 * M, 'pass', 1.0), (0.5 * M, 32 * M, 'stop', 60)]),
    # FM broadcast notch: pass 4 m and air band
    'bsf_fm': dict(init=lambda: bsf_init(7, 84 * M, 112 * M), QL=70, rl=14,
                   mask=[(48 * M, 72 * M, 'pass', 1.0), (118 * M, 175 * M, 'pass', 1.0),
                         (87.5 * M, 108 * M, 'stop', 35)]),
    # VHF band-pass filters sit after hpf_vhf (>= 60 dB below 32 MHz), so the HF side is relaxed
    'bpf_6m': dict(init=lambda: bpf_topc_init(4, 49 * M, 55 * M, 47e-9), QL=70, rl=14,
                   mask=[(50 * M, 54 * M, 'pass', 2.5), (5 * M, 40 * M, 'stop', 35),
                         (68 * M, 75 * M, 'stop', 35), (108 * M, 175 * M, 'stop', 45)]),
    'bpf_4m': dict(init=lambda: bpf_topc_init(4, 66 * M, 74 * M, 39e-9), QL=70, rl=14,
                   mask=[(68 * M, 72 * M, 'pass', 2.5), (5 * M, 54 * M, 'stop', 35),
                         (108 * M, 175 * M, 'stop', 40)]),
    'bpf_air': dict(init=lambda: bpf_topc_init(5, 116 * M, 140 * M, 27e-9), QL=70, rl=14,
                    mask=[(118 * M, 138 * M, 'pass', 4.0), (10 * M, 75 * M, 'stop', 50),
                          (60 * M, 108 * M, 'stop', 30), (157 * M, 250 * M, 'stop', 30)]),
    # VOR/ILS: FM ends at 108 right below, air band 128-138 lands on the same IF (sum 245.76)
    'bpf_vor': dict(init=lambda: bpf_topc_init(5, 107 * M, 119 * M, 33e-9), QL=70, rl=14,
                    mask=[(108 * M, 118 * M, 'pass', 6.0), (10 * M, 60 * M, 'stop', 50),
                          (60 * M, 100 * M, 'stop', 30), (128 * M, 250 * M, 'stop', 30)]),
    # marine: zone 6; air 125-131 and 2 m land on the same IF
    'bpf_marine': dict(init=lambda: bpf_topc_init(4, 154 * M, 164 * M, 22e-9), QL=70, rl=14,
                       mask=[(156 * M, 162 * M, 'pass', 6.0), (10 * M, 110 * M, 'stop', 45),
                             (110 * M, 146 * M, 'stop', 35), (186 * M, 300 * M, 'stop', 30)]),
    # UHF SATCOM downlinks: zone 8/9 boundary 245.76 MHz inside, 251.5-270 clean.
    # Reject DAB/TV band III (zone 7, 184-215 MHz) and 283+ MHz (zone 10)
    'bpf_sat': dict(init=lambda: bpf_topc_init(5, 240 * M, 273 * M, 15e-9), QL=70, rl=14,
                    mask=[(243 * M, 270 * M, 'pass', 5.0), (10 * M, 175 * M, 'stop', 45),
                          (175 * M, 215 * M, 'stop', 35), (285 * M, 400 * M, 'stop', 28)]),
    'bpf_fm': dict(init=lambda: bpf_topc_init(4, 86 * M, 110 * M, 39e-9), QL=70, rl=14,
                   mask=[(87.5 * M, 108 * M, 'pass', 1.5), (5 * M, 47 * M, 'stop', 45),
                         (138 * M, 250 * M, 'stop', 35)]),
}

def fmt(v, unit):
    for s, m in (('', 1), ('m', 1e-3), ('u', 1e-6), ('n', 1e-9), ('p', 1e-12)):
        if v >= m * 0.999: return f"{v / m:.3g}{s}{unit}"
    return f"{v:.3g}{unit}"

def report(name, el, parts, spec):
    f = np.geomspace(0.1 * M, 500 * M, 3000)
    s21, s11 = sparams(el, f, QL=spec['QL'], QC=400)
    s21i, _ = sparams(el, f)
    lines = []
    for f1, f2, kind, val in spec['mask']:
        ff = np.geomspace(f1, f2, 200)
        a, r = sparams(el, ff, QL=spec['QL'], QC=400)
        L = -db(a)
        if kind == 'pass':
            lines.append(f"  pass {f1/M:g}-{f2/M:g} MHz: loss {L.min():.2f}..{L.max():.2f} dB, RL >= {-db(r).min():.1f} dB (spec {val} dB)")
        else:
            lines.append(f"  stop {f1/M:g}-{f2/M:g} MHz: >= {L.min():.1f} dB (spec {val})")
    return lines, (f, db(s21), db(s11))

def plot(name, curves, spec):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f, s21, s11 = curves
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.semilogx(f / M, s21, label='S21 (Q real)')
    ax.semilogx(f / M, s11, label='S11', alpha=0.6)
    for f1, f2, kind, val in spec['mask']:
        y = -val
        ax.plot([f1 / M, f2 / M], [y, y], 'r-' if kind == 'stop' else 'g-', lw=2)
    ax.set_ylim(-100, 2); ax.grid(True, which='both', alpha=0.3)
    ax.set_xlabel('MHz'); ax.set_ylabel('dB'); ax.set_title(name); ax.legend()
    os.makedirs(os.path.join(HERE, 'plots'), exist_ok=True)
    fig.savefig(os.path.join(HERE, 'plots', name + '.png'), dpi=90, bbox_inches='tight')
    plt.close(fig)

def load(name, subs=()):
    """element list from values/<name>.json; subs: (old, new) capacitor (F) or inductor (H) values swapped"""
    el = []
    sw = lambda v: next((n for o, n in subs if abs(v - o) < o * 1e-6), v)
    for d in json.load(open(os.path.join(HERE, 'values', name + '.json'))):
        C = sum(sw(c) for c in d.get('C', []))
        L = sw(d['L']) if 'L' in d else None
        el.append((d['type'], L) if 'C' not in d else (d['type'], C) if 'L' not in d else (d['type'], L, C))
    return el

def check(name, subs, label):
    """the stored filter against its mask, as built and with parts swapped"""
    spec = FILTERS[name]
    print(f"== {name}")
    for title, sb in (('as designed', ()), ('swapped ' + label, subs)):
        print(' ', title)
        for l in report(name, load(name, sb), None, spec)[0]: print(' ', l)

def main():
    if sys.argv[1:2] == ['--check']:
        # filters.py --check name 8.3p=8.2p 16n=15n ...
        val = lambda t: float(t[:-1]) * (1e-9 if t.endswith('n') else 1e-12)
        subs = [tuple(val(x) for x in a.split('=')) for a in sys.argv[3:]]
        return check(sys.argv[2], subs, ', '.join(sys.argv[3:]))
    names = sys.argv[1:] or list(FILTERS)
    os.makedirs(os.path.join(HERE, 'values'), exist_ok=True)
    for name in names:
        spec = FILTERS[name]
        el, cost = optimise(spec['init'](), spec['mask'], spec['rl'])
        el, cost = optimise(el, spec['mask'], spec['rl'], spec['QL'])
        el2, parts = snap(el, spec['mask'], spec['rl'], spec['QL'])
        lines, curves = report(name, el2, parts, spec)
        print(f"== {name} (opt cost {cost:.3g})")
        rec = []
        for i, e in enumerate(el2):
            d = {'type': e[0]}
            if e[0] in ('shL', 'seL'): d['L'] = e[1]
            elif e[0] in ('shC', 'seC'): d['C'] = parts[(i, 1)]
            else: d['L'] = e[1]; d['C'] = parts[(i, 2)]
            rec.append(d)
            cs = d.get('C'); ls = d.get('L')
            print(f"  {e[0]:6s}", (fmt(ls, 'H') if ls else ''), ('+'.join(fmt(c, 'F') for c in cs) if cs else ''))
        for l in lines: print(l)
        json.dump(rec, open(os.path.join(HERE, 'values', name + '.json'), 'w'), indent=1)
        plot(name, curves, spec)

if __name__ == '__main__':
    main()
