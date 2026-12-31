#!/usr/bin/env python3
"""Pick LCSC parts -> lcsc.json: the inductors (wire-wound), the filter capacitors below
10 pF (C0G 0402, 0.1 pF steps, tightest tolerance) and the parts with an MPN (amplifiers);
all in stock.

python3 lcsc.py      (needs the network: jlcsearch.tscircuit.com, a mirror of the JLCPCB parts list)

outputs.py puts the picked parts into the JLCPCB BOMs and bom_lc.csv. Run again before an
order: stock changes. A part that is not found stays empty and is picked by hand.
"""
import json, os, re, sys, time, urllib.parse, urllib.request
from collections import Counter
import outputs

API = 'https://jlcsearch.tscircuit.com/components/list.json'
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'lcsc.json')
BOARDS = 5                    # a JLCPCB assembly order: stock for this many boards plus spares

# wire-wound series by role, most wanted first. Filters: tight tolerance first, then this
# order; chokes: this order only.
SERIES = {
    'filter0805': ['LQW2BAN', 'LQW2BAS', '0805HP', '0805CS', 'SDWL2012', 'AHW2012C', 'FHW0805UC'],
    'filter1210': ['NLV32T', 'LQH32NH', 'LQH32MN', 'FHW1210'],
    'choke0805':  ['LQW2BAS', 'SDWL2012', 'AHW2012C'],
    'choke1210':  ['LQH32CN', 'NLV32T', 'LQH32MN'],
}
TOL = {'1%': 0, '2%': 1, '3%': 2, '5%': 3, '10%': 4, '20%': 5}

def role(r):
    pkg = outputs.pkg(r['Footprint'])
    kind = 'choke' if 'choke' in r['Note'] else 'filter'
    return f'{kind}{pkg}'

def henry(s):
    m = re.search(r'(?<![\w.])([\d.]+)\s*(nH|uH|µH)', s)
    if not m: return None
    return float(m.group(1)) * (1e-9 if m.group(2) == 'nH' else 1e-6)

def search(q, cache={}):
    if q not in cache:
        url = API + '?' + urllib.parse.urlencode({'search': q, 'limit': 500})
        req = urllib.request.Request(url, headers={'User-Agent': 'rf-frontend-bom'})
        for i in range(3):
            try:
                cache[q] = json.load(urllib.request.urlopen(req, timeout=60))['components']
                break
            except Exception as e:
                if i == 2: raise
                time.sleep(3)
    return cache[q]

def pick(value, pkg, rl, qty):
    want = outputs.unit(value)
    series = SERIES.get(rl, [])
    pool = {}
    for q in series + [f'{value} {pkg}']:
        for c in search(q):
            pool[c['lcsc']] = c
    need = qty * BOARDS + 10
    cand = []
    for c in pool.values():
        d = c['description']
        s = next((i for i, p in enumerate(series) if c['mfr'].startswith(p)), None)
        h = henry(d)
        if s is None or c['package'] != pkg or h is None or abs(h - want) > want * 1e-3: continue
        if c['stock'] < need: continue
        t = re.search(r'±(\d+%)', d)
        tol = TOL.get(t.group(1), 9) if t else 9
        key = (tol if rl.startswith('filter') else 0, s, -c['stock'])
        cand.append((key, c, t.group(1) if t else ''))
    if not cand: return None
    cand.sort(key=lambda x: x[0])
    _, c, tol = cand[0]
    return {'lcsc': f"C{c['lcsc']}", 'mfr': c['mfr'], 'tolerance': tol, 'stock': c['stock'],
            'description': c['description']}

# C0G 0402 series with 0.1 pF steps, high Q first: (prefix, position of the tolerance letter
# after the value code or None, tolerance by letter)
CAP_SERIES = [('GJM1555C1H', 0), ('GRM1555C1H', 0), ('GCM1555C1H', 0), ('CQ0402BRNPO9BN', None), ('0402CG', 0)]
CAP_TOL = {'W': (0, '±0.05pF'), 'B': (1, '±0.1pF'), 'C': (2, '±0.25pF'), 'D': (3, '±0.5pF')}

def pick_cap(value, qty):
    v = outputs.unit(value) * 1e12
    code = f'{v:.1f}'.replace('.', 'R')                    # 6.4 pF -> 6R4
    pool = {}
    for pre, _ in CAP_SERIES:
        for c in search(pre + code):
            pool[c['lcsc']] = c
    need = qty * BOARDS + 20
    cand = []
    for c in pool.values():
        m = c['mfr']
        s = next((i for i, (p, _) in enumerate(CAP_SERIES) if m.startswith(p)), None)
        if s is None or c['package'] != '0402' or c['stock'] < need or not re.search(r'C0G|NP0', c['description'] + m.replace('CG', 'C0G')):
            continue
        k = m.find(code)
        if k < 0: continue
        if CAP_SERIES[s][1] is None:                        # CQ0402: tolerance letter after "CQ0402"
            t = m[6] if len(m) > 6 else ''
        else:
            t = m[k + len(code)] if len(m) > k + len(code) else ''
        tol, ts = CAP_TOL.get(t, (9, ''))
        cand.append(((tol, s, -c['stock']), c, ts))
    if not cand: return None
    cand.sort(key=lambda x: x[0])
    _, c, ts = cand[0]
    return {'lcsc': f"C{c['lcsc']}", 'mfr': c['mfr'], 'tolerance': ts, 'stock': c['stock'], 'description': c['description']}

def pick_mpn(mpn, pkg, qty):
    name = mpn.split()[-1]
    pool = {c['lcsc']: c for q in (name, f'{name} {pkg}') for c in search(q)}
    cand = [c for c in pool.values() if c['mfr'].split('(')[0] == name and c['stock'] >= qty * BOARDS + 2]
    if not cand: return None
    c = max(cand, key=lambda c: c['stock'])
    return {'lcsc': f"C{c['lcsc']}", 'mfr': c['mfr'], 'tolerance': '', 'stock': c['stock'], 'description': c['description']}

# parts with an MPN that are looked for by it (the rest of them: JLCPCB matches them itself)
BY_MPN = ('PHA-',)

def main():
    rows = [r for r in outputs.sch_rows() if not r['DNP']]
    res = []
    def put(value, pkg, note, p, what, qty):
        print(f'{value:>9} {pkg:<8} {what:<11} x{qty:<2} ->', f"{p['lcsc']} {p['mfr']} {p['tolerance']} stock {p['stock']}" if p else 'NOT FOUND')
        res.append({'value': value, 'package': pkg, 'note': note, **(p or {'lcsc': '', 'mfr': ''})})
    # amplifiers
    mp = Counter((r['Value'], outputs.pkg(r['Footprint']), r['Note'], r['MPN'] or r['Value']) for r in rows
                 if any(r['Value'].startswith(b) for b in BY_MPN))
    for (value, pkg, note, mpn), qty in sorted(mp.items()):
        put(value, pkg, note, pick_mpn(mpn, pkg, qty), 'by MPN', qty)
    # filter capacitors below 10 pF
    caps = Counter((r['Value'], outputs.pkg(r['Footprint']), r['Note']) for r in rows
                   if r['Reference'][0] == 'C' and 'C0G' in r['Dielectric'] and outputs.unit(r['Value']) < 10e-12)
    for (value, pkg, note), qty in sorted(caps.items(), key=lambda kv: outputs.unit(kv[0][0])):
        put(value, pkg, note, pick_cap(value, qty) if pkg == '0402' else None, 'C0G', qty)
    # inductors
    groups = Counter((r['Value'], outputs.pkg(r['Footprint']), r['Note']) for r in rows if r['Reference'][0] == 'L')
    for (value, pkg, note), qty in sorted(groups.items(), key=lambda kv: (kv[0][1], outputs.unit(kv[0][0]))):
        rl = role({'Footprint': f'x:L_{pkg}_', 'Note': note})
        put(value, pkg, note, pick(value, pkg, rl, qty), rl, qty)
    json.dump({'date': time.strftime('%Y-%m-%d'), 'parts': res}, open(OUT, 'w'), indent=1, ensure_ascii=False)
    print('->', OUT)

if __name__ == '__main__':
    sys.exit(main())
