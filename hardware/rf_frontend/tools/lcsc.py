#!/usr/bin/env python3
"""Pick LCSC parts for the inductors (wire-wound, in stock) -> lcsc.json.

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

def main():
    rows = [r for r in outputs.sch_rows() if r['Reference'][0] == 'L' and not r['DNP']]
    groups = Counter((r['Value'], outputs.pkg(r['Footprint']), r['Note']) for r in rows)
    res = []
    for (value, pkg, note), qty in sorted(groups.items(), key=lambda kv: (kv[0][1], outputs.unit(kv[0][0]))):
        rl = role({'Footprint': f'x:L_{pkg}_', 'Note': note})
        p = pick(value, pkg, rl, qty)
        print(f'{value:>7} {pkg} {rl:<11} x{qty:<2} ->', f"{p['lcsc']} {p['mfr']} {p['tolerance']} stock {p['stock']}" if p else 'NOT FOUND')
        res.append({'value': value, 'package': pkg, 'note': note, **(p or {'lcsc': '', 'mfr': ''})})
    json.dump({'date': time.strftime('%Y-%m-%d'), 'parts': res}, open(OUT, 'w'), indent=1, ensure_ascii=False)
    print('->', OUT)

if __name__ == '__main__':
    sys.exit(main())
