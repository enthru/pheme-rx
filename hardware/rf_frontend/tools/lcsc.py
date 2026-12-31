#!/usr/bin/env python3
"""Pick LCSC parts for everything JLCPCB assembles -> lcsc.json, all in stock: inductors
wire-wound; filter capacitors below 10 pF from 0.1 pF step series, tightest tolerance; C0G from
10 pF 1-2 %; decoupling, resistors, the ferrite beads basic parts first; ICs by MPN.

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

JLC_API = 'https://jlcpcb.com/api/overseas-pcb-order/v1/shoppingCart/smtGood/selectSmtComponentList'

def jlc_stock(code, cache={}):
    """JLCPCB's own stock of a part (its assembly takes from it, not from LCSC's)"""
    if code not in cache:
        req = urllib.request.Request(JLC_API, data=json.dumps({'keyword': code, 'currentPage': 1, 'pageSize': 5}).encode(),
                                     headers={'Content-Type': 'application/json', 'User-Agent': 'rf-frontend-bom'})
        for i in range(3):
            try:
                lst = json.load(urllib.request.urlopen(req, timeout=60))['data']['componentPageInfo']['list'] or []
                cache[code] = next((x['stockCount'] for x in lst if x.get('componentCode') == code), 0) if lst and 'componentCode' in lst[0] else (lst[0]['stockCount'] if lst else 0)
                break
            except Exception:
                if i == 2: raise
                time.sleep(3)
    return cache[code]

def choose(cand, need, tol=lambda c: ''):
    """cand: ranked best first. The first one JLCPCB has enough of; if none, the first one
    LCSC has (JLCPCB pre-orders it, a few days longer)"""
    cand = [c for c in cand if c['stock'] >= need]
    if not cand: return None
    for c in cand[:12]:
        js = jlc_stock(f"C{c['lcsc']}")
        if js >= need: break
    else:
        c = cand[0]; js = jlc_stock(f"C{c['lcsc']}")
    return {'lcsc': f"C{c['lcsc']}", 'mfr': c['mfr'], 'tolerance': tol(c), 'stock': c['stock'], 'jlc_stock': js,
            'description': c['description']}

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
        t = re.search(r'±(\d+%)', d)
        tol = TOL.get(t.group(1), 9) if t else 9
        cand.append(((tol if rl.startswith('filter') else 0, s, -c['stock']), c))
    cand.sort(key=lambda x: x[0])
    return choose([c for _, c in cand], need, lambda c: (re.search(r'±(\d+%)', c['description']) or [''])[0].lstrip('±'))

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
        if s is None or c['package'] != '0402' or not re.search(r'C0G|NP0', c['description'] + m.replace('CG', 'C0G')):
            continue
        k = m.find(code)
        if k < 0: continue
        if CAP_SERIES[s][1] is None:                        # CQ0402: tolerance letter after "CQ0402"
            t = m[6] if len(m) > 6 else ''
        else:
            t = m[k + len(code)] if len(m) > k + len(code) else ''
        tol, ts = CAP_TOL.get(t, (9, ''))
        c['_tol'] = ts
        cand.append(((tol, s, -c['stock']), c))
    cand.sort(key=lambda x: x[0])
    return choose([c for _, c in cand], need, lambda c: c['_tol'])

def ecode(v, digits):
    """EIA value code: 39 -> '390', 130 -> '131', 1800 -> '182' (digits=2); 4700 -> '4701' (digits=3)"""
    e = 0
    while v >= 10 ** digits - 0.5: v /= 10; e += 1
    while v < 10 ** (digits - 1) - 1e-9: v *= 10; e -= 1
    return f'{round(v):0{digits}d}{e}'

def farad(s):
    m = re.search(r'(?<![\w.])([\d.]+)\s*(pF|nF|uF|µF)', s)
    return float(m.group(1)) * {'pF': 1e-12, 'nF': 1e-9, 'uF': 1e-6, 'µF': 1e-6}[m.group(2)] if m else None

def ohm(s):
    m = re.search(r'(?<![\w.])([\d.]+)\s*(m|k|M)?Ω', s)
    return float(m.group(1)) * {'m': 1e-3, 'k': 1e3, 'M': 1e6, None: 1}[m.group(2)] if m else None

def volts(s):
    m = re.search(r'(?<![\w.])(\d+(?:\.\d+)?)V\b', s)
    return float(m.group(1)) if m else 0

def best(queries, ok, rank, qty, spare=20):
    """the best ranked part in stock among the search results"""
    pool = {c['lcsc']: c for q in queries for c in search(q)}
    cand = sorted((c for c in pool.values() if ok(c)), key=rank)
    return choose(cand, qty * BOARDS + spare, lambda c: (re.search(r'±([\d.]+%)', c['description']) or ['', ''])[1])

def pick_c0g(value, pkg, qty):
    """C0G from 10 pF: tolerance 1-2 % first (filters), then basic parts"""
    want = outputs.unit(value)
    code = ecode(want * 1e12, 2)
    sz = {'0402': ('1555', '0402'), '0603': ('1885', '0603')}[pkg]
    qs = [f'GRM{sz[0]}C1H{code}', f'{sz[1]}CG{code}'] + [f'CC{sz[1]}{t}RNPO9BN{code}' for t in 'FGJ'] + [f'{value} {pkg} C0G']
    def ok(c):
        d = c['description']
        f = farad(d)
        return (c['package'] == pkg and f and abs(f - want) < want * 1e-3 and re.search(r'C0G|NP0', d)
                and volts(d) >= 25)
    def rank(c):
        t = re.search(r'±([\d.]+)%', c['description'])
        m = c['mfr']
        letter = m[6] if m.startswith('CC0') else (m[m.find(code) + len(code)] if code in m and len(m) > m.find(code) + len(code) else '')
        tol = float(t.group(1)) if t else {'F': 1, 'G': 2, 'J': 5, 'K': 10}.get(letter, 10)
        return (0 if tol <= 2 else 1 if tol <= 5 else 2, not c['is_basic'], -c['stock'])
    return best(qs, ok, rank, qty)

def pick_mlcc(value, pkg, diel, qty):
    """decoupling X7R (X5R if there is none), 10 V and up: basic parts first"""
    want = outputs.unit(value)
    for d0 in (diel, 'X5R'):
        p = best([f'{value} {pkg} {d0}'],
                 lambda c: (c['package'] == pkg and farad(c['description']) and abs(farad(c['description']) - want) < want * 1e-3
                            and d0 in c['description'] and volts(c['description']) >= 10),
                 lambda c: (not c['is_basic'], volts(c['description']) < 16, -c['stock']), qty)
        if p: return p

def pick_res(value, pkg, qty):
    want = outputs.unit(value.replace('k', 'e3').replace('R', '')) if value != '0R' else 0
    want = {'k': 1e3, 'M': 1e6}.get(value[-1], 1) * float(re.match(r'[\d.]+', value).group()) if value != '0R' else 0
    qs = [f'{value}Ω {pkg}'.replace('kΩ', 'kΩ'), f'{pkg}WAF{ecode(want, 3)}T5E' if want else f'{pkg}W8F0000T5E']
    return best(qs, lambda c: c['package'] == pkg and ohm(c['description']) is not None and abs(ohm(c['description']) - want) <= want * 1e-3,
                lambda c: (not c['is_basic'], '±1%' not in c['description'], -c['stock']), qty)

def pick_bead(value, pkg, qty):
    z = value.split('@')[0].rstrip('R')
    return best([f'{z}Ω@100MHz {pkg}'], lambda c: c['package'] == pkg and f'{z}Ω@100MHz' in c['description'],
                lambda c: (not c['is_basic'], -c['stock']), qty)

def pick_mpn(mpn, pkg, qty):
    base = re.split(r'[ ,(]', mpn.split()[-1] if mpn.startswith(('Mini', 'Tai', 'Molex')) else mpn)[0]
    return best([base, f'{base} {pkg}'], lambda c: c['mfr'].startswith(base), lambda c: (-c['stock'],), qty, spare=2)

# parts looked for by their MPN (or value, when it is the MPN)
BY_MPN = ('PHA-', 'PE43', 'AP2112', 'PCA9555', 'TBD62083', 'AO3401')

def main():
    rows = [r for r in outputs.sch_rows() if not r['DNP'] and not outputs.JLC_SKIP.search(r['Value'] + ' ' + r['Footprint'])]
    res = []
    def put(value, pkg, note, p, what, qty):
        print(f'{value:>12} {pkg:<8} {what:<11} x{qty:<2} ->', f"{p['lcsc']} {p['mfr']} {p['tolerance']} LCSC {p['stock']} JLC {p['jlc_stock']}" if p else 'NOT FOUND', flush=True)
        res.append({'value': value, 'package': pkg, 'note': note, **(p or {'lcsc': '', 'mfr': ''})})
    groups = Counter((r['Reference'].rstrip('0123456789'), r['Value'], outputs.pkg(r['Footprint']), r['Note'],
                      r['Dielectric'], r['MPN']) for r in rows)
    order = lambda kv: ('UQCLRF'.find(kv[0][0][0]), kv[0][2], outputs.unit(kv[0][1]) if kv[0][0][0] in 'CL' else 0, kv[0][1])
    for (pre, value, pkg, note, diel, mpn), qty in sorted(groups.items(), key=order):
        if any(value.startswith(b) for b in BY_MPN):
            p, what = pick_mpn(mpn or value, pkg, qty), 'by MPN'
        elif pre == 'C' and 'C0G' in diel and outputs.unit(value) < 10e-12:
            p, what = (pick_cap(value, qty) if pkg == '0402' else None), 'C0G <10p'
        elif pre == 'C' and 'C0G' in diel:
            p, what = pick_c0g(value, pkg, qty), 'C0G'
        elif pre == 'C':
            p, what = pick_mlcc(value, pkg, diel or 'X7R', qty), diel
        elif pre == 'L':
            rl = role({'Footprint': f'x:L_{pkg}_', 'Note': note})
            p, what = pick(value, pkg, rl, qty), rl
        elif pre == 'R':
            p, what = pick_res(value, pkg, qty), 'resistor'
        elif pre == 'FB':
            p, what = pick_bead(value, pkg, qty), 'bead'
        else:
            p, what = None, pre
        put(value, pkg, note, p, what, qty)
    json.dump({'date': time.strftime('%Y-%m-%d'), 'parts': res}, open(OUT, 'w'), indent=1, ensure_ascii=False)
    print('->', OUT)

if __name__ == '__main__':
    sys.exit(main())
