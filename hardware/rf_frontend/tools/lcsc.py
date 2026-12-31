#!/usr/bin/env python3
"""Pick LCSC parts for everything JLCPCB assembles -> lcsc.json, all in stock: inductors
wire-wound; filter capacitors below 10 pF from 0.1 pF step series, tightest tolerance; C0G from
10 pF 1-2 %; decoupling, resistors, the ferrite beads basic parts first; ICs by MPN.

python3 lcsc.py      (needs the network: jlcsearch.tscircuit.com, a mirror of the JLCPCB parts list)

outputs.py puts the picked parts into the JLCPCB BOMs and bom_lc.csv. Run again before an
order: stock changes. A part that is not found stays empty and is picked by hand.
"""
import json, math, os, re, sys, time, urllib.error, urllib.parse, urllib.request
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

# ---------------- orientation: JLCPCB places its own (EasyEDA) footprint of the part ----------------
EDA_API = 'https://easyeda.com/api/products/{}/components?version=6.4.19.5'
KICAD_FP = '/usr/share/kicad/footprints'
EDA_CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.eda_cache')

def eda_pads(code, cache={}):
    """pads of the footprint JLCPCB uses for an LCSC part: (number, x, y) mm, Y up, from its origin"""
    if code in cache: return cache[code]
    # kept on disk: EasyEDA refuses (403) after a burst of requests
    path = os.path.join(EDA_CACHE, code + '.json')
    if not os.path.exists(path):
        os.makedirs(EDA_CACHE, exist_ok=True)
        req = urllib.request.Request(EDA_API.format(code), headers={'User-Agent': 'Mozilla/5.0'})
        try:
            body = urllib.request.urlopen(req, timeout=60).read()
            json.loads(body)['result']['packageDetail']
        except (urllib.error.URLError, ValueError, KeyError, TypeError) as e:
            print(f'  EasyEDA has no footprint for {code} now ({e}): rotation left as in KiCad', flush=True)
            cache[code] = None
            return None
        open(path, 'wb').write(body)
    d = json.load(open(path))['result']['packageDetail']['dataStr']
    hx, hy = float(d['head']['x']), float(d['head']['y'])
    out = []
    for sh in d['shape']:
        if sh.startswith('PAD~'):
            f = sh.split('~')
            out.append((f[8], (float(f[2]) - hx) * 0.254, -(float(f[3]) - hy) * 0.254))
    cache[code] = out
    return out

def kicad_pads(fp, custom=False):
    lib, name = fp.split(':')
    path = os.path.join(KICAD_FP, lib + '.pretty', name + '.kicad_mod')
    if not os.path.exists(path):
        path = os.path.join(outputs.PRJ, lib + '.pretty', name + '.kicad_mod')
    txt = open(path).read()
    # custom pads (the SOT-89 tab) have their anchor away from the copper's centre: left out
    return [(m.group(1), float(m.group(3)), -float(m.group(4)))
            for m in re.finditer(r'\(pad "([^"]*)" (?:smd|thru_hole) (\w+)\s*\(at ([-\d.]+) ([-\d.]+)', txt)
            if custom or m.group(2) != 'custom']

def orient(code, fp):
    """(theta, tx, ty, err): the JLCPCB footprint = the KiCad one turned by theta (CCW) and moved by t.
    Only pad numbers that occur once in both are compared."""
    E, K = eda_pads(code), kicad_pads(fp)
    if E is None: return None
    ce, ck = Counter(n for n, _, _ in E), Counter(n for n, _, _ in K)
    nums = [n for n in ce if n and ce[n] == 1 and ck.get(n) == 1]
    if len(nums) < 2: return None
    e = {n: (x, y) for n, x, y in E if n in nums}
    k = {n: (x, y) for n, x, y in K if n in nums}
    best = None
    for th in (0, 90, 180, 270):
        c, s_ = round(math.cos(math.radians(th))), round(math.sin(math.radians(th)))
        kr = {n: (c * x - s_ * y, s_ * x + c * y) for n, (x, y) in k.items()}
        tx = sum(e[n][0] - kr[n][0] for n in nums) / len(nums)
        ty = sum(e[n][1] - kr[n][1] for n in nums) / len(nums)
        err = max(math.hypot(e[n][0] - kr[n][0] - tx, e[n][1] - kr[n][1] - ty) for n in nums)
        if best is None or err < best[3] - 1e-6: best = (th, tx, ty, err)
    return best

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
BY_MPN = ('PHA-', 'PGA-', 'PE43', 'AP2112', 'PCA9555', 'TBD62083', 'AO3401')

def main():
    # lcsc.py VALUE ...: pick only these values, keep the rest of lcsc.json as it is
    only = set(sys.argv[1:])
    rows = [r for r in outputs.sch_rows() if not r['DNP'] and not outputs.JLC_SKIP.search(r['Value'] + ' ' + r['Footprint'])]
    res = []
    fps = {}
    for r in rows: fps.setdefault((r['Value'], outputs.pkg(r['Footprint']), r['Note']), r['Footprint'])
    def put(value, pkg, note, p, what, qty):
        # two-pad parts are the same turned by 180 degrees: only the others are checked
        if p and p.get('lcsc') and len(kicad_pads(fps[(value, pkg, note)], custom=True)) > 2:
            o = orient(p['lcsc'], fps[(value, pkg, note)])
            if o: p.update(rot=o[0], dx=round(o[1], 3), dy=round(o[2], 3), fit=round(o[3], 3))
        print(f'{value:>12} {pkg:<8} {what:<11} x{qty:<2} ->', f"{p['lcsc']} {p['mfr']} {p['tolerance']} LCSC {p['stock']} JLC {p['jlc_stock']} rot {p.get('rot')} d {p.get('dx')},{p.get('dy')} fit {p.get('fit')}" if p else 'NOT FOUND', flush=True)
        res.append({'value': value, 'package': pkg, 'note': note, **(p or {'lcsc': '', 'mfr': ''})})
    groups = Counter((r['Reference'].rstrip('0123456789'), r['Value'], outputs.pkg(r['Footprint']), r['Note'],
                      r['Dielectric'], r['MPN']) for r in rows)
    order = lambda kv: ('UQCLRF'.find(kv[0][0][0]), kv[0][2], outputs.unit(kv[0][1]) if kv[0][0][0] in 'CL' else 0, kv[0][1])
    for (pre, value, pkg, note, diel, mpn), qty in sorted(groups.items(), key=order):
        if only and value not in only: continue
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
    if only:
        new = {(p['value'], p['package'], p['note']) for p in res}
        res = [p for p in json.load(open(OUT))['parts'] if (p['value'], p['package'], p['note']) not in new] + res
    json.dump({'date': time.strftime('%Y-%m-%d'), 'parts': res}, open(OUT, 'w'), indent=1, ensure_ascii=False)
    print('->', OUT)

if __name__ == '__main__':
    sys.exit(main())
