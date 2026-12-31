#!/usr/bin/env python3
"""Manufacturing and documentation outputs of the routed board.

python3 outputs.py  ->  ../fab/ (gerbers zip, drill, BOM, positions, assembly PDF), ../img/ (renders)
"""
import csv, json, math, os, re, shutil, subprocess, tempfile, zipfile
from pcblib import PRJ

PCB = os.path.join(PRJ, 'rf_frontend.kicad_pcb')
SCH = os.path.join(PRJ, 'rf_frontend.kicad_sch')
FAB = os.path.join(PRJ, 'fab')
IMG = os.path.join(PRJ, 'img')

def run(*a):
    r = subprocess.run(['kicad-cli'] + list(a), capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stdout + r.stderr)

# hand-soldered on a JLCPCB assembled board: relays, the SAW filter
# (bought separately), the edge SMA, through-hole parts
JLC_SKIP = re.compile(r'G6K-2F|TA2675|SMA|PinHeader|MountingHole')

def refkey(r):
    m = re.match(r'([A-Z]+)(\d+)', r)
    return (m.group(1), int(m.group(2))) if m else (r, 0)

def pkg(fp):
    name = fp.split(':')[1]
    m = re.search(r'_(0402|0603|0805|1206|1210)_', name)
    return m.group(1) if m else name

def group(rows, key):
    g = {}
    for r in rows:
        g.setdefault(key(r), []).append(r)
    return [sorted(v, key=lambda r: refkey(r['Reference'])) for _, v in sorted(g.items(), key=lambda kv: refkey(kv[1][0]['Reference']))]

def write(path, head, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f, quoting=csv.QUOTE_MINIMAL)
        w.writerow(head)
        w.writerows(rows)

def sch_rows():
    """one row per part from the schematic, DNP as a column"""
    with tempfile.TemporaryDirectory() as td:
        raw = os.path.join(td, 'raw.csv')
        run('sch', 'export', 'bom', '-o', raw, '--fields', 'Reference,Value,Footprint,${DNP},MPN,Dielectric,Note,Alt',
            '--group-by', '', SCH)
        rows = list(csv.DictReader(open(raw)))
    for r in rows:
        r['DNP'] = 'DNP' if r.get('DNP') or '(DNP)' in r['Value'] else ''
        r['Value'] = r['Value'].replace(' (DNP)', '')
    return rows

# LCSC parts picked by lcsc.py: (value, package, note) -> part
def lcsc_parts():
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'lcsc.json')
    if not os.path.exists(p): return {}
    return {(x['value'], x['package'], x['note']): x for x in json.load(open(p))['parts'] if x['lcsc']}

def lcsc_of(r, parts):
    return parts.get((r['Value'], pkg(r['Footprint']), r['Note']), {'lcsc': '', 'mfr': ''})

def comment(r, parts):
    # ICs and transistors: the part number itself, so JLCPCB does not ask to confirm a mismatch
    mfr = lcsc_of(r, parts)['mfr']
    return mfr if mfr and r['Reference'][0] in 'UQ' else r['Value']

def desc(r, parts):
    # with a picked part the note's "e.g. ..." example is dropped
    mfr = lcsc_of(r, parts)['mfr']
    note = re.sub(r'\s*\(e\.g\. [^)]*\)', '', r['Note']) if mfr else r['Note']
    return ' '.join(x for x in (r['MPN'] or mfr, r['Dielectric'], note) if x)

def boms():
    """bom_full.csv: everything; bom_lc.csv: capacitors and inductors to buy;
    jlcpcb/: BOM + CPL for JLCPCB assembly without the hand-soldered parts, and their list"""
    rows = sch_rows()
    parts = lcsc_parts()
    old = os.path.join(FAB, 'bom.csv')
    if os.path.exists(old): os.remove(old)
    refs = lambda g: ' '.join(r['Reference'] for r in g)
    # full
    full = group(rows, lambda r: (r['Value'], r['Footprint'], r['DNP'], r['Dielectric'], r['Note']))
    write(os.path.join(FAB, 'bom_full.csv'), ['Refs', 'Qty', 'Value', 'Footprint', 'DNP', 'MPN', 'Dielectric', 'Note', 'Alt'],
          [[refs(g), len(g), g[0]['Value'], g[0]['Footprint'], g[0]['DNP'], g[0]['MPN'], g[0]['Dielectric'], g[0]['Note'], g[0]['Alt']] for g in full])
    # capacitors and inductors, fitted only
    lc = [r for r in rows if r['Reference'][0] in 'CL' and not r['DNP']]
    lcg = group(lc, lambda r: (r['Reference'][0], pkg(r['Footprint']), r['Dielectric'], r['Note'], r['Value']))
    lcg.sort(key=lambda g: (g[0]['Reference'][0], pkg(g[0]['Footprint']), g[0]['Dielectric'], g[0]['Note'], unit(g[0]['Value'])))
    write(os.path.join(FAB, 'bom_lc.csv'), ['Type', 'Value', 'Package', 'Qty', 'Dielectric', 'Note', 'Part', 'LCSC', 'Refs'],
          [['capacitor' if g[0]['Reference'][0] == 'C' else 'inductor', g[0]['Value'], pkg(g[0]['Footprint']), len(g),
            g[0]['Dielectric'], g[0]['Note'] or lc_hint(g[0]), lcsc_of(g[0], parts)['mfr'], lcsc_of(g[0], parts)['lcsc'],
            refs(g)] for g in lcg])
    # JLCPCB: both sides; top side only (one-sided assembly, the bottom by hand)
    with tempfile.TemporaryDirectory() as td:
        pos = os.path.join(td, 'pos.csv')
        run('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '--exclude-dnp', '-o', pos, PCB)
        prow = {p['Ref']: p for p in csv.DictReader(open(pos))}
    fit = [r for r in rows if not r['DNP']]
    mouser_bom(rows, parts)
    jlc_set('jlcpcb', fit, prow, False, parts)
    jlc_set('jlcpcb_top', fit, prow, True, parts)

def jlc_set(name, fit, prow, top_only, parts):
    jd = os.path.join(FAB, name)
    os.makedirs(jd, exist_ok=True)
    side = lambda r: prow[r['Reference']]['Side'] if r['Reference'] in prow else ''
    ok = lambda r: (not JLC_SKIP.search(r['Value'] + ' ' + r['Footprint']) and r['Reference'] in prow
                    and (not top_only or side(r) == 'top'))
    jlc = [r for r in fit if ok(r)]
    hand = [r for r in fit if not ok(r)]
    refs = lambda g: ' '.join(r['Reference'] for r in g)
    jg = group(jlc, lambda r: (r['Value'], r['Footprint'], r['Dielectric'], r['Note']))
    write(os.path.join(jd, 'bom_jlcpcb.csv'), ['Comment', 'Designator', 'Footprint', 'LCSC Part #', 'Description'],
          [[comment(g[0], parts), ','.join(r['Reference'] for r in g), pkg(g[0]['Footprint']), lcsc_of(g[0], parts)['lcsc'],
            desc(g[0], parts)] for g in jg])
    hg = group(hand, lambda r: (side(r), r['Value'], r['Footprint'], r['Dielectric']))
    hg.sort(key=lambda g: ({'top': 0, 'bottom': 1}.get(side(g[0]), 2), refkey(g[0]['Reference'])))
    write(os.path.join(jd, 'hand_solder.csv'), ['Side', 'Refs', 'Qty', 'Value', 'Footprint', 'MPN', 'Dielectric', 'Note'],
          [[side(g[0]) or 'through-hole', refs(g), len(g), g[0]['Value'], g[0]['Footprint'], g[0]['MPN'],
            g[0]['Dielectric'], g[0]['Note']] for g in hg])
    # the Gerbers' coordinates (KiCad's, Y up), so JLCPCB lays the parts over the copper as is
    write(os.path.join(jd, 'cpl_jlcpcb.csv'), ['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'],
          [cpl_row(prow[r['Reference']], lcsc_of(r, parts)) for r in sorted(jlc, key=lambda r: refkey(r['Reference']))])

def cpl_row(p, part):
    """JLCPCB places its own footprint of the part (lcsc.py: turned by rot against KiCad's, origin
    moved by dx, dy): the rotation and the centre such that its pads land on ours. Top side only;
    bottom parts keep KiCad's numbers (check them in JLCPCB's preview)."""
    x, y, r = float(p['PosX']), float(p['PosY']), float(p['Rot'])
    if p['Side'] == 'top' and 'rot' in part:
        r = (r - part['rot']) % 360
        a = math.radians(r)
        x -= math.cos(a) * part['dx'] - math.sin(a) * part['dy']
        y -= math.sin(a) * part['dx'] + math.cos(a) * part['dy']
    return [p['Ref'], f'{x:.4f}mm', f'{y:.4f}mm', 'Top' if p['Side'] == 'top' else 'Bottom', f'{r:.0f}']

# ---------------- Mouser: the whole board, part numbers Mouser carries ----------------
MOUSER_BOARDS = 1             # boards to buy for; passives are rounded up to tens
# bought elsewhere (or with the JLCPCB order): relays, connectors, the SAW (Mouser has none),
# PHA-1+, PGA-103+ (on hand) and the expanders
MOUSER_SKIP = re.compile(r'G6K-2F|SMA|PinHeader|TA2675|PHA-1\+|PGA-103|PCA9555')
MOUSER_QTY = {'PE4312C-Z': 5}  # at least this many
# parts not picked for JLCPCB (hand-soldered): value -> (manufacturer, part number)
MOUSER_HAND = {
    'G6K-2F-Y DC4.5': ('Omron', 'G6K-2F-Y DC4.5'),
    'SMA ANT': ('Molex', '73251-1153'), 'SMA OUT (ADC)': ('Molex', '73251-1153'),
    'PWR/I2C': ('Samtec', 'TSW-106-07-G-S'), 'EXT OUT': ('Samtec', 'TSW-105-07-G-S'),
    'EXT IO': ('Samtec', 'TSW-208-07-G-D'),
    'TA2675A': ('Tai-Saw', 'TA2675A'),
}
# LCSC picks of makers Mouser does not carry -> an equivalent it does
# (and the ones Mouser has no stock of, as its BOM Tool reported)
MOUSER_SWAP = {
    '0805CS-240XGRC': 'LQW2BAS24NG00L', '0805CS-151XGLC': 'LQW2BASR15G00L',
    'C0603C391F5GACTU': 'CC0603JRNPO9BN391',
    'GZ2012D601TF': 'BLM21PG601SN1D', 'AO3401A': 'SI2367DS-T1-BE3',
    'CS3216X7R226K160NRI': 'GRM31CZ71C226ME15L', 'CQ0402BRNPO9BN3R2': 'GJM1555C1H3R2WB01D',
    'FHW0805UC051JGT': 'LQW2BAN51NG00L',
    'CL10B105KA8NNNC': 'C0603C105K3RACTU', 'GJM1555C1H2R2WB01D': 'GJM1555C1H2R2BB01D',
    'LQW2BAN18NG00L': 'LQW2BAS18NG00L', 'NLV32T-4R7J-PF': 'NLV32T-4R7J-EF',
    'GCM1885C2A751FA16J': 'GRM1885C1H751GA01D', 'GRM1885C1H272FA01D': 'CC0603JRNPO9BN272',
    'CC0402FRNPO9BN130': 'GRM1555C1H130GA01D', 'CC0402FRNPO9BN330': 'GRM1555C1H330GA01D',
    'CC0402FRNPO9BN101': 'GRM1555C1H101GA01D', 'CC0402FRNPO9BN120': 'C0402C120G5GAC7867',
    'CC0402GRNPO9BN620': 'GRM1555C1H620GA01D', 'CC0402FRNPO9BN470': 'GRM1555C1H470GA01D',
    'CC0402JRNPO9BN131': 'GCG1555G1H131GA01D', 'CC0603FRNPO9BN680': '06035U680GAT2A',
    'CC0603FRNPO9BN182': 'CC0603JRNPO9BN182', 'CC0603GRNPO9BN910': 'GRM1885C1H910GA01D',
    'CC0603GRNPO9BN161': 'GRT1555C1H161FA02D', '0402CG120F500NT': 'C0402C120G5GAC7867',
    'LQW2BASR33J00L': 'LQW2BASR33G00L', '0805W8F0000T5E': 'RC0805JR-070RL',
    'TBD62083AFWG(Z,EHZ': 'TBD62083AFWG,EL', 'PCA9555PW,118': 'PCA9555PW,118',
}
MAKERS = [('06035', 'KYOCERA AVX'), ('C0402C', 'KEMET'), ('GCG', 'Murata'), ('SI23', 'Vishay'), ('GJM', 'Murata'), ('GRM', 'Murata'), ('GCM', 'Murata'), ('GRT', 'Murata'), ('LQ', 'Murata'), ('BLM', 'Murata'),
          ('CC0', 'Yageo'), ('RC0', 'Yageo'), ('C0603C', 'KEMET'), ('CL', 'Samsung'), ('NLV', 'TDK'),
          ('0805', 'Coilcraft'), ('PE43', 'pSemi'), ('TBD', 'Toshiba'), ('AP2112', 'Diodes Inc.'), ('DMG', 'Diodes Inc.'), ('SI2301', 'Vishay'),
          ('PCA', 'NXP'), ('PHA', 'Mini-Circuits')]

def mouser_mpn(m):
    m = MOUSER_SWAP.get(m, m)
    r = re.match(r'(0402|0603)CG(\d\d\d)([FGJ])500NT$', m)                 # Fenghua C0G -> Yageo
    if r: m = f'CC{r.group(1)}{r.group(3)}RNPO9BN{r.group(2)}'
    r = re.match(r'(0603)WAF(\d\d\d)(\d)T5E$', m)                         # UNI-ROYAL 1 % -> Yageo
    if r:
        v = int(r.group(2)) * 10 ** int(r.group(3))
        txt = f'{v // 1000}K{v % 1000 // 100 or ""}' if v >= 1000 else f'{v}R'
        txt = re.sub(r'K$', 'K', txt)
        m = f'RC{r.group(1)}FR-07{txt}L'.replace('K0L', 'KL')
    return m

def maker(m):
    return next((n for p, n in MAKERS if m.startswith(p)), '')

def mouser_bom(rows, parts):
    fit = [r for r in rows if not r['DNP'] and not r['Footprint'].startswith('MountingHole')
           and not MOUSER_SKIP.search(r['Value'] + ' ' + r['Footprint'])]
    g = {}
    for r in fit:
        lc = lcsc_of(r, parts)['mfr']
        mk, mpn = MOUSER_HAND.get(r['Value'], (None, None))
        if not mpn:
            mpn = mouser_mpn(lc) if lc else (r['MPN'] or r['Value'])
            mk = maker(mpn)
        g.setdefault(mpn, {'maker': mk, 'refs': [], 'row': r})['refs'].append(r['Reference'])
    out = []
    for mpn, x in g.items():
        r, n = x['row'], len(x['refs']) * MOUSER_BOARDS
        passive = r['Reference'].rstrip('0123456789') in ('C', 'R', 'L', 'FB')
        qty = max(-(-n // 10) * 10 if passive else n, MOUSER_QTY.get(mpn, 0))
        refs = sorted(x['refs'], key=refkey)
        out.append([mpn, x['maker'], qty, n, r['Value'], pkg(r['Footprint']),
                    ' '.join(v for v in (r['Dielectric'], re.sub(r'\s*\(e\.g\. [^)]*\)', '', r['Note'])) if v), ' '.join(refs)])
    out.sort(key=lambda o: ('URLCFKJ'.find(refkey(o[7].split()[0])[0][0]) if refkey(o[7].split()[0])[0][0] in 'URLCFKJ' else 9,
                            refkey(o[7].split()[0])))
    write(os.path.join(FAB, 'bom_mouser.csv'),
          ['Mfr. Part Number', 'Manufacturer', 'Quantity', 'Needed', 'Value', 'Package', 'Description', 'Refs'], out)

def lc_hint(r):
    # filter capacitors below 10 pF come in 0.1 pF steps (e.g. Murata GJM15, Johanson 0402): tight tolerance
    if r['Reference'][0] == 'C' and 'C0G' in r['Dielectric'] and unit(r['Value']) < 10e-12:
        return '0.1 pF step series, tolerance +-0.05 pF (e.g. Murata GJM15)'
    return ''

def unit(v):
    m = re.match(r'([\d.]+)\s*([pnuµm]?)', v)
    if not m: return 0
    return float(m.group(1)) * {'p': 1e-12, 'n': 1e-9, 'u': 1e-6, 'µ': 1e-6, 'm': 1e-3, '': 1}[m.group(2)]

def main():
    os.makedirs(FAB, exist_ok=True); os.makedirs(IMG, exist_ok=True)
    g = os.path.join(FAB, 'gerber')
    shutil.rmtree(g, ignore_errors=True); os.makedirs(g)
    run('pcb', 'export', 'gerbers', '--check-zones', '--subtract-soldermask', '-o', g + '/',
        '-l', 'F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts', PCB)
    run('pcb', 'export', 'drill', '--format', 'excellon', '--excellon-separate-th', '--generate-map',
        '--map-format', 'gerberx2', '-o', g + '/', PCB)
    z = os.path.join(FAB, 'rf_frontend_gerber.zip')
    with zipfile.ZipFile(z, 'w', zipfile.ZIP_DEFLATED) as zf:
        for f in sorted(os.listdir(g)):
            zf.write(os.path.join(g, f), f)
    shutil.rmtree(g)
    run('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both',
        '-o', os.path.join(FAB, 'positions.csv'), PCB)
    boms()
    # assembly drawings: top and bottom, references on the fab layers
    run('pcb', 'export', 'pdf', '--mode-multipage', '--sp', '--cdnp', '--black-and-white',
        '-l', 'F.Fab,B.Fab', '--cl', 'Edge.Cuts', '-o', os.path.join(FAB, 'assembly.pdf'), PCB)
    run('pcb', 'export', 'pdf', '--mode-multipage', '--check-zones',
        '-l', 'F.Cu,In1.Cu,In2.Cu,B.Cu', '--cl', 'Edge.Cuts', '-o', os.path.join(PRJ, 'rf_frontend_pcb.pdf'), PCB)
    for side in ('top', 'bottom'):
        run('pcb', 'render', '--side', side, '--quality', 'high', '-w', '1600', '-h', '1300', '--background', 'opaque',
            '-o', os.path.join(IMG, f'{side}.png'), PCB)
    run('pcb', 'render', '--side', 'top', '--quality', 'high', '-w', '1600', '-h', '1100', '--background', 'opaque',
        '--rotate', '-40,0,30', '--perspective', '--zoom', '0.9', '-o', os.path.join(IMG, 'iso.png'), PCB)
    print('outputs in', FAB, 'and', IMG)

if __name__ == '__main__':
    main()
