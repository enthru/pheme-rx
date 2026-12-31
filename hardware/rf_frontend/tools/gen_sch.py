#!/usr/bin/env python3
"""Generates the KiCad project (schematic sheets, project symbol and footprint
libraries) of the Pheme-RX RF front-end from the description below.

python3 gen_sch.py  ->  ../rf_frontend.kicad_pro, *.kicad_sch, rf_frontend.kicad_sym, rf_frontend.pretty/
Filter values come from values/<filter>.json (filters.py).
"""
import json, math, os, uuid as uuidlib
from collections import defaultdict
import sexp
from sexp import Sym as S, dump

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
NAME = 'rf_frontend'
NS = uuidlib.UUID('7c1a2a52-55d1-4c1e-9f0e-6a2f3b1d0c11')

def uid(*key):
    return str(uuidlib.uuid5(NS, '/'.join(map(str, key))))

def r(v):
    return round(v * 10000) / 10000

FONT = [S('font'), [S('size'), 1.27, 1.27]]

# ---------------------------------------------------------------------------
# project symbol library
# ---------------------------------------------------------------------------
def pin_sx(num, name, typ, x, y, ang, length=2.54, hide=False):
    p = [S('pin'), S(typ), S('line'), [S('at'), x, y, ang], [S('length'), length]]
    if hide: p.append(S('hide'))
    p += [[S('name'), name, [S('effects'), FONT]], [S('number'), num, [S('effects'), FONT]]]
    return p

def box_symbol(name, ref, left=(), right=(), top=(), bottom=(), fp='', desc='', ds='', w=None):
    """pins: (number, name, type). Pins on a 2.54 grid around a rectangle."""
    n = max(len(left), len(right), 1)
    h = (n + 1) * 2.54
    m = max(len(top), len(bottom), 1)
    if w is None:
        longest = max([len(p[1]) for p in list(left) + list(right)] + [3])
        w = max((m + 1) * 2.54, math.ceil((longest * 2 * 1.0 + 4) / 2.54) * 2.54)
    w = math.ceil(w / 5.08) * 5.08; h = math.ceil(h / 5.08) * 5.08
    x0, y0 = -w / 2, h / 2
    pins = []
    def col(lst, total):
        k = (len(lst) - 1) // 2
        return [(k - i) * 2.54 for i in range(len(lst))]
    for p, y in zip(left, col(left, h)):
        pins.append(pin_sx(p[0], p[1], p[2], r(x0 - 2.54), r(y), 0))
    for p, y in zip(right, col(right, h)):
        pins.append(pin_sx(p[0], p[1], p[2], r(-x0 + 2.54), r(y), 180))
    for p, x in zip(top, col(top, w)):
        pins.append(pin_sx(p[0], p[1], p[2], r(-x), r(y0 + 2.54), 270))
    for p, x in zip(bottom, col(bottom, w)):
        pins.append(pin_sx(p[0], p[1], p[2], r(-x), r(-y0 - 2.54), 90))
    def prop(k, v, x, y, hide=False):
        e = [S('effects'), FONT] + ([S('hide')] if hide else [])
        return [S('property'), k, v, [S('at'), x, y, 0], e]
    sym = [S('symbol'), name, [S('exclude_from_sim'), S('no')], [S('in_bom'), S('yes')], [S('on_board'), S('yes')],
           prop('Reference', ref, 0, r(y0 + 3.81)), prop('Value', name, 0, r(-y0 - 3.81)),
           prop('Footprint', fp, 0, 0, True), prop('Datasheet', ds, 0, 0, True), prop('Description', desc, 0, 0, True),
           [S('symbol'), name + '_0_1',
            [S('rectangle'), [S('start'), r(x0), r(y0)], [S('end'), r(-x0), r(-y0)],
             [S('stroke'), [S('width'), 0.254], [S('type'), S('default')]], [S('fill'), [S('type'), S('background')]]]],
           [S('symbol'), name + '_1_1'] + pins]
    return sym

def make_symlib():
    syms = [
        box_symbol('PE4312', 'U',
                   left=[('2', 'RF1', 'passive'), ('3', 'DATA', 'input'), ('4', 'CLK', 'input'), ('5', 'LE', 'input'),
                         ('13', 'P/S', 'input'), ('7', 'PUP1', 'input'), ('8', 'PUP2', 'input'), ('12', 'VSS_EXT', 'passive')],
                   right=[('14', 'RF2', 'passive'), ('1', 'C16', 'input'), ('15', 'C8', 'input'), ('16', 'C4', 'input'),
                          ('17', 'C2', 'input'), ('19', 'C1', 'input'), ('20', 'C0.5', 'input')],
                   top=[('6', 'VDD', 'power_in'), ('9', 'VDD', 'power_in')],
                   bottom=[('10', 'GND', 'power_in'), ('11', 'GND', 'power_in'), ('18', 'GND', 'power_in'), ('21', 'EP', 'power_in')],
                   fp='Package_DFN_QFN:QFN-20-1EP_4x4mm_P0.5mm_EP2.5x2.5mm',
                   desc='6-bit digital step attenuator 0-31.5 dB, 1 MHz-4 GHz',
                   ds='https://www.psemi.com/pdf/datasheets/pe4312ds.pdf', w=20.32),
        box_symbol('TA2675A', 'FL',
                   left=[('9', 'IN', 'passive')], right=[('4', 'OUT', 'passive')],
                   bottom=[('10', 'G', 'passive'), ('1', 'G', 'passive'), ('2', 'G', 'passive'), ('3', 'G', 'passive'),
                           ('5', 'G', 'passive'), ('6', 'G', 'passive'), ('7', 'G', 'passive'), ('8', 'G', 'passive')],
                   fp='rf_frontend:TA2675A', desc='SAW band-pass 144-148 MHz, 50 ohm', w=20.32,
                   ds='https://golledge.com/product_info/model-data-sheets/gsrf-mp10324.pdf'),
        box_symbol('MMIC_SOT89', 'U',
                   left=[('1', 'IN', 'input')], right=[('3', 'OUT/DC', 'output')], bottom=[('2', 'GND', 'power_in')],
                   fp='Package_TO_SOT_SMD:SOT-89-3', desc='Mini-Circuits MMIC amplifier, SOT-89 (pin 4 = tab = GND)', w=10.16),
    ]
    lib = [S('kicad_symbol_lib'), [S('version'), 20231120], [S('generator'), 'gen_sch.py'], [S('generator_version'), '1']] + syms
    path = os.path.join(PRJ, NAME + '.kicad_sym')
    open(path, 'w').write(dump(lib) + '\n')
    sexp._libcache.pop(NAME, None)
    return path

def make_fplib():
    d = os.path.join(PRJ, NAME + '.pretty'); os.makedirs(d, exist_ok=True)
    pads = {1: (-1.27, -2.0, 0.8, 1.2), 2: (0, -2.0, 0.8, 1.2), 3: (1.27, -2.0, 0.8, 1.2),
            4: (3.0, -1.27, 1.2, 0.8), 5: (3.0, 1.27, 1.2, 0.8),
            6: (1.27, 2.0, 0.8, 1.2), 7: (0, 2.0, 0.8, 1.2), 8: (-1.27, 2.0, 0.8, 1.2),
            9: (-3.0, 1.27, 1.2, 0.8), 10: (-3.0, -1.27, 1.2, 0.8)}
    L = ['(footprint "TA2675A" (version 20240108) (generator "gen_sch.py") (layer "F.Cu")',
         '  (descr "Tai-Saw TA2675A SAW filter 7.0x5.0 mm, land pattern from datasheet MP10324")',
         '  (attr smd)',
         '  (property "Reference" "REF**" (at 0 -3.6 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))',
         '  (property "Value" "TA2675A" (at 0 3.6 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))',
         '  (fp_rect (start -3.5 -2.5) (end 3.5 2.5) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))',
         '  (fp_rect (start -3.85 -2.85) (end 3.85 2.85) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))',
         '  (fp_line (start -3.6 -2.6) (end -2.2 -2.6) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))',
         '  (fp_line (start -3.6 -2.6) (end -3.6 -1.9) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))',
         '  (fp_circle (center -4.1 1.27) (end -3.95 1.27) (stroke (width 0.3) (type solid)) (fill solid) (layer "F.SilkS"))']
    for n, (x, y, w, h) in pads.items():
        L.append(f'  (pad "{n}" smd rect (at {x} {y}) (size {w} {h}) (layers "F.Cu" "F.Paste" "F.Mask"))')
    L.append(')')
    open(os.path.join(d, 'TA2675A.kicad_mod'), 'w').write('\n'.join(L) + '\n')

# ---------------------------------------------------------------------------
# schematic model
# ---------------------------------------------------------------------------
ROOT_UUID = uid('root')
REFCOUNT = defaultdict(int)
LIBSYMS = {}
ALLPARTS = []        # for the BOM/netlist checks
CUR = {'blk': None, 'tag': {}}   # current PCB block and role of the parts being drawn

def block(name):
    CUR['blk'] = name; CUR['tag'] = {}; CUR['vhf'] = False

def tag(**kw):
    CUR['tag'] = kw

def libsym(lib_id):
    if lib_id not in LIBSYMS:
        lib, name = lib_id.split(':')
        path = os.path.join(PRJ, NAME + '.kicad_sym') if lib == NAME else None
        LIBSYMS[lib_id] = sexp.flat_symbol(lib, name, path)
    return LIBSYMS[lib_id]

def sym_rects(node):
    out = []
    for e in node:
        if isinstance(e, list) and e:
            if e[0] == 'rectangle':
                out.append((sexp.find(e, 'start')[2], sexp.find(e, 'end')[2]))
            elif e[0] == 'symbol':
                out += sym_rects(e)
    return out

def xform(px, py, x, y, ang, mirror=False):
    a = math.radians(ang)
    if mirror: px = -px
    xr = px * math.cos(a) - py * math.sin(a)
    yr = px * math.sin(a) + py * math.cos(a)
    return r(x + xr), r(y - yr)

class Sheet:
    def __init__(self, name, file, title, paper='A3'):
        self.name, self.file, self.title, self.paper = name, file, title, paper
        self.uuid = uid('sheet', name)
        self.items = []
        self.wires = []         # (x1,y1,x2,y2)
        self.pinpts = []        # pin connection points
        self.labels = []        # (name, x, y, angle)
        self.texts = []
        self.nc = []

    @property
    def path(self):
        return f'/{ROOT_UUID}/{self.uuid}'

    def part(self, lib_id, prefix, value, x, y, ang=0, fp=None, nets=None, dnp=False, fields=None,
             ref=None, label_pins=True, mirror=False):
        sym = libsym(lib_id)
        if ref is None:
            REFCOUNT[prefix] += 1
            ref = f'{prefix}{REFCOUNT[prefix]}'
        nets = nets or {}
        if fp is None: fp = sexp.prop(sym, 'Footprint') or ''
        pins = [p for p in sexp.pins(sym) if p['unit'] in (0, 1)]
        u = uid(self.name, ref)
        # property placement
        xs = [p['x'] for p in pins] or [0]; ys = [p['y'] for p in pins] or [0]
        power = prefix.startswith('#')
        horiz = (ang % 180) == 90
        if len(pins) <= 2 and not power:
            if horiz:
                rp, vp = (x, r(y - 2.54), 90), (x, r(y + 2.54), 90)
            else:
                rp, vp = (r(x + 2.54), r(y - 1.27), 0), (r(x + 2.54), r(y + 1.27), 0)
            just = [] if horiz else [[S('justify'), S('left')]]
        else:
            ry = [float(v) for rc in sym_rects(sym) for v in rc]
            top = max(ys + ry) if not horiz else max(xs)
            bot = min(ys + ry) if not horiz else min(xs)
            rp, vp = (x, r(y - top - 1.27), 0), (x, r(y - bot + 1.27), 0)
            just = []
        def prop(k, v, at, hide=False, j=()):
            e = [S('effects'), FONT] + list(j) + ([S('hide')] if hide else [])
            return [S('property'), k, v, [S('at')] + list(at), e]
        it = [S('symbol'), [S('lib_id'), lib_id], [S('at'), x, y, ang]]
        if mirror: it.append([S('mirror'), S('y')])
        it += [[S('unit'), 1],
               [S('exclude_from_sim'), S('no')], [S('in_bom'), S('no' if power else 'yes')],
               [S('on_board'), S('no' if power else 'yes')], [S('dnp'), S('yes' if dnp else 'no')],
               [S('uuid'), u],
               prop('Reference', ref, rp, hide=power, j=just), prop('Value', value, vp, j=just),
               prop('Footprint', fp, (x, y, 0), hide=True), prop('Datasheet', sexp.prop(sym, 'Datasheet') or '', (x, y, 0), hide=True)]
        for k, v in (fields or {}).items():
            it.append(prop(k, v, (x, y, 0), hide=True))
        for p in pins:
            it.append([S('pin'), p['number'], [S('uuid'), uid(self.name, ref, 'pin', p['number'])]])
        it.append([S('instances'), [S('project'), NAME, [S('path'), self.path, [S('reference'), ref], [S('unit'), 1]]]])
        self.items.append(it)
        abs_pins = {}
        for p in pins:
            px, py = xform(p['x'], p['y'], x, y, ang, mirror)
            pang = (p['angle'] + ang) % 360
            if mirror: pang = (180 - p['angle'] + ang) % 360
            abs_pins.setdefault(p['number'], []).append((px, py, pang))
            self.pinpts.append((px, py))
            net = nets.get(p['number'])
            if net == 'NC':
                self.nc.append((px, py))
            elif net and label_pins:
                self.label(net, px, py, (pang + 180) % 360)
        if not power:
            ALLPARTS.append(dict(ref=ref, value=value, fp=fp, lib=lib_id, dnp=dnp, sheet=self.name,
                                 nets={k: v for k, v in nets.items()}, fields=fields or {},
                                 blk=CUR['blk'], tag=dict(CUR['tag'])))
        return {k: v[0][:2] for k, v in abs_pins.items()}

    def power(self, kind, x, y, ang=0):
        lib = {'GND': 'power:GND', '+5V': 'power:+5V', '+3V3': 'power:+3V3'}[kind]
        REFCOUNT['#PWR'] += 1
        self.part(lib, '#PWR', kind, x, y, ang, fp='', ref=f'#PWR{REFCOUNT["#PWR"]:03d}')

    def wire(self, x1, y1, x2, y2):
        if (r(x1), r(y1)) == (r(x2), r(y2)): return
        self.wires.append((r(x1), r(y1), r(x2), r(y2)))

    def label(self, name, x, y, ang):
        self.labels.append((name, r(x), r(y), ang % 360))

    def text(self, s, x, y, size=2.0):
        self.texts.append((s, x, y, size))

    def serialize(self, global_nets):
        out = [S('kicad_sch'), [S('version'), 20231120], [S('generator'), 'eeschema'], [S('generator_version'), '8.0'],
               [S('uuid'), self.uuid], [S('paper'), self.paper],
               [S('title_block'), [S('title'), self.title], [S('company'), 'Pheme-RX'], [S('rev'), 'draft']]]
        used = sorted({it[1][1] for it in self.items})
        out.append([S('lib_symbols')] + [LIBSYMS[k] for k in used])
        # junctions: points with >= 3 connections
        cnt = defaultdict(int)
        for x1, y1, x2, y2 in self.wires:
            cnt[(x1, y1)] += 1; cnt[(x2, y2)] += 1
        for p in self.pinpts:
            if p in cnt: cnt[p] += 1
        for (x, y), c in cnt.items():
            if c >= 3:
                out.append([S('junction'), [S('at'), x, y], [S('diameter'), 0], [S('color'), 0, 0, 0, 0], [S('uuid'), uid(self.name, 'j', x, y)]])
        for x, y in self.nc:
            out.append([S('no_connect'), [S('at'), x, y], [S('uuid'), uid(self.name, 'nc', x, y)]])
        for i, (x1, y1, x2, y2) in enumerate(self.wires):
            out.append([S('wire'), [S('pts'), [S('xy'), x1, y1], [S('xy'), x2, y2]],
                        [S('stroke'), [S('width'), 0], [S('type'), S('default')]], [S('uuid'), uid(self.name, 'w', i)]])
        for i, (name, x, y, ang) in enumerate(self.labels):
            just = S('left') if ang in (0, 90) else S('right')
            if name in global_nets:
                out.append([S('global_label'), name, [S('shape'), S('bidirectional')], [S('at'), x, y, ang],
                            [S('fields_autoplaced'), S('yes')], [S('effects'), FONT, [S('justify'), just]],
                            [S('uuid'), uid(self.name, 'gl', i)],
                            [S('property'), 'Intersheetrefs', '${INTERSHEET_REFS}', [S('at'), x, y, 0],
                             [S('effects'), FONT, S('hide')]]])
            else:
                out.append([S('label'), name, [S('at'), x, y, ang], [S('fields_autoplaced'), S('yes')],
                            [S('effects'), FONT, [S('justify'), just, S('bottom')]], [S('uuid'), uid(self.name, 'l', i)]])
        for i, (s, x, y, size) in enumerate(self.texts):
            out.append([S('text'), s, [S('exclude_from_sim'), S('no')], [S('at'), x, y, 0],
                        [S('effects'), [S('font'), [S('size'), size, size]], [S('justify'), S('left'), S('bottom')]],
                        [S('uuid'), uid(self.name, 't', i)]])
        out += self.items
        return out

# ---------------------------------------------------------------------------
# value helpers
# ---------------------------------------------------------------------------
def fmt(v, unit):
    for s, m in (('', 1), ('m', 1e-3), ('u', 1e-6), ('n', 1e-9), ('p', 1e-12)):
        if v >= m * 0.9999:
            t = f'{v / m:.3g}'
            return f'{t}{s}{unit}'
    return f'{v:g}{unit}'

FP_C = 'Capacitor_SMD:C_0603_1608Metric'
FP_C0402 = 'Capacitor_SMD:C_0402_1005Metric'

def small_c(v):
    """filters and 1 nF VHF DC blocks use 0402 C0G (lower parasitics, compact layout)"""
    return FP_C0402 if CUR.get('vhf') and v <= 1.01e-9 else FP_C
FP_C0805 = 'Capacitor_SMD:C_0805_2012Metric'
FP_C1206 = 'Capacitor_SMD:C_1206_3216Metric'
FP_R = 'Resistor_SMD:R_0603_1608Metric'
FP_R0805 = 'Resistor_SMD:R_0805_2012Metric'
FP_L0805 = 'Inductor_SMD:L_0805_2012Metric'
FP_L1210 = 'Inductor_SMD:L_1210_3225Metric'

def cap_fields(v):
    return {'Dielectric': 'C0G/NP0, 50 V' if v <= 10e-9 else 'X7R'}

def ind_fp(v):
    return FP_L1210 if v >= 1.5e-6 else FP_L0805

def ind_fields(v):
    if v >= 1.5e-6: return {'Note': 'wire-wound, Q>=30 @ 2 MHz (e.g. Coilcraft 1210-series)'}
    return {'Note': 'wire-wound, high Q (e.g. Coilcraft 0805HP)'}

# vertical two-pin part centred at (x, y): pins at y-3.81 and y+3.81
def vpart(sh, kind, v, x, y, dnp=False, fp=None, fields=None):
    if kind == 'C':
        return sh.part('Device:C', 'C', fmt(v, 'F'), x, y, 0, fp=fp or small_c(v), dnp=dnp, fields=fields or cap_fields(v))
    if kind == 'L':
        return sh.part('Device:L', 'L', fmt(v, 'H'), x, y, 0, fp=fp or ind_fp(v), dnp=dnp, fields=fields or ind_fields(v))
    if kind == 'R':
        return sh.part('Device:R', 'R', v, x, y, 0, fp=fp or FP_R, dnp=dnp, fields=fields)
    if kind == 'FB':
        return sh.part('Device:FerriteBead', 'FB', v, x, y, 0, fp=fp or 'Inductor_SMD:L_0805_2012Metric', dnp=dnp, fields=fields)

# horizontal two-pin part with pin 1 at (x, y), pin 2 at (x + 7.62, y)
def hpart(sh, kind, v, x, y, dnp=False, fp=None, fields=None):
    cx = r(x + 3.81)
    if kind == 'C':
        return sh.part('Device:C', 'C', fmt(v, 'F'), cx, y, 90, fp=fp or small_c(v), dnp=dnp, fields=fields or cap_fields(v))
    if kind == 'L':
        return sh.part('Device:L', 'L', fmt(v, 'H'), cx, y, 90, fp=fp or ind_fp(v), dnp=dnp, fields=fields or ind_fields(v))
    if kind == 'R':
        return sh.part('Device:R', 'R', v, cx, y, 90, fp=fp or FP_R, dnp=dnp, fields=fields)
    if kind == 'FB':
        return sh.part('Device:FerriteBead', 'FB', v, cx, y, 90, fp=fp or 'Inductor_SMD:L_0805_2012Metric', dnp=dnp, fields=fields)

def gnd(sh, x, y):
    sh.power('GND', x, y)

# ---------------------------------------------------------------------------
# LC filter drawn with wires
# ---------------------------------------------------------------------------
PITCH = 7.62   # vertical spacing of parallel horizontal parts
PITCH_X = 10.16   # spacing of shunt columns, leaves room for reference and value text

def draw_filter(sh, name, x0, y0, net_in, net_out, title):
    CUR['vhf'] = not name.startswith('hpf_bcb')   # nF values of the MW HPF stay 0603
    els = json.load(open(os.path.join(HERE, 'values', name + '.json')))
    if title: sh.text(title, x0, r(y0 - 22.86), 1.6)
    x = x0
    sh.label(net_in, x, y0, 180)
    taps = [x]                 # main-line points of the current node
    def close_node():
        pts = sorted(set(taps))
        for a, b in zip(pts, pts[1:]):
            sh.wire(a, y0, b, y0)
    def shunt_col(xc, parts):
        """parts: list of ('L'|'C', value) stacked from the main line down to GND"""
        sh.wire(xc, y0, xc, r(y0 + 2.54))
        yy = r(y0 + 2.54)
        ei, t, ci = CUR['col']
        for k, (kind, v) in enumerate(parts):
            tag(el=ei, t=t, sub=kind, n=ci, depth=k)
            vpart(sh, kind, v, xc, r(yy + 3.81))
            yy = r(yy + 7.62)
        gnd(sh, xc, yy)
    for ei, e in enumerate(els):
        t = e['type']
        caps = e.get('C', [])
        if t in ('shC', 'shL', 'shLCs', 'shLCp'):
            x = r(x + 2.54)
            if t == 'shLCs' and len(caps) > 1:
                # L down to a middle node, parallel caps from it to GND
                taps.append(x)
                sh.wire(x, y0, x, r(y0 + 2.54))
                tag(el=ei, t=t, sub='L', n=0)
                vpart(sh, 'L', e['L'], x, r(y0 + 6.35))
                ym = r(y0 + 10.16)
                for j, c in enumerate(caps):
                    xj = r(x + j * PITCH_X)
                    if j: sh.wire(r(x + (j - 1) * PITCH_X), ym, xj, ym)
                    tag(el=ei, t=t, sub='C', n=j)
                    vpart(sh, 'C', c, xj, r(ym + 3.81))
                    gnd(sh, xj, r(ym + 7.62))
                x = r(x + (len(caps) - 1) * PITCH_X + 2.54)
            else:
                if t == 'shC': cols = [[('C', c)] for c in caps]
                elif t == 'shL': cols = [[('L', e['L'])]]
                elif t == 'shLCs': cols = [[('L', e['L']), ('C', caps[0])]]
                else: cols = [[('L', e['L'])]] + [[('C', c)] for c in caps]
                for i, col in enumerate(cols):
                    xc = r(x + i * PITCH_X)
                    taps.append(xc)
                    CUR['col'] = (ei, t, i)
                    shunt_col(xc, col)
                x = r(x + (len(cols) - 1) * PITCH_X + 2.54)
            taps.append(x)
        else:
            # series element(s) between this node (at x) and the next (x + 7.62)
            main = None; extra = []
            if t == 'seC': main = ('C', caps[0]); extra = [('C', c) for c in caps[1:]]
            elif t == 'seL': main = ('L', e['L'])
            elif t == 'seLCp': main = ('L', e['L']); extra = [('C', c) for c in caps]
            elif t == 'seLCs': raise NotImplementedError
            taps.append(x)
            close_node()
            tag(el=ei, t=t, sub=main[0], n=0)
            hpart(sh, main[0], main[1], x, y0)
            xb = r(x + 7.62)
            for i, (kind, v) in enumerate(extra):
                yy = r(y0 - PITCH * (i + 1))
                sh.wire(x, r(yy + PITCH), x, yy); sh.wire(xb, r(yy + PITCH), xb, yy)
                tag(el=ei, t=t, sub=kind, n=i + 1)
                hpart(sh, kind, v, x, yy)
            x = xb
            taps[:] = [x]
    x = r(x + 2.54)
    taps.append(x)
    close_node()
    sh.label(net_out, x, y0, 0)
    tag()
    return x

# ---------------------------------------------------------------------------
# blocks
# ---------------------------------------------------------------------------
REL = 'Relay:Omron_G6K-2'
REL_FP = 'Relay_SMD:Relay_DPDT_Omron_G6K-2F-Y'
REL_VAL = 'G6K-2F-Y DC4.5'

def relay(sh, x, y, nets, coil):
    """G6K: 11/12/14 = COM1/NC1/NO1, 21/22/24 = COM2/NC2/NO2, A1(+)/A2 coil."""
    n = dict(nets); n['A1'] = '+5V'; n['A2'] = coil
    for k in ('11', '12', '14', '21', '22', '24'):
        n.setdefault(k, 'NC')
    pins = sh.part(REL, 'K', REL_VAL, x, y, 0, fp=REL_FP, nets={k: v for k, v in n.items() if k != 'A1'},
                   fields={'Note': '4.5 V coil, 23 mA'})
    ax, ay = pins['A1']
    sh.power('+5V', ax, ay, 0)
    return pins

def dc_block(sh, x, y, net_a, net_b, big='4.7u', la=True, lb=True):
    """DC block: X7R in parallel with C0G, drawn horizontally from (x, y) to (x + 7.62, y)."""
    if la: sh.label(net_a, x, y, 180)
    old = dict(CUR['tag'])
    tag(role='dc', n=0, **old)
    hpart(sh, 'C', {'4.7u': 4.7e-6, '100n': 100e-9, '1n': 1e-9}[big], x, y,
          fp=FP_C0805 if big == '4.7u' else None)
    if big != '1n':
        sh.wire(x, y, x, r(y - PITCH)); sh.wire(r(x + 7.62), y, r(x + 7.62), r(y - PITCH))
        tag(role='dc', n=1, **old)
        hpart(sh, 'C', 1e-9, x, r(y - PITCH))
    CUR['tag'] = old
    if lb: sh.label(net_b, r(x + 7.62), y, 0)

def amp_block(sh, x, y, name, value, net_in, net_out, en_net, chokes, big, note):
    """MMIC with DC blocks, two-stage bias choke, switched and filtered 5 V supply."""
    CUR['vhf'] = name != 'HFA'
    sh.text(note, x, r(y + 15.24), 1.6)
    ux = r(x + 22.86)
    tag(side='in')
    dc_block(sh, x, y, net_in, None, big, lb=False)
    sh.wire(r(x + 7.62), y, r(ux - 7.62), y)
    tag(role='mmic')
    p = sh.part(f'{NAME}:MMIC_SOT89', 'U', value, ux, y, 0,
                nets={'1': f'{name}_RFIN', '2': 'GND', '3': f'{name}_DC'}, label_pins=False)
    gx, gy = p['2']; gnd(sh, gx, gy)
    ox, oy = p['3']
    bx = r(ox + 2.54); by = r(y - 5.08)
    sh.wire(ox, y, bx, y); sh.wire(bx, y, r(ox + 10.16), y)
    tag(side='out')
    dc_block(sh, r(ox + 10.16), y, None, net_out, big, la=False)
    # bias: pin 3 <- L1 (small) <- L2 (big) <- Rbias <- filtered switched 5 V
    sh.wire(bx, y, bx, by)
    yy = by
    for i, v in enumerate(chokes):   # upward chain
        tag(role='choke', n=i)
        vpart(sh, 'L', v, bx, r(yy - 3.81), fields={'Note': 'bias choke, SRF above band' if v < 1.5e-6 else 'bias choke, >=60 mA'})
        yy = r(yy - 7.62)
    tag(role='rbias')
    sh.part('Device:R', 'R', '0R', bx, r(yy - 3.81), 0, fp=FP_R0805, fields={'Note': 'bias resistor: 0R for 5 V device voltage, check datasheet'})
    yy = r(yy - 7.62)
    sh.label(f'{name}_VB', bx, yy, 90)
    # decoupling at the bias node
    cx = r(bx + 12.7)
    for i, (v, fp) in enumerate(((10e-6, FP_C0805), (100e-9, FP_C), (1e-9, FP_C))):
        xc = r(cx + i * PITCH_X)
        sh.label(f'{name}_VB', xc, r(yy + 5.08), 90)
        tag(role='dec', n=i)
        vpart(sh, 'C', v, xc, r(yy + 8.89), fp=fp)
        gnd(sh, xc, r(yy + 12.7))
    # P-MOSFET high-side switch driven by the relay driver output (active low)
    qx = r(x + 5.08); qy = r(y - 30.48)
    tag(role='q')
    q = sh.part('Transistor_FET:AO3401A', 'Q', 'AO3401A', qx, qy, 0,
                nets={'1': en_net, '2': '+5V', '3': f'{name}_SW'}, label_pins=False,
                fields={'Note': 'P-MOSFET, Vgs(th) < 1.3 V; DMG2305UX also fits'})
    sx, sy = q['2']
    sh.label('+5V', sx, sy, 270)
    sh.label(en_net, *q['1'], 180)
    dx, dy = q['3']; sh.label(f'{name}_SW', dx, dy, 90)
    # gate pull-up
    tag(role='rg')
    hpart(sh, 'R', '10k', r(qx - 22.86), r(qy - 10.16))
    sh.label('+5V', r(qx - 22.86), r(qy - 10.16), 180)
    sh.label(en_net, r(qx - 15.24), r(qy - 10.16), 0)
    # ferrite from switch to bias node
    tag(role='fb')
    hpart(sh, 'FB', '600R@100MHz', r(qx + 12.7), r(qy - 10.16))
    sh.label(f'{name}_SW', r(qx + 12.7), r(qy - 10.16), 180)
    sh.label(f'{name}_VB', r(qx + 20.32), r(qy - 10.16), 0)
    tag()

def lbl_part(sh, *a, **k):
    return sh.part(*a, **k)

# ---------------------------------------------------------------------------
# sheets
# ---------------------------------------------------------------------------
def sheet_input_hf():
    sh = Sheet('input_hf', 'input_hf.kicad_sch', 'Input, attenuator, band split, HF path')
    # --- antenna input
    block('in')
    y = 40.64
    sh.text('ANTENNA IN, DC BLOCK,\nPROTECTION (DNP)', 20, 22, 1.6)
    j = sh.part('Connector:Conn_Coaxial', 'J', 'SMA ANT', 25.4, y, 0,
                fp='Connector_Coaxial:SMA_Molex_73251-1153_EdgeMount_Horizontal',
                nets={'1': 'ANT', '2': 'GND'}, fields={'MPN': 'Molex 73251-1153'}, label_pins=False)
    sh.label('ANT', *j['1'], 180)
    gx, gy = j['2']; gnd(sh, gx, gy)
    sh.label('ANT', 40.64, r(y - 3.81), 90)
    vpart(sh, 'R', '100k', 40.64, y)
    gnd(sh, 40.64, r(y + 3.81))
    dc_block(sh, 50.8, y, 'ANT', 'ATT_IN', '4.7u')
    for i, (a1, a2) in enumerate((('1', '2'), ('2', '1'))):
        xd = r(71.12 + i * 12.7)
        sh.part('Device:D', 'D', 'BAV199', xd, r(y + 7.62), 90, fp='Diode_SMD:D_SOD-323', dnp=True,
                nets={a1: 'ATT_IN', a2: 'GND'})
    # --- PE4312
    block('att')
    sh.text('STEP ATTENUATOR 0..31.5 dB\nserial mode, power-up 0 dB', 105, 22, 1.6)
    ux, uy = 132.08, 48.26
    u = sh.part(f'{NAME}:PE4312', 'U', 'PE4312', ux, uy, 0,
                nets={'2': 'ATT_IN', '3': 'PE_DATA_R', '4': 'PE_CLK', '5': 'PE_LE', '13': '+3V3', '7': 'GND', '8': 'GND',
                      '12': 'GND', '14': 'ATT_OUT', '1': 'PE_C16', '15': 'GND', '16': 'GND', '17': 'GND', '19': 'GND',
                      '20': 'GND', '6': '+3V3', '9': '+3V3', '10': 'GND', '11': 'GND', '18': 'GND', '21': 'GND'},
                fields={'MPN': 'PE4312C-Z'})
    hpart(sh, 'R', '10k', 99.06, 66.04)
    sh.label('PE_DATA', 99.06, 66.04, 180); sh.label('PE_DATA_R', 106.68, 66.04, 0)
    hpart(sh, 'R', '10k', 152.4, 66.04)
    sh.label('PE_C16', 152.4, 66.04, 180)
    gnd(sh, 160.02, 66.04)
    for i, (v, fp) in enumerate(((100e-9, FP_C), (100e-12, FP_C))):
        xc = r(167.64 + i * 10.16)
        sh.label('+3V3', xc, r(uy - 7.62), 90)
        vpart(sh, 'C', v, xc, r(uy - 3.81), fp=fp)
        gnd(sh, xc, uy)
    # --- band split relays
    sh.text('BAND SPLIT (relays off = HF)', 200, 22, 1.6)
    block('k_split_in')
    relay(sh, 215.9, 45.72, {'11': 'ATT_OUT', '12': 'HF_IN', '14': 'VHF_IN'}, 'BAND_N')
    block('k_split_out')
    relay(sh, 254.0, 45.72, {'11': 'OUT_RF', '12': 'HF_OUT', '14': 'VHF_OUT'}, 'BAND_N')
    block('out')
    sh.text('OUTPUT TO ADC', 285, 22, 1.6)
    dc_block(sh, 287.02, 40.64, 'OUT_RF', 'OUT', '4.7u')
    j2 = sh.part('Connector:Conn_Coaxial', 'J', 'SMA OUT (ADC)', 317.5, 40.64, 0, mirror=True,
                 fp='Connector_Coaxial:SMA_Molex_73251-1153_EdgeMount_Horizontal',
                 nets={'1': 'OUT', '2': 'GND'}, fields={'MPN': 'Molex 73251-1153'}, label_pins=False)
    sh.label('OUT', *j2['1'], 0)
    gx, gy = j2['2']; gnd(sh, gx, gy)
    # --- MW broadcast HPF (optional)
    sh.text('MW BROADCAST HPF (optional: without K and filter fit R = 0R)', 20, 88, 2)
    block('k_bcb')
    relay(sh, 33.02, 106.68, {'11': 'HF_IN', '12': 'BCB_BYP', '22': 'BCB_BYP', '14': 'BCB_FIN', '24': 'BCB_FOUT', '21': 'LPF_IN'}, 'BCB_N')
    sh.part('Device:R', 'R', '0R (DNP)', 33.02, 127.0, 90, fp=FP_R0805, dnp=True, nets={'1': 'HF_IN', '2': 'LPF_IN'})
    block('hpf_bcb')
    draw_filter(sh, 'hpf_bcb', 60.96, 111.76, 'BCB_FIN', 'BCB_FOUT', 'HPF 1.8 MHz (pass >= 1.8 MHz, >= 35 dB below 1.5 MHz)')
    # --- 30 MHz LPF
    block('lpf30')
    draw_filter(sh, 'lpf30', 20.32, 165.1, 'LPF_IN', 'LPF_OUT', 'ELLIPTIC LPF 30 MHz (9th order): >= 50 dB from 40 MHz, >= 65 dB from 46 MHz')
    # --- HF amplifier with bypass
    sh.text('HF AMPLIFIER PHA-13LN+ (~20 dB) WITH BYPASS', 20, 205, 2)
    block('k_hfa_in')
    relay(sh, 33.02, 241.3, {'11': 'LPF_OUT', '12': 'HFA_BYP', '14': 'HFA_I'}, 'HFA_N')
    block('hfa')
    amp_block(sh, 66.04, 254.0, 'HFA', 'PHA-13LN+', 'HFA_I', 'HFA_O', 'HFA_N',
              [1e-6, 100e-6], '100n', 'chokes: 1 uH (near pin) + 100 uH; DC blocks 100 nF || 1 nF')
    block('k_hfa_out')
    relay(sh, 172.72, 241.3, {'11': 'HF_OUT', '12': 'HFA_BYP', '14': 'HFA_O'}, 'HFA_N')
    return sh

def sheet_vhf():
    sh = Sheet('vhf', 'vhf.kicad_sch', 'VHF entry: HPF, FM notch, LNA1, LNA2')
    block('hpf_vhf')
    draw_filter(sh, 'hpf_vhf', 20.32, 45.72, 'VHF_IN', 'HPFV_OUT', 'VHF ENTRY HPF 46 MHz: >= 60 dB below 32 MHz (always in VHF path)')
    sh.text('FM BROADCAST NOTCH 87.5-108 MHz (>= 30 dB) WITH BYPASS', 20, 75, 2)
    block('k_notch')
    relay(sh, 33.02, 101.6, {'11': 'HPFV_OUT', '12': 'NOTCH_BYP', '22': 'NOTCH_BYP', '14': 'NOTCH_FIN', '24': 'NOTCH_FOUT', '21': 'LNA1_SW'}, 'NOTCH_N')
    block('bsf_fm')
    draw_filter(sh, 'bsf_fm', 60.96, 101.6, 'NOTCH_FIN', 'NOTCH_FOUT', 'band-stop 87.5-108 MHz, passes 48-72 and 118-175 MHz')
    sh.text('LNA1 PGA-103+ (~22-26 dB) WITH BYPASS', 20, 150, 2)
    block('k_lna1_in')
    relay(sh, 33.02, 182.88, {'11': 'LNA1_SW', '12': 'LNA1_BYP', '14': 'LNA1_I'}, 'LNA1_N')
    block('lna1')
    amp_block(sh, 66.04, 195.58, 'LNA1', 'PGA-103+', 'LNA1_I', 'LNA1_O', 'LNA1_N',
              [470e-9, 2.2e-6], '1n', 'chokes: 470 nH (near pin) + 2.2 uH; DC blocks 1 nF')
    block('k_lna1_out')
    relay(sh, 172.72, 182.88, {'11': 'BANK_IN', '12': 'LNA1_BYP', '14': 'LNA1_O'}, 'LNA1_N')
    sh.text('LNA2 PHA-1+ (~20 dB), ALWAYS ON IN VHF MODE (powered with BAND_N)', 210, 150, 2)
    block('lna2')
    amp_block(sh, 220.98, 195.58, 'LNA2', 'PHA-1+', 'BANK_OUT', 'VHF_OUT', 'BAND_N',
              [470e-9, 2.2e-6], '1n', 'chokes: 470 nH (near pin) + 2.2 uH; DC blocks 1 nF')
    return sh

BANK = [  # chain order = position on the board (F1..F8); (filter json or 'saw', title, coil net)
    ('bpf_6m', 'BPF 6 m 50-54 MHz', 'B6M_N'),
    ('bpf_4m', 'BPF 4 m / OIRT 66-74 MHz (optional)', 'B4M_N'),
    ('bpf_fm', 'BPF FM broadcast 87.5-108 MHz', 'BFM_N'),
    ('bpf_vor', 'BPF VOR/ILS 108-118 MHz', 'VOR_N'),
    ('bpf_air', 'BPF air band + NOAA/Meteor 118-138 MHz', 'AIR_N'),
    ('bpf_marine', 'BPF marine 156-162 MHz', 'MAR_N'),
    ('saw', 'SAW TA2675A 144-148 MHz (2 m)', 'SAW_N'),
    ('bpf_sat', 'BPF UHF SATCOM 243-270 MHz (251.5-270 clean, 243-251.5 overlaps itself)', 'SAT_N'),
]

def sheet_bank():
    sh = Sheet('vhf_bank', 'vhf_bank.kicad_sch', 'VHF/UHF band-pass bank (relay chain, all off = no filter)', paper='A2')
    y0 = 50.8
    for i, (flt, title, coil) in enumerate(BANK):
        y = r(y0 + i * 45.72)
        a = 'BANK_IN' if i == 0 else f'BANK_{i}'
        b = 'BANK_OUT' if i == len(BANK) - 1 else f'BANK_{i + 1}'
        fi, fo = f'F{i + 1}_IN', f'F{i + 1}_OUT'
        sh.text(f'F{i + 1}: {title}', 50.8, r(y - 15.24), 2)
        block(f'k_bank{i + 1}')
        relay(sh, 33.02, y, {'11': a, '12': f'BYP{i + 1}', '22': f'BYP{i + 1}', '14': fi, '24': fo, '21': b}, coil)
        block(f'bank{i + 1}')
        if flt == 'saw':
            p = sh.part(f'{NAME}:TA2675A', 'FL', 'TA2675A', 101.6, r(y + 5.08), 0,
                        nets={'9': fi, '4': fo}, fields={'MPN': 'Tai-Saw TA2675A'}, label_pins=True)
            for k in ('10', '1', '2', '3', '5', '6', '7', '8'):
                gx, gy = p[k]; gnd(sh, gx, gy)
        else:
            draw_filter(sh, flt, 60.96, r(y + 5.08), fi, fo, '')
    return sh

def sheet_control():
    sh = Sheet('control', 'control.kicad_sch', 'Power, I2C expanders, relay drivers, wire pads')
    block('ctl')
    # wire pads
    sh.text('WIRE PADS (2.54 mm holes)', 20, 22, 2)
    sh.part('Connector_Generic:Conn_01x06', 'J', 'PWR/I2C', 30.48, 45.72, 0, mirror=True,
            fp='Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical',
            nets={'1': '+5V', '2': 'GND', '3': 'SDA', '4': 'SCL', '5': 'INT1', '6': 'INT2'})
    for i, net in enumerate(('+5V', 'GND')):
        xf = r(45.72 + i * 12.7)
        REFCOUNT['#FLG'] += 1
        sh.part('power:PWR_FLAG', '#FLG', 'PWR_FLAG', xf, 30.48, 0, fp='', ref=f'#FLG0{REFCOUNT["#FLG"]}', nets={'1': net})
    sh.text('1 +5V  2 GND  3 SDA  4 SCL  5 INT1  6 INT2\nto Tang Nano 20K: SDA pin 52, SCL pin 53', 20, 62, 1.27)
    sh.part('Connector_Generic:Conn_01x05', 'J', 'EXT OUT', 30.48, 86.36, 0, mirror=True,
            fp='Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Vertical',
            nets={'1': '+5V', '2': 'EXT_O1', '3': 'EXT_O2', '4': 'EXT_O3', '5': 'GND'})
    sh.text('spare open-drain driver outputs (500 mA)', 20, 102, 1.27)
    ext = {str(i + 1): f'EXT_IO{i + 1}' for i in range(13)}
    ext.update({'14': '+3V3', '15': 'GND', '16': 'GND'})
    sh.part('Connector_Generic:Conn_02x08_Odd_Even', 'J', 'EXT IO', 30.48, 137.16, 0,
            fp='Connector_PinHeader_2.54mm:PinHeader_2x08_P2.54mm_Vertical', nets=ext)
    sh.text('spare 3.3 V GPIO of U (0x21)', 20, 162, 1.27)
    # power
    sh.text('3.3 V LDO', 80, 22, 2)
    sh.part('Regulator_Linear:AP2112K-3.3', 'U', 'AP2112K-3.3', 101.6, 40.64, 0,
            nets={'1': '+5V', '3': '+5V', '2': 'GND', '5': '+3V3', '4': 'NC'}, fields={'MPN': 'AP2112K-3.3TRG1'})
    for i, (net, v, fp) in enumerate((('+5V', 22e-6, FP_C1206), ('+5V', 100e-9, FP_C), ('+5V', 1e-6, FP_C),
                                      ('+3V3', 1e-6, FP_C), ('+3V3', 10e-6, FP_C0805))):
        xc = r(83.82 + i * 10.16)
        sh.label(net, xc, 55.88, 90)
        vpart(sh, 'C', v, xc, 59.69, fp=fp)
        gnd(sh, xc, 63.5)
    # I2C pull-ups
    sh.text('I2C / INT PULL-UPS', 140, 22, 2)
    for i, net in enumerate(('SDA', 'SCL', 'INT1', 'INT2')):
        xr = r(142.24 + i * 7.62)
        sh.label('+3V3', xr, 33.02, 90)
        vpart(sh, 'R', '4.7k' if i < 2 else '10k', xr, 36.83)
        sh.label(net, xr, 40.64, 270)
    # expanders
    sh.text('PCA9555 0x20: relay channels', 80, 80, 2)
    io = {}
    ch1 = ['BAND_D', 'BCB_D', 'HFA_D', 'NOTCH_D', 'SAW_D', 'B6M_D', 'B4M_D', 'BFM_D']
    ch2 = ['VOR_D', 'AIR_D', 'MAR_D', 'LNA1_D', 'SAT_D', 'EXT_D1', 'EXT_D2', 'EXT_D3']
    n1 = {'1': 'INT1', '2': 'GND', '3': 'GND', '21': 'GND', '22': 'SCL', '23': 'SDA', '24': '+3V3', '12': 'GND'}
    for i in range(8):
        n1[str(4 + i)] = ch1[i]; n1[str(13 + i)] = ch2[i]
    sh.part('Interface_Expansion:PCA9555PW', 'U', 'PCA9555PW', 106.68, 129.54, 0, nets=n1, fields={'Address': '0x20'})
    sh.text('PCA9555 0x21: attenuator + spare GPIO', 80, 185, 2)
    n2 = {'1': 'INT2', '2': 'GND', '3': 'GND', '21': '+3V3', '22': 'SCL', '23': 'SDA', '24': '+3V3', '12': 'GND',
          '4': 'PE_DATA', '5': 'PE_CLK', '6': 'PE_LE'}
    k = 1
    for p in list(range(7, 12)) + list(range(13, 21)):
        n2[str(p)] = f'EXT_IO{k}'; k += 1
    sh.part('Interface_Expansion:PCA9555PW', 'U', 'PCA9555PW', 106.68, 233.68, 0, nets=n2, fields={'Address': '0x21'})
    for i, y in enumerate((96.52, 200.66)):
        xc = r(127.0)
        sh.label('+3V3', xc, y, 90); vpart(sh, 'C', 100e-9, xc, r(y + 3.81)); gnd(sh, xc, r(y + 7.62))
    # drivers
    coils1 = ['BAND_N', 'BCB_N', 'HFA_N', 'NOTCH_N', 'SAW_N', 'B6M_N', 'B4M_N', 'BFM_N']
    coils2 = ['VOR_N', 'AIR_N', 'MAR_N', 'LNA1_N', 'SAT_N', 'EXT_O1', 'EXT_O2', 'EXT_O3']
    for idx, (ins, outs, y) in enumerate(((ch1, coils1, 129.54), (ch2, coils2, 220.98))):
        n = {'9': 'GND', '10': '+5V'}
        for i in range(8):
            n[str(1 + i)] = ins[i]; n[str(18 - i)] = outs[i]
        sh.text('relay driver: TBD62083AFWG (or ULN2803ADWR), COM = +5V clamps the coils', 170, r(y - 17.78), 1.6)
        sh.part('Transistor_Array:ULN2803A', 'U', 'TBD62083AFWG', 190.5, y, 0,
                fp='Package_SO:SOIC-18W_7.5x11.6mm_P1.27mm', nets=n,
                fields={'MPN': 'TBD62083AFWG,EL', 'Alt': 'ULN2803ADWR'})
    sh.text('driver inputs: 10k pull-down each (expander pins power up as inputs with 100k pull-ups)', 170, 262, 1.27)
    for i, net in enumerate(ch1 + ch2):
        xr = r(238.76 + (i % 8) * 7.62); yr = r(101.6 if i < 8 else 193.04)
        sh.label(net, xr, r(yr - 3.81), 90); vpart(sh, 'R', '10k', xr, yr); gnd(sh, xr, r(yr + 3.81))
    # bulk for relays
    for i, (v, fp) in enumerate(((22e-6, FP_C1206), (100e-9, FP_C))):
        xc = r(238.76 + i * 7.62)
        sh.label('+5V', xc, 236.22, 90); vpart(sh, 'C', v, xc, 240.03, fp=fp); gnd(sh, xc, 243.84)
    # mounting holes
    sh.text('M3 MOUNTING HOLES (GND)', 300, 22, 2)
    for i in range(4):
        xh = r(304.8 + i * 12.7)
        sh.part('Mechanical:MountingHole_Pad', 'H', 'M3', xh, 38.1, 0,
                fp='MountingHole:MountingHole_3.2mm_M3_Pad_Via', nets={'1': 'GND'}, label_pins=False)
        gnd(sh, xh, 40.64)
    return sh

# ---------------------------------------------------------------------------
def write_project(sheets):
    # nets used on more than one sheet -> global labels
    where = defaultdict(set)
    for sh in sheets:
        for name, *_ in sh.labels: where[name].add(sh.name)
    global_nets = {n for n, s in where.items() if len(s) > 1}
    # nets with power symbols need no label: keep +5V/+3V3/GND as global labels too
    global_nets |= {'+5V', '+3V3', 'GND'}
    for sh in sheets:
        open(os.path.join(PRJ, sh.file), 'w').write(dump(sh.serialize(global_nets)) + '\n')
    # root
    root = [S('kicad_sch'), [S('version'), 20231120], [S('generator'), 'eeschema'], [S('generator_version'), '8.0'],
            [S('uuid'), ROOT_UUID], [S('paper'), 'A4'],
            [S('title_block'), [S('title'), 'Pheme-RX RF front-end'], [S('company'), 'Pheme-RX'], [S('rev'), 'draft'],
             [S('comment'), 1, 'HF: LPF 30 MHz + amp; VHF: HPF, FM notch, LNA, 8-way band-pass bank'],
             [S('comment'), 2, 'Control: I2C (FPGA pins 52/53) -> 2x PCA9555 -> 2x TBD62083 -> 16x G6K-2F-Y']],
            [S('lib_symbols')]]
    for i, sh in enumerate(sheets):
        x, y = 25.4 + (i % 2) * 101.6, 40.64 + (i // 2) * 50.8
        root.append([S('sheet'), [S('at'), x, y], [S('size'), 76.2, 25.4], [S('fields_autoplaced'), S('yes')],
                     [S('stroke'), [S('width'), 0.1524], [S('type'), S('solid')]],
                     [S('fill'), [S('color'), 0, 0, 0, 0.0]], [S('uuid'), sh.uuid],
                     [S('property'), 'Sheetname', sh.title, [S('at'), x, r(y - 0.7), 0],
                      [S('effects'), FONT, [S('justify'), S('left'), S('bottom')]]],
                     [S('property'), 'Sheetfile', sh.file, [S('at'), x, r(y + 26.0), 0],
                      [S('effects'), FONT, [S('justify'), S('left'), S('top')]]],
                     [S('instances'), [S('project'), NAME, [S('path'), f'/{ROOT_UUID}', [S('page'), str(i + 2)]]]]])
    root.append([S('sheet_instances'), [S('path'), '/', [S('page'), '1']]])
    open(os.path.join(PRJ, NAME + '.kicad_sch'), 'w').write(dump(root) + '\n')
    # project / lib tables
    pro = {"meta": {"filename": NAME + ".kicad_pro", "version": 1}, "board": {}, "schematic": {},
           "sheets": [[ROOT_UUID, "Root"]] + [[sh.uuid, sh.title] for sh in sheets], "text_variables": {}}
    pro_path = os.path.join(PRJ, NAME + '.kicad_pro')
    if not os.path.exists(pro_path):
        json.dump(pro, open(pro_path, 'w'), indent=2)
    open(os.path.join(PRJ, 'sym-lib-table'), 'w').write(
        '(sym_lib_table\n  (version 7)\n  (lib (name "rf_frontend")(type "KiCad")(uri "${KIPRJMOD}/rf_frontend.kicad_sym")(options "")(descr "Pheme-RX RF front-end"))\n)\n')
    open(os.path.join(PRJ, 'fp-lib-table'), 'w').write(
        '(fp_lib_table\n  (version 7)\n  (lib (name "rf_frontend")(type "KiCad")(uri "${KIPRJMOD}/rf_frontend.pretty")(options "")(descr "Pheme-RX RF front-end"))\n)\n')
    json.dump(ALLPARTS, open(os.path.join(HERE, 'parts.json'), 'w'), indent=1)

def main():
    make_symlib(); make_fplib()
    sheets = [sheet_input_hf(), sheet_vhf(), sheet_bank(), sheet_control()]
    write_project(sheets)
    print('parts:', len(ALLPARTS), {s.name: sum(1 for p in ALLPARTS if p['sheet'] == s.name) for s in sheets})

if __name__ == '__main__':
    main()
