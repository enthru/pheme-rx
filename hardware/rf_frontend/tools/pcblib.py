"""Helpers for gen_pcb.py: netlist reading, footprint loading, rectangle packing."""
import os, json, re
import pcbnew
import sexp

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
FPDIR = '/usr/share/kicad/footprints'

def mm(v):
    return pcbnew.FromMM(v)

def V(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))

def read_netlist(path):
    t = sexp.parse(open(path).read())
    comps = {}
    for c in sexp.findall(sexp.find(t, 'components'), 'comp'):
        ref = sexp.find(c, 'ref')[1]
        sp = sexp.find(c, 'sheetpath')
        props = {p[1][1]: p[2][1] for p in sexp.findall(c, 'property') if len(p) > 2}
        comps[ref] = dict(ref=ref, value=sexp.find(c, 'value')[1], fp=sexp.find(c, 'footprint')[1],
                          tstamps=sexp.find(sp, 'tstamps')[1], names=sexp.find(sp, 'names')[1],
                          uuid=sexp.find(c, 'tstamps')[1], props=props,
                          dnp='dnp' in props or any(isinstance(e, list) and e[0] == 'property' and e[1][1] == 'dnp' for e in c))
    nets = {}
    for n in sexp.findall(sexp.find(t, 'nets'), 'net'):
        name = sexp.find(n, 'name')[1]
        nets[name] = [(sexp.find(nd, 'ref')[1], sexp.find(nd, 'pin')[1]) for nd in sexp.findall(n, 'node')]
    return comps, nets

_fpcache = {}
def load_fp(fpid):
    lib, name = fpid.split(':')
    path = os.path.join(PRJ, lib + '.pretty') if lib == 'rf_frontend' else os.path.join(FPDIR, lib + '.pretty')
    f = pcbnew.FootprintLoad(path, name)     # fresh copy: copies of one footprint share pads
    f.SetFPID(pcbnew.LIB_ID(lib, name))
    return f

_crt = {}
def courtyard(fpid):
    """courtyard size (w, h) and centre offset (cx, cy) at rotation 0, in mm"""
    if fpid in _crt: return _crt[fpid]
    f = load_fp(fpid)
    c = f.GetCourtyard(pcbnew.F_CrtYd)
    bb = c.BBox() if c.OutlineCount() else f.GetBoundingBox(False)
    _crt[fpid] = (bb.GetWidth() / 1e6, bb.GetHeight() / 1e6,
                  (bb.GetCenter().x - f.GetPosition().x) / 1e6, (bb.GetCenter().y - f.GetPosition().y) / 1e6)
    return _crt[fpid]

class Packer:
    """axis-aligned rectangles (courtyards) on one side, collision test with a margin"""
    def __init__(self, margin=0.15):
        self.r = []
        self.m = margin

    def free(self, x0, y0, x1, y1):
        m = self.m
        for a in self.r:
            if x0 < a[2] + m and x1 > a[0] - m and y0 < a[3] + m and y1 > a[1] - m:
                return False
        return True

    def add(self, x0, y0, x1, y1):
        self.r.append((x0, y0, x1, y1))

    def bbox(self):
        return (min(a[0] for a in self.r), min(a[1] for a in self.r),
                max(a[2] for a in self.r), max(a[3] for a in self.r))
