"""Minimal KiCad s-expression reader/writer and symbol-library helpers."""
import re, os, copy

KICAD_SYM = '/usr/share/kicad/symbols'
KICAD_FP = '/usr/share/kicad/footprints'

class Sym(str):
    """bare atom (not quoted)"""

def parse(text):
    tok = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))', re.S)
    pos = 0; stack = [[]]
    while True:
        m = tok.match(text, pos)
        if not m or m.end() == pos:
            break
        pos = m.end()
        if m.group(1): stack.append([])
        elif m.group(2):
            lst = stack.pop(); stack[-1].append(lst)
        elif m.group(3) is not None:
            stack[-1].append(re.sub(r'\\(.)', lambda mm: '\n' if mm.group(1) == 'n' else mm.group(1), m.group(3)))
        else:
            stack[-1].append(Sym(m.group(4)))
    return stack[0][0] if len(stack[0]) == 1 else stack[0]

def q(s):
    s = str(s).replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n')
    return '"' + s + '"'

def dump(x, ind=0):
    if isinstance(x, list):
        if not x: return '()'
        simple = all(not isinstance(e, list) for e in x)
        if simple:
            return '(' + ' '.join(dump(e) for e in x) + ')'
        out = '(' + dump(x[0])
        for e in x[1:]:
            if isinstance(e, list):
                out += '\n' + '\t' * (ind + 1) + dump(e, ind + 1)
            else:
                out += ' ' + dump(e)
        return out + '\n' + '\t' * ind + ')'
    if isinstance(x, Sym): return str(x)
    if isinstance(x, (int, float)):
        return ('%g' % x) if isinstance(x, float) else str(x)
    return q(x)

def find(lst, key):
    for e in lst:
        if isinstance(e, list) and e and e[0] == key: return e
    return None

def findall(lst, key):
    return [e for e in lst if isinstance(e, list) and e and e[0] == key]

_libcache = {}
def lib(name, path=None):
    if name not in _libcache:
        p = path or os.path.join(KICAD_SYM, name + '.kicad_sym')
        _libcache[name] = parse(open(p).read())
    return _libcache[name]

def raw_symbol(libname, name, path=None):
    L = lib(libname, path)
    for s in findall(L, 'symbol'):
        if s[1] == name: return s
    raise KeyError(f'{libname}:{name}')

def flat_symbol(libname, name, path=None):
    """symbol with 'extends' resolved, renamed to lib:name for lib_symbols."""
    s = copy.deepcopy(raw_symbol(libname, name, path))
    ext = find(s, 'extends')
    if ext:
        parent = flat_symbol(libname, ext[1], path)
        pname = parent[1].split(':', 1)[1]
        out = [Sym('symbol'), f'{libname}:{name}']
        props = findall(s, 'property')
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == 'property':
                continue
            if isinstance(e, list) and e[0] == 'symbol':
                e = copy.deepcopy(e)
                e[1] = e[1].replace(pname, name, 1)
            out.append(e)
        # properties first (after pin flags)
        idx = 2
        while idx < len(out) and isinstance(out[idx], list) and out[idx][0] in ('exclude_from_sim', 'in_bom', 'on_board', 'pin_numbers', 'pin_names', 'power', 'in_pos_files', 'duplicate_pin_numbers_are_jumpers'):
            idx += 1
        for p in reversed(props):
            out.insert(idx, p)
        return out
    s[1] = f'{libname}:{name}'
    return s

def pins(sym):
    """list of dict(number,name,x,y,angle,length,type) of a flat symbol (unit 1 + common)."""
    out = []
    def walk(node, unit):
        for e in node:
            if isinstance(e, list) and e and e[0] == 'symbol':
                m = re.search(r'_(\d+)_(\d+)$', e[1])
                walk(e, int(m.group(1)) if m else unit)
            elif isinstance(e, list) and e and e[0] == 'pin':
                at = find(e, 'at'); ln = find(e, 'length')
                out.append(dict(type=str(e[1]), x=float(at[1]), y=float(at[2]),
                                angle=float(at[3]) if len(at) > 3 else 0.0,
                                length=float(ln[1]), name=find(e, 'name')[1],
                                number=find(e, 'number')[1], unit=unit))
    walk(sym, 0)
    return out

def prop(sym, key):
    for p in findall(sym, 'property'):
        if p[1] == key: return p[2]
    return None
