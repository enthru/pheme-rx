#!/usr/bin/env python3
"""Net classes, ground planes and autorouting (freerouting) of the placed board.

python3 route.py [passes]     (gen_pcb.py first)
Needs FREEROUTING=/path/freerouting.jar and JAVA=/path/java (Java 25+).
RF nets are routed on the outer layers only, over the solid ground of In1 / In2.
"""
import json, os, re, subprocess, sys
import pcbnew
from pcblib import mm, PRJ, HERE

PCB = os.path.join(PRJ, 'rf_frontend.kicad_pcb')
CLASSES = {   # name: (track, clearance)
    'Default': (0.25, 0.15),
    'RF': (0.36, 0.2),
    'PWR': (0.5, 0.2),
}

def rf_and_power_nets(board):
    parts = {p['ref']: p for p in json.load(open(os.path.join(HERE, 'parts.json')))}
    bias_roles = {'rbias', 'dec', 'fb', 'q', 'rg'}
    rf, bias = set(), set()
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        p = parts.get(ref)
        if p is None: continue
        t = p['tag']; blk = p['blk'] or ''
        is_rf = ('el' in t or t.get('role') in ('dc', 'mmic') or blk.startswith('k_') or blk in ('in', 'out', 'att')
                 or ref in ('J1', 'J2'))
        is_bias = t.get('role') in bias_roles or (t.get('role') == 'choke' and t.get('n') == 1)
        for pad in fp.Pads():
            n = pad.GetNetname()
            if not n: continue
            if is_bias: bias.add(n)
            elif is_rf: rf.add(n)
    power = {'+5V', '+3V3'} | {n for n in bias if n.endswith(('_VB', '_SW'))}
    rf -= {'GND', '+5V', '+3V3'} | bias | {n for n in rf if n.endswith('_N') or 'PE_' in n}
    return rf, power

def setup(board):
    board.SetCopperLayerCount(4)
    board.SetLayerType(pcbnew.In1_Cu, pcbnew.LT_POWER)
    board.SetLayerType(pcbnew.In2_Cu, pcbnew.LT_SIGNAL)
    ds = board.GetDesignSettings()
    ds.m_MinClearance = mm(0.15)
    ds.m_TrackMinWidth = mm(0.15)
    ds.m_ViasMinSize = mm(0.5)
    ds.m_MinThroughDrill = mm(0.3)
    ds.m_CopperEdgeClearance = mm(0.3)
    ns = ds.m_NetSettings
    for name, (w, c) in CLASSES.items():
        nc = ns.GetDefaultNetclass() if name == 'Default' else pcbnew.NETCLASS(name)
        nc.SetTrackWidth(mm(w)); nc.SetClearance(mm(c))
        nc.SetViaDiameter(mm(0.6)); nc.SetViaDrill(mm(0.3))
        if name != 'Default':
            ns.SetNetclass(name, nc)
    rf, power = rf_and_power_nets(board)
    ns.ClearNetclassPatternAssignments()
    for n in sorted(rf):
        ns.SetNetclassPatternAssignment(n, 'RF')
    for n in sorted(power):
        ns.SetNetclassPatternAssignment(n, 'PWR')
    for net in board.GetNetsByName().values():
        n = net.GetNetname()
        if n in rf: net.SetNetClass(ns.GetNetClassByName('RF'))
        elif n in power: net.SetNetClass(ns.GetNetClassByName('PWR'))
    return rf, power

def plane(board, layer, prio=0, net='GND', clearance=0.25):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNetCode(board.GetNetsByName()[net].GetNetCode())
    o = z.Outline()
    o.NewOutline()
    for x, y in ((0, 0), (80, 0), (80, 65), (0, 65)):
        o.Append(mm(100 + x), mm(50 + y))
    z.SetLocalClearance(mm(clearance))
    z.SetMinThickness(mm(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    z.SetAssignedPriority(prio)
    z.SetIsFilled(False)
    board.Add(z)
    return z

def patch_dsn(path, rf):
    """RF class: outer layers only"""
    s = open(path).read()
    m = re.search(r'\(class "?RF"?', s)
    if m:
        i = s.index('(circuit', m.start())
        s = s[:i + len('(circuit')] + '\n          (use_layer F.Cu B.Cu)' + s[i + len('(circuit'):]
    open(path, 'w').write(s)

def project_netclasses(rf, power):
    pro = os.path.join(PRJ, 'rf_frontend.kicad_pro')
    d = json.load(open(pro))
    cls = []
    for name, (w, c) in CLASSES.items():
        cls.append({'name': name, 'track_width': w, 'clearance': c, 'via_diameter': 0.6, 'via_drill': 0.3,
                    'diff_pair_width': 0.2, 'diff_pair_gap': 0.25, 'microvia_diameter': 0.3, 'microvia_drill': 0.1,
                    'wire_width': 6, 'bus_width': 12, 'line_style': 0, 'pcb_color': 'rgba(0, 0, 0, 0.000)',
                    'schematic_color': 'rgba(0, 0, 0, 0.000)', 'priority': 2147483647 if name == 'Default' else 0})
    d['net_settings'] = {'classes': cls, 'meta': {'version': 4},
                         'netclass_patterns': [{'netclass': 'RF', 'pattern': n} for n in sorted(rf)] +
                                              [{'netclass': 'PWR', 'pattern': n} for n in sorted(power)]}
    json.dump(d, open(pro, 'w'), indent=2)

def main():
    passes = sys.argv[1] if len(sys.argv) > 1 else '60'
    board = pcbnew.LoadBoard(PCB)
    rf, power = setup(board)
    print(len(rf), 'RF nets,', len(power), 'power nets')
    for z in list(board.Zones()):
        board.Remove(z)
    plane(board, pcbnew.In1_Cu)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    dsn = os.path.join(PRJ, 'tools', 'route.dsn'); ses = dsn[:-3] + 'ses'
    pcbnew.ExportSpecctraDSN(board, dsn)
    patch_dsn(dsn, rf)
    java = os.environ.get('JAVA', 'java'); jar = os.environ['FREEROUTING']
    subprocess.run([java, '-jar', jar, '-de', dsn, '-do', ses, '-mp', passes, '-mt', '6', '-l', 'en',
                    '--gui.enabled=false'], check=True)
    pcbnew.ImportSpecctraSES(board, ses)
    plane(board, pcbnew.In2_Cu, 0)
    plane(board, pcbnew.F_Cu, 0)
    plane(board, pcbnew.B_Cu, 0)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(PCB, board)
    project_netclasses(rf, power)
    print('routed and saved', PCB)

if __name__ == '__main__':
    main()
