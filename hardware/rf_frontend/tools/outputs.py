#!/usr/bin/env python3
"""Manufacturing and documentation outputs of the routed board.

python3 outputs.py  ->  ../fab/ (gerbers zip, drill, BOM, positions, assembly PDF), ../img/ (renders)
"""
import os, shutil, subprocess, zipfile
from pcblib import PRJ

PCB = os.path.join(PRJ, 'rf_frontend.kicad_pcb')
SCH = os.path.join(PRJ, 'rf_frontend.kicad_sch')
FAB = os.path.join(PRJ, 'fab')
IMG = os.path.join(PRJ, 'img')

def run(*a):
    r = subprocess.run(['kicad-cli'] + list(a), capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stdout + r.stderr)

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
    run('sch', 'export', 'bom', '-o', os.path.join(FAB, 'bom.csv'),
        '--fields', 'Reference,Value,Footprint,${QUANTITY},${DNP},MPN,Dielectric,Note,Alt',
        '--labels', 'Refs,Value,Footprint,Qty,DNP,MPN,Dielectric,Note,Alt',
        '--group-by', 'Value,Footprint,${DNP}', '--ref-range-delimiter', '', SCH)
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
