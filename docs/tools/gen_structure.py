#!/usr/bin/env python3
"""Generate docs/structure.svg: the receiver's blocks and the signal path inside them.

Edit the boxes below when a processing stage changes, then re-run:
    python3 docs/tools/gen_structure.py
"""
import os

OUT = os.path.join(os.path.dirname(__file__), "..", "structure.svg")

W, H = 1500, 600
C_SIG, C_PAN, C_CH, C_CLK, C_CTL = "#1c7ed6", "#2b8a3e", "#c2255c", "#e03131", "#868e96"

svg = []
add = svg.append


def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def box(x, y, w, h, lines, fill="#ffffff", stroke="#495057", bold_first=True, size=12.5):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="{fill}" stroke="{stroke}" stroke-width="1.6"/>')
    n = len(lines)
    for i, t in enumerate(lines):
        ty = y + h / 2 + (i - (n - 1) / 2) * 15 + 4.5
        weight = "bold" if (i == 0 and bold_first) else "normal"
        fs = size if i == 0 else size - 1.5
        add(f'<text x="{x + w / 2}" y="{ty}" font-size="{fs}" font-weight="{weight}" text-anchor="middle" '
            f'fill="#212529">{esc(t)}</text>')


def arrow(points, colour, width=2.4, dash=False):
    d = "M" + " L".join(f"{x},{y}" for x, y in points)
    da = ' stroke-dasharray="6 4"' if dash else ""
    mk = {C_SIG: "a_sig", C_PAN: "a_pan", C_CH: "a_ch", C_CLK: "a_clk", C_CTL: "a_ctl"}[colour]
    add(f'<path d="{d}" fill="none" stroke="{colour}" stroke-width="{width}"{da} stroke-linejoin="round" '
        f'marker-end="url(#{mk})"/>')


def label(x, y, t, colour="#495057", size=11, anchor="middle"):
    add(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" fill="{colour}">{esc(t)}</text>')


def container(x, y, w, h, title, sub, fill, stroke):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="{fill}" stroke="{stroke}" stroke-width="2.2"/>')
    add(f'<text x="{x + 16}" y="{y + 26}" font-size="17" font-weight="bold" fill="{stroke}">{esc(title)}</text>')
    add(f'<text x="{x + 16}" y="{y + 44}" font-size="12" fill="{stroke}">{esc(sub)}</text>')


add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="DejaVu Sans, Arial, sans-serif">')
add('<defs>')
for name, c in (("a_sig", C_SIG), ("a_pan", C_PAN), ("a_ch", C_CH), ("a_clk", C_CLK), ("a_ctl", C_CTL)):
    add(f'<marker id="{name}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
        f'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{c}"/></marker>')
add('</defs>')
add('<rect width="100%" height="100%" fill="#ffffff"/>')
add('<text x="20" y="30" font-size="22" font-weight="bold" fill="#212529">Pheme-RX — structure / структура</text>')

# ---------------- analog front end ----------------
EX, EW = 20, 150
box(EX, 70, EW, 40, ["Antenna"], fill="#f8f9fa")
box(EX, 150, EW, 46, ["LPF 30 MHz", "7th order"], fill="#f8f9fa")
box(EX, 236, EW, 70, ["AD9226", "ADC 12 bit", "61.44 MS/s"], fill="#e7f5ff", stroke="#1c7ed6")
box(EX, 420, EW, 56, ["Oscillator", "61.44 MHz, ~1 ps"], fill="#fff5f5", stroke="#e03131")
arrow([(EX + EW / 2, 110), (EX + EW / 2, 148)], C_SIG)
arrow([(EX + EW / 2, 196), (EX + EW / 2, 234)], C_SIG)
arrow([(EX + EW / 2, 420), (EX + EW / 2, 308)], C_CLK)
label(EX + EW / 2 + 8, 370, "CLK", C_CLK, anchor="start")

# ---------------- FPGA ----------------
FX, FY, FW, FH = 200, 50, 560, 520
container(FX, FY, FW, FH, "Tang Nano 20K", "FPGA GW2AR-18, clocked at 61.44 MHz", "#f8f9fa", "#343a40")
PY, CY, BH = 150, 360, 58          # panorama and channel rows
NBX, NBW = 215, 92
box(NBX, 238, NBW, 66, ["NB", "impulse", "blanker"], fill="#fff9db", stroke="#f08c00")
arrow([(EX + EW, 271), (NBX - 2, 271)], C_SIG, width=3)
label((EX + EW + NBX) / 2, 262, "12 bit", C_SIG)
arrow([(EX + EW, 448), (FX + 30, 448)], C_CLK)
label(FX + 36, 452, "pin 56: clocks the whole FPGA", C_CLK, anchor="start")

xs = [330, 440, 550, 660]
pan = [["NCO × mixer", "centre → 0 Hz"], ["CIC ÷64…1024", "5th order"], ["CFIR ÷2", "63 taps"], ["FIFO", "4096 words"]]
ch = [["NCO × mixer", "dial → 0 Hz"], ["CIC ÷1280", "→ 48 kS/s"], ["Channel FIR", "127 taps"], ["FIFO", "2048 words"]]
for row, y, c, fill in ((pan, PY, C_PAN, "#ebfbee"), (ch, CY, C_CH, "#fff0f6")):
    for i, (x, lines) in enumerate(zip(xs, row)):
        box(x, y, 92, BH, lines, fill=fill, stroke=c, size=12)
        if i:
            arrow([(xs[i - 1] + 92, y + BH / 2), (x - 2, y + BH / 2)], c)
arrow([(NBX + NBW, 258), (318, 258), (318, PY + BH / 2), (xs[0] - 2, PY + BH / 2)], C_PAN)
arrow([(NBX + NBW, 284), (318, 284), (318, CY + BH / 2), (xs[0] - 2, CY + BH / 2)], C_CH)
label(xs[2] + 46, PY - 10, "panorama: 480…30 kS/s", C_PAN)
label(xs[2] + 46, CY - 10, "channel: 48 kS/s, {wide, filtered}", C_CH)
arrow([(xs[2] + 46, CY + BH + 46), (xs[2] + 46, CY + BH + 4)], C_CTL, dash=True)
label(xs[2] + 46, CY + BH + 62, "taps from the ESP32 (mode, bandwidth)", C_CTL)

# ---------------- quad SPI ----------------
SX, SW_ = 776, 40
add(f'<rect x="{SX}" y="{PY - 10}" width="{SW_}" height="{CY + BH - PY + 20}" rx="6" fill="#f1f3f5" stroke="#495057"/>')
add(f'<text x="{SX + SW_ / 2 + 5}" y="{(PY + CY + BH) / 2}" font-size="13" font-weight="bold" text-anchor="middle" '
    f'fill="#212529" transform="rotate(-90 {SX + SW_ / 2 + 5} {(PY + CY + BH) / 2})">quad SPI 10 MHz, up to ≈ 28 Mbit/s</text>')
arrow([(xs[3] + 92, PY + BH / 2), (SX - 2, PY + BH / 2)], C_PAN)
arrow([(xs[3] + 92, CY + BH / 2), (SX - 2, CY + BH / 2)], C_CH)

# ---------------- ESP32 ----------------
GX, GY, GW, GH = 832, 50, 648, 520
container(GX, GY, GW, GH, "JC4827W543", "ESP32-S3, 2 cores, 240 MHz", "#f8f9fa", "#2b8a3e")
arrow([(SX + SW_, PY + BH / 2), (852, PY + BH / 2)], C_PAN)
arrow([(SX + SW_, CY + BH / 2), (852, CY + BH / 2)], C_CH)
# panorama row
box(854, PY, 110, BH, ["FFT 1024", "Hann window"], fill="#ebfbee", stroke=C_PAN, size=12)
box(990, PY, 150, BH, ["Spectrum +", "waterfall"], fill="#ebfbee", stroke=C_PAN, size=12)
box(1166, PY, 140, BH, ["LCD 480×272", "touch GT911"], fill="#f1f3f5", stroke="#495057", size=12)
box(1332, PY, 130, BH, ["Encoder", "(optional)"], fill="#f1f3f5", stroke="#495057", size=12)
arrow([(964, PY + BH / 2), (988, PY + BH / 2)], C_PAN)
arrow([(1140, PY + BH / 2), (1164, PY + BH / 2)], C_PAN)
label(1236, PY + BH + 20, "UI: tuning, menus", C_CTL)
# channel row
cx = [854, 952, 1062, 1146, 1222, 1300]
cw = [84, 96, 70, 62, 64, 62]
cl = [["AR", "blanker"], ["Demod", "AM SAM SSB", "CW NFM"], ["Notch"], ["NR"], ["AGC"], ["I2S"]]
for i in range(len(cx)):
    box(cx[i], CY, cw[i], BH, cl[i], fill="#fff0f6", stroke=C_CH, size=12)
    if i:
        arrow([(cx[i - 1] + cw[i - 1], CY + BH / 2), (cx[i] - 2, CY + BH / 2)], C_CH)
box(1380, CY - 6, 86, BH + 12, ["NS4168", "amp", "→ speaker"], fill="#f1f3f5", stroke="#495057", size=12)
arrow([(1362, CY + BH / 2), (1378, CY + BH / 2)], C_CH)
label(1150, CY - 10, "volume, mute", C_CTL)
# side outputs of the channel
TY = 470
box(854, TY, 120, 52, ["FT8 decoder", "→ screen"], fill="#fff9db", stroke="#f08c00", size=12)
box(990, TY, 150, 52, ["microSD recording", "I/Q · audio"], fill="#fff9db", stroke="#f08c00", size=12)
box(1156, TY, 150, 52, ["USB: audio or I/Q", "+ CAT (TS-2000)"], fill="#fff9db", stroke="#f08c00", size=12)
box(1322, TY, 140, 52, ["Wi-Fi", "NTP time"], fill="#f1f3f5", stroke="#495057", size=12)
arrow([(940, CY + BH), (940, 440), (914, 440), (914, TY - 2)], C_CH, width=1.8)
arrow([(940, 440), (1065, 440), (1065, TY - 2)], C_CH, width=1.8)
arrow([(1065, 440), (1231, 440), (1231, TY - 2)], C_CH, width=1.8)
label(1300, 436, "I/Q 48 kS/s; audio after AGC", C_CH, anchor="start", size=10.5)

# ---------------- legend ----------------
ly = H - 12
x = 20
for c, t in ((C_SIG, "RF / ADC data"), (C_PAN, "panorama stream"), (C_CH, "channel stream"),
             (C_CLK, "61.44 MHz clock"), (C_CTL, "control")):
    add(f'<line x1="{x}" y1="{ly - 4}" x2="{x + 30}" y2="{ly - 4}" stroke="{c}" stroke-width="4"/>')
    label(x + 38, ly, t, "#212529", 12, "start")
    x += 38 + int(len(t) * 7.2) + 26

add('</svg>')
with open(OUT, "w") as f:
    f.write("\n".join(svg))
print("wrote", os.path.normpath(OUT))
