#!/usr/bin/env python3
"""Generate docs/wiring.svg: AD9226 <-> Tang Nano 20K <-> Guition JC4827W543.

Edit the CONNECTIONS table below when a wire moves, then re-run:
    python3 docs/tools/gen_wiring.py
"""
import os

OUT = os.path.join(os.path.dirname(__file__), "..", "wiring.svg")

# Physical header order of the Tang Nano 20K, top (USB end) to bottom.
TANG_LEFT = ["73", "74", "75", "85", "77", "15", "16", "27", "28", "25", "26", "29", "30", "31",
             "17", "20", "19", "18", "3V3", "GND"]
TANG_RIGHT = ["5V", "GND", "76", "80", "42", "41", "56", "54", "51", "48", "55", "49", "86", "79",
              "GND", "3V3", "72", "71", "53", "52"]
# board-level meaning of header pins we must not forget
TANG_NOTES = {"15": "LED0", "16": "LED1", "17": "LED2", "20": "LED5", "19": "LED4", "18": "LED3",
              "85": "SD", "80": "SD", "49": "LCD_BL", "79": "WS2812", "51": "PA_EN", "56": "AMP",
              "54": "AMP", "55": "AMP", "53": "EDID", "52": "EDID"}

ADC_PINS = ["+5V", "CLK", "D11", "D10", "D9", "D8", "D7", "D6", "D5", "D4", "D3", "D2", "D1",
            "D0", "OTR", "GND"]

C_DATA, C_CLK, C_OTR, C_SPI, C_DRDY, C_PWR, C_GND, C_SPK = (
    "#2f7ed8", "#e03131", "#f08c00", "#2b8a3e", "#9c36b5", "#a61e4d", "#343a40", "#0c8599")

# (from, to, colour, label)   from/to = ("adc"|"esp", pin) or ("L"|"R", tang pin)
CONNECTIONS = [
    (("adc", "D11"), ("L", "73"), C_DATA, "D11 (MSB)"),
    (("adc", "D10"), ("L", "74"), C_DATA, "D10"),
    (("adc", "D9"), ("L", "75"), C_DATA, "D9"),
    (("adc", "D8"), ("L", "85"), C_DATA, "D8"),
    (("adc", "D7"), ("L", "77"), C_DATA, "D7"),
    (("adc", "D6"), ("L", "27"), C_DATA, "D6"),
    (("adc", "D5"), ("L", "28"), C_DATA, "D5"),
    (("adc", "D4"), ("L", "25"), C_DATA, "D4"),
    (("adc", "D3"), ("L", "26"), C_DATA, "D3"),
    (("adc", "D2"), ("L", "29"), C_DATA, "D2"),
    (("adc", "D1"), ("L", "30"), C_DATA, "D1"),
    (("adc", "D0"), ("L", "31"), C_DATA, "D0 (LSB)"),
    (("adc", "GND"), ("L", "GND"), C_GND, "GND"),
    (("adc", "CLK"), ("R", "56"), C_CLK, "61.44 MHz osc"),
    (("adc", "OTR"), ("R", "80"), C_OTR, "OTR"),
    (("adc", "+5V"), ("R", "5V"), C_PWR, "+5V"),
    (("R", "76"), ("esp", "GPIO9"), C_SPI, "SCK"),
    (("R", "42"), ("esp", "GPIO6"), C_SPI, "IO0 / MOSI"),
    (("R", "41"), ("esp", "GPIO7"), C_SPI, "IO1 / MISO"),
    (("R", "48"), ("esp", "GPIO15"), C_SPI, "IO2"),
    (("R", "71"), ("esp", "GPIO16"), C_SPI, "IO3"),
    (("R", "86"), ("esp", "GPIO44"), C_SPI, "CS"),
    (("R", "72"), ("esp", "GPIO14"), C_DRDY, "DRDY"),
    (("R", "GND"), ("esp", "GND"), C_GND, "GND"),
    (("R", "5V"), ("esp", "5V"), C_PWR, "5V (for battery power)"),
]

# ---------------- geometry ----------------
W, H = 1240, 1060
PITCH = 30
TANG_X, TANG_Y, TANG_W = 470, 170, 300
HDR_Y0 = TANG_Y + 60
LX, RX = TANG_X + 22, TANG_X + TANG_W - 22
ADC_X, ADC_Y, ADC_W = 60, 230, 150
ESP_X, ESP_W = 1010, 170


def tang_pin(side, name, nth=0):
    col = TANG_LEFT if side == "L" else TANG_RIGHT
    idx = [i for i, p in enumerate(col) if p == name][nth]
    return (LX if side == "L" else RX), HDR_Y0 + idx * PITCH


def adc_pin(name):
    i = ADC_PINS.index(name)
    return ADC_X + ADC_W, ADC_Y + 50 + i * PITCH


# each ESP32 pin is drawn level with the Tang Nano pin it connects to: straight wires
ESP_ROWS = {}
for _a, _b, _c, _l in CONNECTIONS:
    if _b[0] == "esp":
        ESP_ROWS[_b[1]] = tang_pin(_a[0], _a[1])[1]
ESP_PINS = sorted(ESP_ROWS, key=ESP_ROWS.get)
ESP_Y = min(ESP_ROWS.values()) - 60
ESP_H = max(ESP_ROWS.values()) - ESP_Y + 50


def esp_pin(name):
    return ESP_X, ESP_ROWS[name]


svg = []
add = svg.append
add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
    'font-family="DejaVu Sans, Arial, sans-serif">')
add('<rect width="100%" height="100%" fill="#ffffff"/>')
add('<text x="30" y="40" font-size="24" font-weight="bold" fill="#212529">'
    'Pheme-RX — wiring / схема подключения</text>')
add('<text x="30" y="66" font-size="14" fill="#495057">AD9226 module → Tang Nano 20K → Guition '
    'JC4827W543 (ESP32-S3). All signals 3.3 V. Header pins shown in physical order (USB connector on top).</text>')

# ---- Tang Nano board ----
add(f'<rect x="{TANG_X}" y="{TANG_Y}" width="{TANG_W}" height="{len(TANG_LEFT) * PITCH + 90}" rx="14" '
    'fill="#1b1e23" stroke="#000" stroke-width="2"/>')
add(f'<rect x="{TANG_X + TANG_W / 2 - 34}" y="{TANG_Y - 18}" width="68" height="34" rx="6" fill="#adb5bd" '
    'stroke="#495057"/>')
add(f'<text x="{TANG_X + TANG_W / 2}" y="{TANG_Y + 4}" font-size="11" text-anchor="middle" fill="#212529">USB-C</text>')
add(f'<text x="{TANG_X + TANG_W / 2}" y="{TANG_Y + 40}" font-size="18" font-weight="bold" text-anchor="middle" '
    'fill="#f8f9fa">Tang Nano 20K</text>')
add(f'<rect x="{TANG_X + 95}" y="{HDR_Y0 + 140}" width="110" height="110" rx="6" fill="#343a40" stroke="#868e96"/>')
add(f'<text x="{TANG_X + 150}" y="{HDR_Y0 + 192}" font-size="13" text-anchor="middle" fill="#ced4da">GW2AR-18</text>')
add(f'<text x="{TANG_X + 150}" y="{HDR_Y0 + 210}" font-size="11" text-anchor="middle" fill="#adb5bd">61.44 MHz ext</text>')

used_l = {c[1][1] for c in CONNECTIONS if c[1][0] == "L"} | {c[0][1] for c in CONNECTIONS if c[0][0] == "L"}
used_r = {c[1][1] for c in CONNECTIONS if c[1][0] == "R"} | {c[0][1] for c in CONNECTIONS if c[0][0] == "R"}
for side, col, used in (("L", TANG_LEFT, used_l), ("R", TANG_RIGHT, used_r)):
    for i, p in enumerate(col):
        x, y = (LX if side == "L" else RX), HDR_Y0 + i * PITCH
        on = p in used
        fill = "#ffd43b" if on else "#495057"
        add(f'<circle cx="{x}" cy="{y}" r="8" fill="{fill}" stroke="#000"/>')
        tx = x + 16 if side == "L" else x - 16
        anchor = "start" if side == "L" else "end"
        colour = "#f8f9fa" if on else "#868e96"
        add(f'<text x="{tx}" y="{y + 5}" font-size="14" font-weight="{"bold" if on else "normal"}" '
            f'text-anchor="{anchor}" fill="{colour}">{p}</text>')
        if p in TANG_NOTES:
            nx = x + 52 if side == "L" else x - 52
            add(f'<text x="{nx}" y="{y + 4}" font-size="10" text-anchor="{anchor}" fill="#74c0fc">{TANG_NOTES[p]}</text>')

# ---- AD9226 module ----
add(f'<rect x="{ADC_X}" y="{ADC_Y}" width="{ADC_W}" height="{len(ADC_PINS) * PITCH + 60}" rx="10" '
    'fill="#e7f5ff" stroke="#1c7ed6" stroke-width="2"/>')
add(f'<text x="{ADC_X + ADC_W / 2}" y="{ADC_Y + 28}" font-size="17" font-weight="bold" text-anchor="middle" '
    'fill="#1864ab">AD9226</text>')
add(f'<text x="{ADC_X + ADC_W / 2}" y="{ADC_Y + len(ADC_PINS) * PITCH + 48}" font-size="11" text-anchor="middle" '
    'fill="#1864ab">SMA ← LPF 30 MHz ← ANT</text>')
for p in ADC_PINS:
    x, y = adc_pin(p)
    add(f'<circle cx="{x}" cy="{y}" r="6" fill="#1c7ed6"/>')
    add(f'<text x="{x - 12}" y="{y + 5}" font-size="14" text-anchor="end" fill="#1864ab">{p}</text>')

# ---- ESP32 board ----
add(f'<rect x="{ESP_X}" y="{ESP_Y}" width="{ESP_W}" height="{ESP_H}" rx="10" '
    'fill="#ebfbee" stroke="#2f9e44" stroke-width="2"/>')
add(f'<text x="{ESP_X + ESP_W / 2}" y="{ESP_Y + 24}" font-size="15" font-weight="bold" text-anchor="middle" '
    'fill="#2b8a3e">JC4827W543</text>')
add(f'<text x="{ESP_X + ESP_W / 2}" y="{ESP_Y + 40}" font-size="11" text-anchor="middle" fill="#2b8a3e">ESP32-S3</text>')
for p in ESP_PINS:
    x, y = esp_pin(p)
    add(f'<circle cx="{x}" cy="{y}" r="6" fill="#2f9e44"/>')
    add(f'<text x="{x + 12}" y="{y + 5}" font-size="14" fill="#2b8a3e">{p}</text>')
add(f'<text x="{ESP_X + ESP_W / 2}" y="{ESP_Y + ESP_H - 12}" font-size="11" text-anchor="middle" '
    'fill="#2b8a3e">SPI3, quad, 10 MHz</text>')

# ---- speaker: on the display board's own amplifier connector ----
SPK_Y = ESP_Y + ESP_H + 30                    # the connector, under the board
SPK_CX, SPK_CY = ESP_X + ESP_W / 2, SPK_Y + 140
add(f'<rect x="{ESP_X}" y="{SPK_Y}" width="{ESP_W}" height="58" rx="8" fill="#ebfbee" stroke="#2f9e44" '
    'stroke-width="2"/>')
add(f'<text x="{SPK_CX}" y="{SPK_Y + 20}" font-size="12" font-weight="bold" text-anchor="middle" '
    'fill="#2b8a3e">speaker connector</text>')
add(f'<text x="{SPK_CX}" y="{SPK_Y + 36}" font-size="10" text-anchor="middle" fill="#2b8a3e">on-board I2S amp</text>')
add(f'<text x="{SPK_CX}" y="{SPK_Y + 50}" font-size="10" text-anchor="middle" fill="#2b8a3e">'
    'BCLK 42 · LRCK 2 · DOUT 41</text>')
for k, (lab, dx) in enumerate((("+", -22), ("−", 22))):
    x = SPK_CX + dx
    add(f'<circle cx="{x}" cy="{SPK_Y + 58}" r="6" fill="#2f9e44"/>')
    add(f'<path d="M{x},{SPK_Y + 64} L{x},{SPK_CY - 40}" stroke="{C_SPK}" stroke-width="3" fill="none"/>')
    add(f'<text x="{x + (8 if dx > 0 else -8)}" y="{SPK_Y + 90}" font-size="13" font-weight="bold" '
        f'text-anchor="{"start" if dx > 0 else "end"}" fill="{C_SPK}">SPK{lab}</text>')
# optional amplifier-enable mod: GPIO43 -> U4 CTRL, 47k from CTRL to GND
AX = ESP_X + 22
add(f'<circle cx="{AX}" cy="{ESP_Y + ESP_H}" r="6" fill="#2f9e44"/>')
add(f'<path d="M{AX},{ESP_Y + ESP_H + 6} L{AX},{SPK_Y}" stroke="{C_SPK}" stroke-width="3" '
    'stroke-dasharray="7 5" fill="none"/>')
add(f'<text x="{AX - 12}" y="{ESP_Y + ESP_H + 14}" font-size="11.5" font-weight="bold" text-anchor="end" '
    f'fill="{C_SPK}">optional: GPIO43 → amp CTRL (U4 pin 1)</text>')
add(f'<text x="{AX - 12}" y="{ESP_Y + ESP_H + 29}" font-size="11.5" font-weight="bold" text-anchor="end" '
    f'fill="{C_SPK}">+ 47 kΩ from U4 pin 1 to GND</text>')
# loudspeaker symbol: magnet box + cone
bx, by = SPK_CX - 30, SPK_CY - 40
add(f'<rect x="{bx}" y="{by}" width="60" height="22" fill="#dee2e6" stroke="#343a40" stroke-width="2"/>')
add(f'<path d="M{bx},{by + 22} L{bx - 22},{by + 62} L{bx + 82},{by + 62} L{bx + 60},{by + 22} Z" '
    'fill="#f1f3f5" stroke="#343a40" stroke-width="2"/>')
add(f'<text x="{SPK_CX}" y="{by + 82}" font-size="13" text-anchor="middle" fill="#212529">4–8 Ω, ≥ 1 W</text>')
add(f'<text x="{SPK_CX}" y="{by + 98}" font-size="11" text-anchor="middle" fill="#495057">no wire to GND</text>')


# ---- wires ----
def endpoint(e, nth=0):
    kind, name = e
    if kind == "adc":
        return adc_pin(name)
    if kind == "esp":
        return esp_pin(name)
    return tang_pin(kind, name, nth)


over_top = 0      # wires that go from the ADC over the board to the right header
ADC_BOTTOM = ADC_Y + len(ADC_PINS) * PITCH + 60
for (a, b, colour, label) in CONNECTIONS:
    x1, y1 = endpoint(a)
    x2, y2 = endpoint(b)
    label_xy = None
    if a[0] == "adc" and b[0] == "L":
        mx = (x1 + x2) / 2
        d = f"M{x1},{y1} C{mx},{y1} {mx},{y2} {x2 - 8},{y2}"
    elif a[0] == "adc" and b[0] == "R":
        top = TANG_Y - 40 - over_top * 22
        outx = RX + 60 + over_top * 14
        if ADC_PINS.index(a[1]) > 1:
            # pin low on the module: go round the module on the left, then over the board
            lx = ADC_X - 20 - over_top * 12
            d = (f"M{x1},{y1} L{x1 + 14},{y1} L{x1 + 14},{ADC_BOTTOM + 14 + over_top * 10} "
                 f"L{lx},{ADC_BOTTOM + 14 + over_top * 10} L{lx},{top} L{outx},{top} L{outx},{y2} L{x2 + 8},{y2}")
        else:
            up = x1 + 24 + over_top * 12
            d = f"M{x1},{y1} L{up},{y1} L{up},{top} L{outx},{top} L{outx},{y2} L{x2 + 8},{y2}"
        label_xy = (TANG_X + 40 + over_top * 90, top - 5)
        over_top += 1
    else:
        d = f"M{x1 + 8},{y1} L{x2},{y2}"
        label_xy = (x1 + 110 if "5V" in label else x1 + 40, y1 - 6)
    dash = ' stroke-dasharray="7 5"' if "optional" in label else ""
    add(f'<path d="{d}" fill="none" stroke="{colour}" stroke-width="3"{dash} stroke-linejoin="round" '
        'stroke-linecap="round" opacity="0.9"/>')
    if label_xy:
        add(f'<text x="{label_xy[0]}" y="{label_xy[1]}" font-size="12" font-weight="bold" fill="{colour}">{label}</text>')

# ---- legend & notes ----
ly = TANG_Y + len(TANG_LEFT) * PITCH + 130
items = [(C_DATA, "ADC data D11…D0"), (C_CLK, "ADC clock"), (C_OTR, "ADC over-range"),
         (C_SPI, "quad SPI"), (C_DRDY, "data ready"), (C_PWR, "power"), (C_GND, "ground")]
x = 30
for c, t in items:   # the legend stays left of the speaker (x < ESP_X)
    add(f'<line x1="{x}" y1="{ly}" x2="{x + 34}" y2="{ly}" stroke="{c}" stroke-width="4"/>')
    add(f'<text x="{x + 42}" y="{ly + 5}" font-size="13" fill="#212529">{t}</text>')
    x += 42 + int(len(t) * 7.4) + 18
notes = [
    "• Keep ADC wires ≤ 10 cm; run a separate GND wire next to CLK.  • Do not insert a microSD card into the Tang Nano (pins 80, 85 are SD lines).",
    "• Pin 49 (LCD_BL) cannot be pulled low by the FPGA — IO3 uses pin 71.  • Pin 51 is held low by the FPGA to keep the onboard amplifier off.",
    "• Clock: external 61.44 MHz oscillator output → AD9226 CLK and FPGA pin 56 (one net, keep it short).",
]
for i, t in enumerate(notes):
    add(f'<text x="30" y="{ly + 34 + i * 20}" font-size="12.5" fill="#495057">{t}</text>')

add('</svg>')
with open(OUT, "w") as f:
    f.write("\n".join(svg))
print("wrote", os.path.normpath(OUT))
