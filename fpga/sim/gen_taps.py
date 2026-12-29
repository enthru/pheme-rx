#!/usr/bin/env python3
"""Channel FIR taps for the testbench, made the way the ESP32 does it (dsp.cpp):
Kaiser low-pass (beta 6, 127 taps) shifted to the passband centre, Q1.15 << shift.
  gen_taps.py lo_hz hi_hz [fs]  -> taps.hex
With fs = 240000 (WFM) the low-pass also undoes the CIC droop (sinc^5) up to its edge,
like dsp.cpp does in that mode, at a gain of 0.5. (127 words {re16, im16}) and shift.txt"""
import sys, numpy as np
lo, hi = float(sys.argv[1]), float(sys.argv[2])
NT, FS = 127, float(sys.argv[3]) if len(sys.argv) > 3 else 48000.0
c, half = (lo + hi) / 2, (hi - lo) / 2
m = (NT - 1) / 2
t = np.arange(NT) - m
if FS == 240000:
    nu = (np.arange(200) + 0.5) / 200 * half / FS
    D = 1 / np.sinc(nu) ** 5
    p = 2 * (D[None, :] * np.cos(2 * np.pi * np.outer(t, nu))).sum(1) * (half / FS / 200)
    p *= np.kaiser(NT, 6.0)
    p *= 0.5 / p.sum()     # gain 0.5: at 1 the centre tap would exceed Q1.15
else:
    p = 2 * half / FS * np.sinc(2 * half / FS * t) * np.kaiser(NT, 6.0)
    p /= p.sum()
h = p * np.exp(2j * np.pi * c * t / FS)     # h[k] multiplies x[n-k]
mx = max(np.abs(h.real).max(), np.abs(h.imag).max())
sh = 0
while sh < 15 and mx * 2 ** (sh + 1) < 0.999: sh += 1
q = lambda v: int(np.clip(np.round(v * 2 ** (15 + sh)), -32768, 32767)) & 0xFFFF
with open("taps.hex", "w") as f:
    for v in h: f.write(f"{q(v.real):04x}{q(v.imag):04x}\n")
open("shift.txt", "w").write(f"{sh}\n")
print(f"taps {lo:.0f}..{hi:.0f} Hz, shift {sh}")
