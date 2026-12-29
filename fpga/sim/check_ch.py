#!/usr/bin/env python3
"""Channel words {wide I, wide Q, filtered I, filtered Q}: the wide stream holds the
tone at EXPECT Hz; the filtered one passes it (gain ~0 dB) or rejects it.
  check_ch.py iq_out.txt EXPECT pass|reject"""
import sys, numpy as np
d = np.loadtxt(sys.argv[1])
expect, mode = float(sys.argv[2]), sys.argv[3]
w, y = d[:, 0] + 1j * d[:, 1], d[:, 2] + 1j * d[:, 3]
n = len(w); t = np.arange(n) / 48000.0
ref = np.exp(-2j * np.pi * expect * t)
aw, ay = abs((w * ref).mean()), abs((y * ref).mean())
g = 20 * np.log10(ay / aw + 1e-12)
print(f"words={n} wide tone |z|={aw:.0f}  filtered |z|={ay:.0f}  gain {g:+.2f} dB")
ok = abs(g) < 0.5 if mode == "pass" else g < -55
print("PASS" if ok else "FAIL"); sys.exit(0 if ok else 1)
