#!/usr/bin/env python3
"""WFM channel words {audio, magnitude, audio, magnitude} at 48 kS/s: the audio holds a
tone of FM_HZ with the deviation DEV, on top of a DC level set by the carrier's offset
OFS from the channel frequency (24-bit full scale = +-120 kHz).
  check_fm.py iq_out.txt FM_HZ DEV OFS"""
import sys, numpy as np
d = np.loadtxt(sys.argv[1])
fm, dev, ofs = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
a, mag = d[:, 0], d[:, 1]
n = len(a); t = np.arange(n) / 48000.0
K = 2 ** 24 / 240000.0                  # counts per Hz
# least squares: DC + the tone (the block is not a whole number of periods)
B = np.stack([np.ones(n), np.cos(2 * np.pi * fm * t), np.sin(2 * np.pi * fm * t)], 1)
c, *_ = np.linalg.lstsq(B, a, rcond=None)
dc, amp = c[0] / K, np.hypot(c[1], c[2]) / K
resid = a - B @ c
snr = 20 * np.log10(np.hypot(c[1], c[2]) / np.sqrt(2) / (resid.std() + 1e-9))
print(f"words={n} dc {dc:+.0f} Hz (expect {ofs:+.0f})  tone {amp:.0f} Hz dev (expect {dev:.0f})  "
      f"SINAD {snr:.1f} dB  mag {mag.mean():.0f} (+-{mag.std():.0f})")
ok = abs(dc - ofs) < 200 and abs(amp / dev - 1) < 0.02 and snr > 40 and mag.std() < 0.05 * mag.mean()
print("PASS" if ok else "FAIL"); sys.exit(0 if ok else 1)
