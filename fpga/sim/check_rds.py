#!/usr/bin/env python3
"""WFM channel words {audio, magnitude, RDS I, RDS Q}: an FM tone of 57 kHz + OFS at the
deviation DEV comes out of the RDS mixer as a complex tone at +OFS of DEV / 2 (24-bit
full scale = +-120 kHz), nothing at -OFS, and the audio stays quiet.
  check_rds.py iq_out.txt OFS DEV"""
import sys, numpy as np
d = np.loadtxt(sys.argv[1])
ofs, dev = float(sys.argv[2]), float(sys.argv[3])
a, r = d[:, 0], d[:, 2] + 1j * d[:, 3]
n = len(r); t = np.arange(n) / 48000.0
K = 2 ** 24 / 240000.0
# DC, the tone and its image fitted together (not a whole number of periods)
B = np.stack([np.ones(n), np.exp(2j * np.pi * ofs * t), np.exp(-2j * np.pi * ofs * t)], 1)
c, *_ = np.linalg.lstsq(B, r, rcond=None)
res = r - B @ c
amp, img = abs(c[1]) / K, abs(c[2]) / K
# the discriminator (phase step per sample) weighs f by sinc(f / 240 kHz): -0.86 dB at 58 kHz
dev = dev * np.sinc((57000 + ofs) / 240000)
snr = 20 * np.log10(abs(c[1]) / (np.abs(res).std() + 1e-9))
aud = (a - a.mean()).std() / K
print(f"words={n} RDS tone at {ofs:+.0f} Hz: {amp:.0f} Hz (expect {dev / 2:.0f}), at {-ofs:+.0f} Hz: {img:.1f} Hz, "
      f"SNR {snr:.1f} dB, audio rms {aud:.1f} Hz")
ok = abs(amp / (dev / 2) - 1) < 0.03 and img < 0.01 * amp and snr > 40 and aud < 0.01 * dev
print("PASS" if ok else "FAIL"); sys.exit(0 if ok else 1)
