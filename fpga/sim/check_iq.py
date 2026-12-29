#!/usr/bin/env python3
"""Check the simulated I/Q stream: one tone at the expected offset, continuous phase."""
import sys
import numpy as np

FS_OUT = float(sys.argv[3]) if len(sys.argv) > 3 else 61.44e6 / 256
EXPECT = float(sys.argv[2]) if len(sys.argv) > 2 else 12e3
d = np.loadtxt(sys.argv[1] if len(sys.argv) > 1 else "iq_out.txt")
z = d[:, 0] + 1j * d[:, 1]
n = len(z)
if len(sys.argv) > 5 and sys.argv[4] == "resid":
    # everything but the tone at EXPECT, relative to the tone: impulse residue
    t = np.arange(n) / FS_OUT
    ref = np.exp(2j * np.pi * EXPECT * t)
    c = (z * np.conj(ref)).mean()
    r = z - c * ref
    r -= r.mean()
    rel = 10 * np.log10(np.mean(np.abs(r) ** 2) / abs(c) ** 2)
    lim = float(sys.argv[5])
    print(f"samples={n} residue {rel:.1f} dB below the tone (limit {lim:.0f})")
    print("PASS" if rel < lim else "FAIL")
    sys.exit(0 if rel < lim else 1)
if len(sys.argv) > 4 and sys.argv[4] == "absent":
    # a tone outside the panorama: what aliases to EXPECT must be far below the
    # level of an in-band tone of the same amplitude (|z| ~ 3.07e6 in this testbench)
    t = np.arange(n) / FS_OUT
    a = abs((z * np.exp(-2j * np.pi * EXPECT * t)).mean())
    rel = 20 * np.log10(a / 3.07e6 + 1e-12)
    print(f"samples={n} alias at {EXPECT:.0f} Hz: {rel:.1f} dB below an in-band tone")
    print("PASS" if rel < -60 else "FAIL")
    sys.exit(0 if rel < -60 else 1)
win = np.blackman(n)
spec = np.fft.fftshift(np.fft.fft(z * win))
freqs = np.fft.fftshift(np.fft.fftfreq(n, 1 / FS_OUT))
p = 20 * np.log10(np.abs(spec) + 1e-9)
k = int(np.argmax(p))
peak_f = freqs[k]
mask = np.abs(freqs - peak_f) > 6 * FS_OUT / n
spur = p[mask].max()
amp = np.abs(z).mean()
# phase continuity: instantaneous frequency should be constant
inst = np.angle(z[1:] * np.conj(z[:-1])) * FS_OUT / (2 * np.pi)
print(f"samples={n} peak={peak_f:.0f} Hz (expect {EXPECT:.0f}) |z|={amp:.0f} "
      f"SFDR={p[k]-spur:.1f} dB inst_f std={inst.std():.1f} Hz "
      f"DC={20*np.log10(abs(z.mean())/2**23+1e-12):.1f} dBFS")
ok = abs(peak_f - EXPECT) < 2 * FS_OUT / n and p[k] - spur > 50 and inst.std() < 50
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
