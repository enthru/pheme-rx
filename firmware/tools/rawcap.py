# Capture raw ADC codes from the radio (console 'R', FPGA register 0x09 / cmd 0x22)
# over the USB-Serial-JTAG port (pyusb, no cdc_acm needed) and analyse them:
# per-bit ones and toggle rates, code histogram, sine fit and the effect of
# swapping every pair of bits (a swapped pair shows as a big SINAD gain), harmonics.
# Feed a clean tone of a few to tens of LSB (about -50 dBm): swapped low bits are
# invisible on a strong signal.
# usage: rawcap.py <captures> <out.npy> [tone_MHz]   -> saves array [captures, 4096]
#        rawcap.py analyse <file.npy> [tone_MHz]
import sys, time
import numpy as np

def capture(n):
    import usb.core, usb.util
    dev = usb.core.find(idVendor=0x303A, idProduct=0x1001)
    cfg = dev.get_active_configuration()
    for intf in cfg:
        if intf.bInterfaceClass == 0x0A:
            for ep in intf:
                if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN:
                    ep_in = ep; di = intf.bInterfaceNumber
                else:
                    ep_out = ep
    usb.util.claim_interface(dev, di)
    def drain(t):
        end = time.time() + t
        while time.time() < end:
            try: ep_in.read(2048, timeout=50)
            except usb.core.USBTimeoutError: pass
    ep_out.write(b"D0\n"); drain(0.5)
    caps = []
    for _ in range(n):
        ep_out.write(b"R\n")
        buf = b""; end = time.time() + 5
        while time.time() < end and b"END" not in buf:
            try: buf += bytes(ep_in.read(2048, timeout=200))
            except usb.core.USBTimeoutError: pass
        txt = buf.decode(errors="replace")
        i = txt.find("RAW ")
        if i < 0 or "END" not in txt: print("bad capture:", txt[:200]); continue
        lines = txt[i:].split("\n")[1:]
        codes = []
        for ln in lines:
            ln = ln.strip()
            if ln == "END": break
            codes += [int(ln[k:k+3], 16) for k in range(0, len(ln), 3)]
        if len(codes) == 4096: caps.append(codes)
        else: print("short capture", len(codes))
    ep_out.write(b"D1\n"); drain(0.3)
    usb.util.release_interface(dev, di)
    return np.array(caps, dtype=np.int32)

def to_signed(c):            # offset binary -> signed (what the FPGA does by default)
    return c - 2048

def fit_sine(x, f):
    n = np.arange(len(x))
    A = np.column_stack([np.cos(2*np.pi*f*n), np.sin(2*np.pi*f*n), np.ones(len(x))])
    c, *_ = np.linalg.lstsq(A, x, rcond=None)
    return A @ c, c

def est_freq(caps):
    # frequency (cycles/sample) from the averaged spectrum, refined by fitting
    x = to_signed(caps[0]).astype(float); x -= x.mean()
    w = np.hanning(len(x))
    sp = np.abs(np.fft.rfft(x * w))
    k = np.argmax(sp[5:]) + 5
    best = None
    for f in np.linspace((k-1)/len(x), (k+1)/len(x), 801):
        r = 0
        for c in caps[:4]:
            y = to_signed(c).astype(float)
            m, _ = fit_sine(y, f)
            r += np.sum((y - m)**2)
        if best is None or r < best[0]: best = (r, f)
    return best[1]

def swap_bits(c, a, b):
    ba = (c >> a) & 1; bb = (c >> b) & 1
    c = c & ~((1 << a) | (1 << b))
    return c | (ba << b) | (bb << a)

def analyse(caps, fs=61.4328e6, tone_hz=None):
    print(f"{len(caps)} captures x {caps.shape[1]} codes")
    allc = caps.ravel()
    s = to_signed(allc)
    print(f"codes: min {allc.min():03X} max {allc.max():03X}  signed mean {s.mean():+.2f} rms {s.std():.2f} LSB")
    print("bit  ones%  toggles%")
    for b in range(11, -1, -1):
        bits = (caps >> b) & 1
        tog = np.mean(bits[:, 1:] != bits[:, :-1]) * 100
        print(f"D{b:<2}  {bits.mean()*100:6.2f}  {tog:6.2f}")
    vals, cnt = np.unique(allc, return_counts=True)
    print("histogram (code: count):")
    print("  " + "  ".join(f"{v:03X}:{c}" for v, c in zip(vals, cnt)))
    f = tone_hz / fs if tone_hz else est_freq(caps)
    print(f"tone {f*fs/1e6:.4f} MHz (fs {fs/1e6:.4f})")
    def resid(transform):
        r = 0; p = 0
        for c in caps:
            y = to_signed(transform(c)).astype(float)
            m, co = fit_sine(y, f)
            r += np.mean((y - m)**2); p += (co[0]**2 + co[1]**2) / 2
        return r / len(caps), p / len(caps)
    r0, p0 = resid(lambda c: c)
    amp = np.sqrt(2 * p0)
    print(f"as wired: sine amplitude {amp:.2f} LSB, residual rms {np.sqrt(r0):.3f} LSB, SINAD {10*np.log10(p0/r0):.1f} dB")
    res = []
    for a in range(12):
        for b in range(a + 1, 12):
            r, p = resid(lambda c, a=a, b=b: swap_bits(c, a, b))
            res.append((r, a, b, p))
    res.sort()
    print("best bit swaps (residual rms, amplitude):")
    for r, a, b, p in res[:5]:
        print(f"  swap D{a}<->D{b}: residual {np.sqrt(r):.3f} LSB, amplitude {np.sqrt(2*p):.2f}, SINAD {10*np.log10(p/r):.1f} dB")
    # spectrum: fundamental and harmonics, averaged power
    N = caps.shape[1]; w = np.blackman(N); P = 0
    for c in caps:
        y = to_signed(c).astype(float); y -= y.mean()
        P = P + np.abs(np.fft.rfft(y * w))**2
    P /= len(caps)
    def pk(fr):
        fr = fr % 1.0
        if fr > 0.5: fr = 1 - fr
        k = int(round(fr * N))
        return 10*np.log10(P[max(k-3,1):k+4].sum() + 1e-30)
    p1 = pk(f)
    print("harmonics, dBc: " + "  ".join(f"H{h} {pk(h*f)-p1:+.1f}" for h in range(2, 6)))

if __name__ == "__main__":
    tone = float(sys.argv[3]) * 1e6 if len(sys.argv) > 3 else None
    if sys.argv[1] == "analyse":
        analyse(np.load(sys.argv[2]), tone_hz=tone)
    else:
        caps = capture(int(sys.argv[1]))
        np.save(sys.argv[2], caps)
        analyse(caps, tone_hz=tone)
