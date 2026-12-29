#!/usr/bin/env python3
"""Grab the screen of the running firmware over USB and save it as PNG.

    python3 tools/screenshot.py out.png [command ...]

Talks to the ESP32-S3 USB-Serial-JTAG CDC endpoint directly via pyusb, so it
works without the cdc_acm kernel driver. Extra arguments are sent as console
commands before the shot (e.g. "T100,250" taps x=100 y=250; each is followed
by a short pause).
"""
import sys, time
import usb.core, usb.util
from PIL import Image

dev = usb.core.find(idVendor=0x303A, idProduct=0x1001)
if dev is None:
    sys.exit("ESP32-S3 not found")
cfg = dev.get_active_configuration()
for intf in cfg:
    if intf.bInterfaceClass == 0x0A:
        data_if = intf.bInterfaceNumber
        for ep in intf:
            if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN:
                ep_in = ep
            else:
                ep_out = ep
usb.util.claim_interface(dev, data_if)

def drain(t):
    end = time.time() + t
    while time.time() < end:
        try:
            ep_in.read(4096, timeout=50)
        except usb.core.USBTimeoutError:
            pass

for c in sys.argv[2:]:
    ep_out.write((c + "\n").encode())
    drain(0.6)

drain(0.1)
ep_out.write(b"s\n")
buf = b""
end = time.time() + 15
while time.time() < end:
    try:
        buf += bytes(ep_in.read(16384, timeout=300))
    except usb.core.USBTimeoutError:
        if b"SHOT" in buf and len(buf) > 300000:
            break
i = buf.find(b"SHOT ")
if i < 0:
    sys.exit("no SHOT header")
j = buf.index(b"\n", i)
w, h = map(int, buf[i + 5:j].split())
raw = buf[j + 1:j + 1 + w * h * 2]
if len(raw) < w * h * 2:
    sys.exit(f"short read {len(raw)}")
img = Image.new("RGB", (w, h))
px = img.load()
for k in range(w * h):
    v = raw[2 * k] | (raw[2 * k + 1] << 8)
    r, g, b = (v >> 11) & 31, (v >> 5) & 63, v & 31
    px[k % w, k // w] = (r * 255 // 31, g * 255 // 63, b * 255 // 31)
img.save(sys.argv[1] if len(sys.argv) > 1 else "screen.png")
usb.util.release_interface(dev, data_if)
print("saved", w, "x", h)
