#!/usr/bin/env python3
"""Firmware console over USB without the cdc_acm driver or access to /dev/ttyACM*.

    python3 tools/console.py <seconds> [command ...]

Claims the CDC data interface of the ESP32-S3 USB-Serial-JTAG (303a:1001) via
pyusb, sends the commands (each followed by a newline and a short pause), then
prints what the firmware writes for <seconds>. 0 seconds = until Ctrl+C.
Examples: `console.py 5` (1 s log), `console.py 3 t` (test tone),
`console.py 2 f14074000`, `console.py 2 u$(date +%s)` (set the clock).
"""
import sys, time
import usb.core, usb.util

dev = usb.core.find(idVendor=0x303A, idProduct=0x1001)
if dev is None:
    sys.exit("ESP32-S3 not found (in USB mode AUDIO/DISK the console is not there)")
cfg = dev.get_active_configuration()
for intf in cfg:
    if intf.bInterfaceClass == 0x0A:
        data_if = intf.bInterfaceNumber
        for ep in intf:
            if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN:
                ep_in = ep
            else:
                ep_out = ep
if dev.is_kernel_driver_active(data_if):
    dev.detach_kernel_driver(data_if)
usb.util.claim_interface(dev, data_if)

def pump(t):
    end = time.time() + t if t > 0 else float("inf")
    while time.time() < end:
        try:
            sys.stdout.write(bytes(ep_in.read(4096, timeout=100)).decode(errors="replace"))
            sys.stdout.flush()
        except usb.core.USBTimeoutError:
            pass

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 0
try:
    for c in sys.argv[2:]:
        ep_out.write((c + "\n").encode())
        pump(0.3)
    pump(secs)
except KeyboardInterrupt:
    pass
finally:
    usb.util.release_interface(dev, data_if)
