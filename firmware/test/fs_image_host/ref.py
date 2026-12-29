# Reference conversion, as openFPGALoader's FsParser builds the flash data:
# non-comment lines up to the first empty one, 8 characters per byte, MSB first.
import sys
out = bytearray()
for line in open(sys.argv[1]):
    line = line.rstrip('\r\n')
    if not line:
        break
    if line[0] == '/':
        continue
    out += bytes(int(line[i:i + 8], 2) for i in range(0, len(line), 8))
open(sys.argv[2], 'wb').write(out)
