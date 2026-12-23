#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Reads the serial frames printed by "host_test frames" and decodes them independently of the C code.
import sys
f = {a: bytes.fromhex(b) for a, b in (l.split() for l in sys.stdin)}
ch = [172 + 109 * k for k in range(16)]
def us(v): return 988 + (v - 172) * 1024 / 1639
def bits(b): x = int.from_bytes(b, "little"); return [x >> (11 * k) & 2047 for k in range(16)]
def crc(data, poly, width, init=0, refl=False, out=0):
    c = init; top = 1 << (width - 1); mask = (1 << width) - 1
    for v in data:
        if refl: v = int(f"{v:08b}"[::-1], 2)
        c ^= v << (width - 8)
        for _ in range(8): c = ((c << 1) ^ poly if c & top else c << 1) & mask
    if refl: c = int(f"{c:0{width}b}"[::-1], 2)
    return c ^ out
bad = 0
def check(ok, what):
    global bad; bad += not ok; print("ok    " if ok else "FAILED", "", what)
c = f["crsf"]; b = bits(c[3:25])
check(c[:3] == b"\xc8\x18\x16" and len(c) == 26 and crc(c[2:25], 0xD5, 8) == c[25] and b[:14] == ch[:14], "CRSF channels")
check(abs((b[14] - 172) / 1639 - .97) < .003 and abs((b[15] - 172) / 1639 - 35 / 58) < .003, "CRSF channels 15 and 16: link quality, signal strength")
c = f["link"]; check(c[:3] == b"\xc8\x0c\x14" and c[3] == 73 and c[5] == 97 and c[6] == 8 and c[8] == 27 and c[9] == 3 and crc(c[2:13], 0xD5, 8) == c[13] and len(c) == 14, "CRSF link statistics")
for n, flags in (("sbus", 4), ("sbusfs", 8)): c = f[n]; check(len(c) == 25 and c[0] == 0x0F and c[24] == 0 and c[23] == flags and bits(c[1:23]) == ch, n)
c = bits(f["dji"][1:23]); w = [352 + (ch[k] - 172) * 1344 / 1639 for k in (0, 1, 2, 3, 5, 6)] + [176 + (ch[7] - 172) * 672 / 1639]; check(all(abs(a - b) <= 1 for a, b in zip(c, w)) and c[15] == 352, "DJI RS Pro")
c = f["sumd"]; v = [int.from_bytes(c[3 + 2 * k:5 + 2 * k], "big") / 8 for k in range(16)]; o = [0, 1, 2, 3, 7, 5, 6, 4, *range(8, 16)]
check(c[:3] == b"\xa8\x01\x10" and crc(c[:35], 0x1021, 16) == int.from_bytes(c[35:], "big") and all(abs(v[k] - us(ch[o[k]])) <= 1 for k in range(16)), "SUMD")
def mav(c, extra): n = c[1]; assert c[0] == 0xFD and len(c) == n + 12; return crc(c[1:10 + n] + bytes([extra]), 0x1021, 16, 0xFFFF, True) == int.from_bytes(c[-2:], "little"), int.from_bytes(c[7:10], "little"), c[10:10 + n]
ok, i, p = mav(f["mavrc"], 124); v = [int.from_bytes(p[a:a + 2], "little") for a in [2 * k for k in range(8)] + [18 + 2 * k for k in range(8)]]
check(ok and i == 70 and p[16] == 1 and p[17] == 0 and all(abs(v[k] - us(ch[k])) <= 1 for k in range(16)), "MAVLink RC_CHANNELS_OVERRIDE")
ok, i, p = mav(f["mavradio"], 185); check(ok and i == 109 and p[4] == 247 and p[5] == 73 and p[6] == 80 and p[7] == 8, "MAVLink RADIO_STATUS")
sys.exit(bad != 0)
