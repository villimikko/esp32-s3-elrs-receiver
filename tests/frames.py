#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Reads the serial frames printed by "host_test frames" and decodes them independently of the C code.
import sys
lines = [l.split() for l in sys.stdin]; f = {a: bytes.fromhex(b) for a, b in lines if a != 'bind'}; bind = [b for a, b in lines if a == 'bind']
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
import functools, operator
c = f["osd"]; check(c[:5] == b"$M>\x16\x96" and len(c) == 28 and functools.reduce(operator.xor, c[3:]) == 0 and c[11] == 1 and c[22] == 0, "DisplayPort status")
c = f["gps"]; i = lambda a, b: int.from_bytes(c[a:b], "big", signed=True)
check(sum(a == "gps" for a, b in (l for l in lines if len(l) == 2)) == 1 and c[:3] == b"\xc8\x11\x02" and crc(c[2:18], 0xD5, 8) == c[18] and abs(i(3, 7) / 1e7 - 48.1173) < 1e-6 and abs(i(7, 11) / 1e7 - 11.516667) < 1e-6 and i(11, 13) == 415 and i(13, 15) == 8440 and i(15, 17) == 1545 and c[17] == 8, "GPS sentences to a CRSF frame, wrong checksum refused")
def ints(c, sizes):
    ok = c[0] == 0xC8 and c[1] == len(c) - 2 and crc(c[2:-1], 0xD5, 8) == c[-1]; v = []; at = 3
    for s in sizes: v.append(int.from_bytes(c[at:at + abs(s)], "big", signed=s < 0)); at += abs(s)
    return v if ok and at == len(c) - 1 else None
h = [f["hott%d" % k] for k in range(8)]
check(f["hottn"] == b"\x02" and [c[2] for c in h] == [9, 2, 8, 12, 13, 14, 14, 10], "HoTT: two answers accepted, a wrong sum refused")
check(ints(h[0], [2, -2]) == [10100, 0] and ints(h[2], [2, 2, 3, 1]) == [148, 123, 770, 0] and ints(h[3], [1, 3]) == [1, 12340] and ints(h[4], [1, -2, -2]) == [1, 250, -50], "HoTT: height, battery, speed of rotation, temperature")
g = ints(h[1], [-4, -4, 2, 2, 2, 1]); check(g and abs(g[0] / 1e7 - (48 + 7.038 / 60)) < 1e-6 and abs(g[1] / 1e7 + 11 + 31 / 60) < 1e-6 and g[2:] == [410, 8400, 1545, 9], "HoTT: GPS")
check(ints(h[5], [1] + [2] * 14) == [1] + [(180 + k) * 20 for k in range(14)] and ints(h[6], [1, 2, 2, 2]) == [129, 7400, 7500, 14800] and ints(h[7], [2]) == [360], "HoTT: cells, voltages, speed")
c = f["crsf16"]; check(bits(c[3:25]) == ch, "CRSF with all 16 channels")
# the settings menu, read as the radio's script reads it
def text(b, at): e = b.index(0, at); return b[at:e].decode(), e + 1
c = f["device"]; name, at = text(c, 0); n = c[at + 12]; check(name == "ESP32 SDR RX" and c[at:at + 4] == b"ELRS" and len(c) == at + 14, "menu: device name, %d settings" % n)
def entry(r, i):
    b = f["entry%d_%d" % (r, i)]; name, at = text(b, 2); t = b[1] & 127; e = {"parent": b[0], "type": t, "hidden": b[1] > 127, "name": name}
    if t == 9: o, at = text(b, at); e.update(opts=o.split(";"), value=b[at], lo=b[at + 1], hi=b[at + 2]); u, at = text(b, at + 4)
    elif t == 0: e.update(value=b[at], lo=b[at + 1], hi=b[at + 2]); u, at = text(b, at + 4)
    elif t == 2: e.update(value=int.from_bytes(b[at:at + 2], "big"), lo=int.from_bytes(b[at + 2:at + 4], "big"), hi=int.from_bytes(b[at + 4:at + 6], "big")); u, at = text(b, at + 8)
    elif t == 11: e["children"] = list(b[at:-1]); at = len(b); assert b[-1] == 255
    elif t == 13: e["step"] = b[at]; u, at = text(b, at + 2)
    else: e["text"], at = text(b, at)
    assert at == len(b), (e, at, len(b)); return e
a = [entry(0, i) for i in range(n + 1)]; b = [entry(1, i) for i in range(n + 1)]
check(all(e["children"] == [k for k in range(1, n + 1) if a[k]["parent"] == i] for i, e in enumerate(a) if e["type"] == 11), "menu: folders list their settings")
check(all(e["value"] == e["lo"] and (e["type"] != 9 or e["hi"] == len(e["opts"]) - 1) for e in a if "value" in e), "menu: values and options")
check(all(e["value"] == e["hi"] for e in b if "value" in e), "menu: settings can be changed, values out of range are refused")
check(a[3]["hidden"] and not a[1]["hidden"] and a[18]["text"] == "7" and bind == ["20"], "menu: hidden setting, model number, bind command")
sys.exit(bad != 0)
