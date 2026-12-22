# SPDX-License-Identifier: GPL-3.0-or-later
"""gen_tables.py : writes lora_tables.h (13-phase 1.25 -> 0.8125 MS/s interpolator, SF6 chirp, 64-point FFT twiddles)."""
import numpy as np
P, Q, NT, FC = 13, 20, 8, 470e3; fs = 1.25e6
T = np.zeros((P, NT), int)
for p in range(P):                                   # output at input position i + p/13; taps on inputs i-3 .. i+4
    x = np.arange(-3, 5) - p / P; h = np.sinc(2 * FC / fs * x) * np.i0(4.0 * np.sqrt(np.maximum(0, 1 - (x / 4.6)**2))); T[p] = np.round(h / h.sum() * 1024)
c = np.exp(-1j * np.pi * (np.arange(64)**2 / 64 - np.arange(64))); w = np.exp(-2j * np.pi * np.arange(32) / 64)
r = lambda a: ",".join(str(int(v)) for v in a)
with open(__file__.rsplit("/", 1)[0] + "/lora_tables.h", "w") as f:
    f.write("// made by gen_tables.py\n#pragma once\n#include <stdint.h>\n")
    f.write("static const int16_t L_FIR[13][8] = {" + ",\n    ".join("{" + r(t) + "}" for t in T) + "};\n")
    for n, a in (("L_CH", c), ("L_TW", w)):
        f.write(f"static const int16_t {n}[{len(a)}][2] = {{" + ",".join(f"{{{round(v.real * 4096)},{round(v.imag * 4096)}}}" for v in a) + "};\n")
    f.write("static const int16_t L_UP[8][64][2] = {" + ",\n    ".join("{" + ",".join(f"{{{round(v.real * 4096)},{round(v.imag * 4096)}}}" for v in c * np.exp(-2j * np.pi * r / 8 * np.arange(64) / 64)) + "}" for r in range(8)) + "};   // with r/8 bin removed\n")
    f.write("static const uint8_t L_REV[64] = {" + r([int(f"{i:06b}"[::-1], 2) for i in range(64)]) + "};\n")
