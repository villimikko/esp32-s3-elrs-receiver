# SPDX-License-Identifier: GPL-3.0-or-later
"""gen_tables.py : writes c3_tables.h (13-phase 2.0 -> 0.8125 MS/s interpolator, SF5/SF6 chirps, FFT twiddles)."""
import numpy as np, os
P, NT, FC, fs = 13, 8, 470e3, 2.0e6
T = np.zeros((P, NT), int)
for p in range(P):                                   # output at input position i + p/13; taps on inputs i-3 .. i+4
    x = np.arange(-3, 5) - p / P; h = np.sinc(2 * FC / fs * x) * np.i0(3.0 * np.sqrt(np.maximum(0, 1 - (x / 4.6)**2))); T[p] = np.round(h / h.sum() * 1024)
r = lambda a: ",".join(str(int(v)) for v in a); cx = lambda a: ",".join(f"{{{round(v.real * 4096)},{round(v.imag * 4096)}}}" for v in a)
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../main/targets/esp32c3/c3_tables.h"), "w") as f:
    f.write("// SPDX-License-Identifier: GPL-3.0-or-later\n// made by gen_tables.py\n#pragma once\n#include <stdint.h>\n#ifndef C3TAB\n#define C3TAB\n#endif\n")
    f.write("static C3TAB const int16_t L_FIR[13][8] = {" + ",\n    ".join("{" + r(t) + "}" for t in T) + "};\n")
    f.write("static C3TAB const int16_t L_TW[48][2] = {" + cx(np.exp(-2j * np.pi * np.arange(48) / 64)) + "};\n")
    for n in (64, 32):
        k = np.arange(n); c = np.exp(-1j * np.pi * (k**2 / n - k))
        f.write(f"static C3TAB const int16_t L_UP{n}[8][{n}][2] = {{" + ",\n    ".join("{" + cx(c * np.exp(-2j * np.pi * q / 8 * k / n)) + "}" for q in range(8)) + "};   // with q/8 bin removed\n")
        f.write(f"static C3TAB const uint8_t L_REV{n}[{n}] = {{" + r([int(format(i, f"0{n.bit_length() - 1}b")[::-1], 2) for i in range(n)]) + "};\n")
    f.write("static C3TAB const uint8_t L_LN[256] = {" + r(np.round(16 * np.log(np.i0(np.sqrt(np.arange(256)))))) + "};   // ln I0(sqrt(t)) in 1/16: how likely a tone of power t is\n")
