#!/usr/bin/env python3
"""scan.py [seconds] [port] [gain]: live view of the 2.4 GHz band from an ESP32-C3 (command SCAN). One line per sweep, newest at the bottom.
Each character is one ELRS channel (2400.4 + n MHz). Colour: peak level, own scale and not dBm. At the end: how often each part of the band was busy."""
import sys, time, serial
SEC = float(sys.argv[1]) if len(sys.argv) > 1 else 20
PORT = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyACM0"
GAIN = int(sys.argv[3]) if len(sys.argv) > 3 else 40
COLOURS = [232, 17, 18, 19, 20, 26, 32, 38, 44, 48, 82, 118, 154, 190, 226, 214, 208, 202, 196]
RULER = "".join("|" if n % 10 == 0 else " " for n in range(80)); LABEL = "".join(f"{2400 + n:<10}" for n in range(0, 80, 10))
WIFI = {"Wi-Fi 1": range(2, 22), "Wi-Fi 6": range(27, 47), "Wi-Fi 11": range(52, 72), "above 2473": range(73, 80)}
def main():
    s = serial.Serial(); s.port = PORT; s.baudrate = 115200; s.timeout = .2; s.dtr = True; s.rts = False; s.open()
    s.write(b"\n"); time.sleep(.5); s.reset_input_buffer(); s.write(f"SCAN 100000 {GAIN}\n".encode())
    print(LABEL); print(RULER); rows = []; buf = b""; end = time.time() + SEC
    try:
        while time.time() < end:
            buf += s.read(4096); *lines, buf = buf.split(b"\n")
            for l in lines:
                w = l.split()
                if len(w) != 81 or w[0] != b"PEAK": continue
                v = [int(x) for x in w[1:]]; rows.append(v)
                print("".join(f"\x1b[48;5;{COLOURS[min(max(x - 8, 0) // 2, 18)]}m " for x in v) + "\x1b[0m", flush=True)
    except KeyboardInterrupt: pass
    finally: s.write(b"\n")
    if not rows: sys.exit("no answer: does the board run the version with SCAN?")
    print(RULER); print(LABEL); n = len(rows); quiet = sorted(sorted(r)[20] for r in rows)[n // 2]
    print(f"{n} sweeps, {n / SEC:.1f} per second; busy = 12 dB above the quiet level ({quiet})")
    busy = [100 * sum(r[c] > quiet + 12 for r in rows) // n for c in range(80)]
    for name, span in WIFI.items(): print(f"  {name:<11}{sum(busy[c] for c in span) / len(span):4.0f} % busy")
    top = sorted(range(80), key=lambda c: -busy[c])[:6]; print("  busiest: " + ", ".join(f"{2400 + c} MHz {busy[c]} %" for c in sorted(top)))
main()
