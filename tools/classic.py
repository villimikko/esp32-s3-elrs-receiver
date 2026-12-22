# SPDX-License-Identifier: GPL-3.0-or-later
"""classic.py CMD... : talk to the classic link firmware (UART, 2 Mbaud). "sleepN" waits, "reset" restarts the board."""
import glob, serial, sys, time
def op():
    s = serial.Serial(port=None, baudrate=2000000, timeout=.05); s.dtr = False; s.rts = False
    s.port = glob.glob("/dev/serial/by-id/usb-Silicon_Labs_CP2104*")[0]; s.open(); return s
def ask(s, c, wait=1.5, lines=None):
    s.reset_input_buffer(); s.write((c + "\n").encode()); b = b""; t = time.time(); n = lines or (2 if c == "TXN?" else 1)
    while time.time() - t < wait and b.count(b"\nTX") + b.startswith(b"TX") < n or not b.endswith(b"\n") and time.time() - t < wait: b += s.read(4096)
    return " | ".join(l for l in b.decode("latin1").splitlines() if l.startswith("TX"))
if __name__ == "__main__":
    s = op()
    for c in sys.argv[1:]:
        if c == "reset": s.rts = True; time.sleep(.1); s.rts = False
        elif c.startswith("sleep"): time.sleep(float(c[5:]))
        else: print(c, "->", ask(s, c), flush=True)
