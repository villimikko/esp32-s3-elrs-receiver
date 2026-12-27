# SPDX-License-Identifier: GPL-3.0-or-later
"""Send one or more TX commands to the S3 test build: ctl.py "TXT?" "TXT 1 3072 ..." """
import glob, re, serial, sys, time
def open_s3():
    s = serial.Serial(port=None, baudrate=115200, timeout=.2); s.dtr = True; s.rts = True   # any other order resets the S3
    s.port = (glob.glob("/dev/serial/by-id/*Espressif_USB_JTAG*")+glob.glob("/dev/serial/by-id/*ELRS_receiver*"))[0]; s.open(); return s
def ask(s, c, wait=3):
    s.reset_input_buffer(); s.write((c+"\n").encode()); b = b""; t = time.time()
    while time.time()-t < wait:
        b += s.read(4096); m = re.search(rb"TX(OK|S|ERR)[^\n]*\n", b)
        if m: return m.group().decode().strip()
    return "no reply"
if __name__ == "__main__":
    with open_s3() as s:
        for c in sys.argv[1:]:
            if c == "reset": s.dtr = False; s.rts = True; time.sleep(.2); s.rts = False
            elif c.startswith("sleep"): time.sleep(float(c[5:]))
            else: print(c, "->", ask(s, c), flush=True)
