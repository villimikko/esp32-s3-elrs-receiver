# SPDX-License-Identifier: GPL-3.0-or-later
"""Wait for the remote, then log every S3 reply: soak.py OUT.txt MINUTES [MAX_WAIT_MINUTES]. Then: soak.py report OUT.txt"""
import re, sys, time
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ctl import open_s3, ask
from replies import rows, report
g = lambda r: {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", r)}
def summary(f, step=300):
    text = open(f, errors="replace").read(); P = re.findall(r"^@(\d+) (TXS.*)$", text, re.M); last = None; restarts = 0; B = {}
    for t, l in P:
        s = g(l)
        if "acks" not in s: continue
        if last:
            if s["t"] < last["t"]: restarts += 1; print(f"  S3 restarted before minute {int(t)/60:.0f}")
            else:
                b = B.setdefault(int(t)//step, [0]*5); dt = (s["t"]-last["t"])/1e6
                for i, v in enumerate((dt, s["valid"]-last["valid"], s["tries"]-last["tries"], s["data"]-last["data"], s["acks"]-last["acks"])): b[i] += v
        last = s
    print("minutes  packets/s  replies/s  confirmed")
    for k, (dt, v, n, d, a) in sorted(B.items()): print(f"{k*step//60:3}-{(k+1)*step//60:<3}   {v/dt:6.0f}   {n/dt:6.2f}    {100*a/max(d,1):4.0f}%")
    print("restarts:", restarts); report(text)
if __name__ == "__main__":
    if sys.argv[1] == "report": summary(sys.argv[2]); sys.exit()
    wait = time.time()+60*float(sys.argv[3] if len(sys.argv) > 3 else 120)
    with open_s3() as s, open(sys.argv[1], "w") as out:
        old = None
        while time.time() < wait:
            n = g(ask(s, "TXN?")).get("tries")
            if n is not None and old is not None and n > old: break
            old = n if n is not None else old; time.sleep(10)
        else: sys.exit("the remote never came back")
        t0 = time.time(); print("started", time.strftime("%H:%M"), flush=True)
        while time.time()-t0 < 60*float(sys.argv[2]):
            ask(s, "TXL 1"); out.write(f"\n@{time.time()-t0:.0f} {ask(s, 'TXN?')}\n"); t = time.time()
            while time.time()-t < 60:
                b = s.read(4096).decode(errors="replace")
                out.write(re.sub(r"(?m)^TXR ", time.strftime("#%H:%M:%S TXR "), b)); out.flush()      # nothing lost if stopped
            out.flush()
        ask(s, "TXL 0")
    summary(sys.argv[1])
