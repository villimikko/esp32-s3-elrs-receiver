# SPDX-License-Identifier: GPL-3.0-or-later
"""Log every S3 reply and count confirmations: replies.py OUT.txt SECONDS_PER_SHIFT [shift_us ...]
Shifts are interleaved in 6 s blocks so slow changes hit all of them equally."""
import re, sys, time
from collections import defaultdict
sys.path.insert(0, "shield-test/clean")
from ctl import open_s3, ask
def rows(text):
    r = [{k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", l)} for l in re.findall(r"TXR ([^\n]*)\n", text)]
    r = [x for x in r if len(x) == 12]
    for a, b in zip(r, r[1:]):
        if a["data"]: a["ok"] = b["prev"] if b["prev"] >= 0 and 0 < b["slot"]-a["slot"] <= 256 else None
    return r
def table(r, key, name):
    g = defaultdict(list)
    for x in r:
        if x.get("ok") is not None: g[key(x)].append(x["ok"])
    print(name, "  ".join(f"{k}: {sum(v)}/{len(v)}={100*sum(v)/len(v):.0f}%" for k, v in sorted(g.items())))
def report(text):
    r = rows(text); n = defaultdict(int)
    for x in r: n[x["st"]] += 1
    print(len(r), "replies, status", dict(n)); good = [x for x in r if x["st"] == 0]
    table(r, lambda x: x["st"], "by status ")
    table(good, lambda x: x["shift"], "by shift  ")
    table(good, lambda x: x["pkg"], "by package")
    table(good, lambda x: x["lat"]//20*20, "by latency")
    table(good, lambda x: x["ch"]//10*10, "by channel group")
    c = defaultdict(list)
    for x in good:
        if x.get("ok") is not None: c[x["ch"]].append(x["ok"])
    print("per-channel confirmed, sorted:", " ".join(f"{100*sum(v)/len(v):.0f}%({len(v)})" for v in sorted(c.values(), key=lambda v: sum(v)/len(v))))
if __name__ == "__main__":
    if sys.argv[1] == "report": report("".join(open(f, errors="replace").read() for f in sys.argv[2:])); sys.exit()
    shifts = [int(v) for v in sys.argv[3:]] or [0]; buf = b""; end = time.time()+float(sys.argv[2])*len(shifts)
    with open_s3() as s:
        for _ in range(5):
            if ask(s, "TXL 1").startswith("TXOK"): break
        i = 0
        while time.time() < end:
            if len(shifts) > 1 or i == 0: buf += (ask(s, f"TXO {shifts[i % len(shifts)]}")+"\n").encode()
            i += 1; t = time.time()
            while time.time()-t < 6 and time.time() < end: buf += s.read(4096)
        ask(s, "TXO 0"); ask(s, "TXL 0")
    open(sys.argv[1], "wb").write(buf); report(buf.decode(errors="replace"))
