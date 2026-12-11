"""Compare ripple during identical slow moves for several runs.  python tools/dither_ab.py A.npy:label B.npy:label ... [--png out.png]"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.degrees; win = {0: (22, 34), 3: (34, 46), 2: (46, 58), 1: (58, 70)}
names = {0: "base", 1: "shoulder", 2: "elbow", 3: "wrist pitch"}
args = [a for a in sys.argv[1:] if not a.startswith("--")]; png = sys.argv[sys.argv.index("--png") + 1] if "--png" in sys.argv else None
if png in args: args.remove(png)
rows = {}; fig, ax = plt.subplots(len(args), 4, figsize=(15, 2.4 * len(args)), sharey="col")
for r, a in enumerate(args):
    f, lab = a.split(":"); L = np.load(f); t = L[:, 0]; q = L[:, 3:9]; qd_ = L[:, 9:15]
    vm = np.gradient(q, t, axis=0); vc = np.gradient(qd_, t, axis=0); dt = np.median(np.diff(t))
    for c, j in enumerate([0, 3, 2, 1]):
        a0, a1 = win[j]; w = (t > a0) & (t < a1); mv = w & (np.abs(d(vc[:, j])) > 3)
        e = vm[mv, j] - vc[mv, j]; rms = d(np.sqrt(np.mean(e**2)))
        stall = 100 * np.mean(np.abs(d(vm[mv, j])) < 0.5)
        # 2-6 Hz band power of the speed error, from moving chunks
        idx = np.flatnonzero(mv); ch = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1); bp = []
        for k in ch:
            if len(k) < 128: continue
            x = vm[k[:128], j] - vc[k[:128], j]; x = x - x.mean(); X = np.abs(np.fft.rfft(x))**2; fr = np.fft.rfftfreq(128, dt)
            bp.append(np.sqrt(2 * X[(fr >= 1.5) & (fr <= 6)].sum()) / 128)
        rows.setdefault(names[j], []).append((lab, rms, d(np.mean(bp)) if bp else np.nan, stall))
        axx = ax[r, c] if len(args) > 1 else ax[c]
        axx.plot(t[w] - a0, d(vc[w, j]), "k--", lw=0.8); axx.plot(t[w] - a0, d(vm[w, j]), lw=0.9)
        axx.set_title(f"{lab}: {names[j]}  ripple {rms:.1f} deg/s", fontsize=8)
for nme, lst in rows.items():
    print(f"{nme:12s} " + "   ".join(f"{lab}: err {rms:4.1f} deg/s, 1.5-6 Hz {bp:4.1f}, stall {st:4.1f}%" for lab, rms, bp, st in lst))
if png: plt.tight_layout(); plt.savefig(png, dpi=90)
