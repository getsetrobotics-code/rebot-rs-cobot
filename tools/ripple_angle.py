"""Is the cruise ripple locked to the joint ANGLE (motor cogging / gear) or to time?
   python tools/ripple_angle.py logs/hold_....npy [png]"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.degrees; L = np.load(sys.argv[1]); t = L[:, 0]; q = L[:, 3:9]; qd_ = L[:, 9:15]
vc = np.gradient(qd_, t, axis=0); win = {0: (22, 34), 3: (34, 46), 2: (46, 58), 1: (58, 70)}
nm = {0: "base", 1: "shoulder", 2: "elbow", 3: "wrist pitch"}
fig, ax = plt.subplots(2, 4, figsize=(16, 6))
for c, j in enumerate([0, 3, 2, 1]):
    a, b = win[j]; e = d(q[:, j] - qd_[:, j]); hf = e - np.convolve(e, np.ones(50) / 50, mode="same")
    w = (t > a) & (t < b) & (np.abs(d(vc[:, j])) > 8)
    idx = np.flatnonzero(w); passes = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1); passes = [p for p in passes if len(p) > 100]
    lo = max(min(d(q[p, j]).min() for p in passes), -1e9); hi = min(max(d(q[p, j]).max() for p in passes), 1e9)
    lo = max(d(q[p, j]).min() for p in passes); hi = min(d(q[p, j]).max() for p in passes)
    grid = np.linspace(lo, hi, 600); curves = []
    for p in passes:
        ang = d(q[p, j]); o = np.argsort(ang); curves.append(np.interp(grid, ang[o], hf[p][o]))
        ax[0, c].plot(grid, curves[-1], lw=0.8, label=f"pass {len(curves)} ({'+' if vc[p[0], j] > 0 else '-'})")
    C = np.array(curves); R = np.corrcoef(C); off = R[np.triu_indices(len(C), 1)]
    same = [R[i, k] for i in range(len(C)) for k in range(i + 1, len(C)) if np.sign(vc[passes[i][0], j]) == np.sign(vc[passes[k][0], j])]
    G = np.abs(np.fft.rfft((C - C.mean(1, keepdims=True)).mean(0))); fr = np.fft.rfftfreq(len(grid), grid[1] - grid[0])
    k = 1 + np.argmax(G[1:]); period = 1 / fr[k]
    ax[1, c].plot(1 / fr[1:60], G[1:60]); ax[1, c].set_xlabel("spatial period [deg of joint]"); ax[1, c].set_title(f"{nm[j]}: peak at {period:.2f} deg", fontsize=9)
    ax[0, c].set_title(f"{nm[j]}: ripple vs joint angle, corr same-direction passes {np.mean(same):.2f}", fontsize=8)
    ax[0, c].set_xlabel("joint angle [deg]"); ax[0, c].legend(fontsize=6)
    print(f"{nm[j]:12s} passes {len(C)}  correlation between passes (same direction) {np.mean(same):+.2f}, all {np.mean(off):+.2f};  dominant spatial period {period:.2f} deg")
ax[0, 0].set_ylabel("position ripple [deg]")
plt.tight_layout()
if len(sys.argv) > 2: plt.savefig(sys.argv[2], dpi=90)
