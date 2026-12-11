"""Fit each joint's cogging torque as a periodic function of joint angle from the slow (3 deg/s) calibration sweeps.
   T_cog(theta) = kp * e(theta)   (quasi-static: e = q - q_des, direction lag removed)
   python tools/cogging_fit.py logs/hold_....npy cogging.yaml [png]"""
import sys, numpy as np, yaml, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.degrees; L = np.load(sys.argv[1]); t = L[:, 0]; q = d(L[:, 3:9]); qdes = d(L[:, 9:15])
vc = np.gradient(qdes, t, axis=0); kp = np.array([120, 150, 150, 50, 30, 20.0]); H = 4; LAG = 0.15
W = {0: (22, 54), 3: (66, 101), 2: (119, 142), 1: (158, 190)}   # slow sweeps
nm = {0: "base", 1: "shoulder", 2: "elbow", 3: "wrist pitch"}
out = {}; fig, ax = plt.subplots(4, 1, figsize=(12, 11))
for r, j in enumerate([0, 1, 2, 3]):
    w = (t > W[j][0]) & (t < W[j][1]) & (np.abs(vc[:, j]) > 2.4)
    idx = np.flatnonzero(w); A, E = [], []
    for p in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
        if len(p) < 200: continue
        s = np.sign(vc[p[0], j]); ang = q[p, j] - s * LAG; e = q[p, j] - qdes[p, j]
        o = np.argsort(ang); ang, e = ang[o], e[o]
        g = np.arange(ang.min(), ang.max(), 0.02); ei = np.interp(g, ang, e); k = int(6 / 0.02)
        ei = ei - np.convolve(ei, np.ones(k) / k, mode="same"); m = slice(k // 2, -k // 2)   # drop edges of the moving average
        A.append(g[m]); E.append(ei[m])
    A = np.concatenate(A); E = np.concatenate(E) * np.pi / 180 * kp[j]          # -> Nm
    best = None
    for P in np.arange(1.8, 3.6, 0.002):
        ph = 2 * np.pi * A / P; X = np.column_stack([f(k * ph) for k in range(1, H + 1) for f in (np.cos, np.sin)])
        c, res, *_ = np.linalg.lstsq(X, E, rcond=None); rr = np.sum((E - X @ c) ** 2)
        if best is None or rr < best[0]: best = (rr, P, c)
    rr, P, c = best; r2 = 1 - rr / np.sum((E - E.mean()) ** 2)
    out[j] = {"period_deg": float(round(P, 4)), "coef": [float(round(x, 5)) for x in c], "r2": float(round(r2, 3)),
              "fit_range_deg": [float(round(A.min(), 1)), float(round(A.max(), 1))]}
    ph = 2 * np.pi * A / P; X = np.column_stack([f(k * ph) for k in range(1, H + 1) for f in (np.cos, np.sin)])
    o = np.argsort(A); ax[r].plot(A[o], E[o], ".", ms=1, color="0.6", label="measured (slow sweeps, both directions)")
    gg = np.linspace(A.min(), A.max(), 2000); pg = 2 * np.pi * gg / P
    ax[r].plot(gg, np.column_stack([f(k * pg) for k in range(1, H + 1) for f in (np.cos, np.sin)]) @ c, "tab:red", lw=1.2, label=f"fit: period {P:.3f} deg, R^2 {r2:.2f}")
    ax[r].set_title(f"{nm[j]} cogging torque", fontsize=9); ax[r].set_ylabel("Nm"); ax[r].legend(fontsize=7, loc="upper right")
    print(f"{nm[j]:12s} period {P:.3f} deg  R^2 {r2:.2f}  amplitude p-p {np.ptp(X @ c):.2f} Nm  data {A.min():.1f}..{A.max():.1f} deg")
ax[-1].set_xlabel("joint angle [deg]"); plt.tight_layout()
if len(sys.argv) > 3: plt.savefig(sys.argv[3], dpi=85)
yaml.safe_dump({"cogging": {f"joint{j+1}": v for j, v in out.items()}}, open(sys.argv[2], "w"), sort_keys=False)
print("saved", sys.argv[2])
