"""Build per-joint ripple tables (position error vs joint angle, per direction) from the calibration sweep log.
   python tools/ripple_table.py logs/hold_....npy [out.npz] [png]"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
d = np.degrees; L = np.load(sys.argv[1]); t = L[:, 0]; q = d(L[:, 3:9]); qdes = d(L[:, 9:15])
vc = np.gradient(qdes, t, axis=0)
# (joint index, slow window, fast window) from the sweep timeline
W = {0: ((22, 54), (54, 66)), 3: ((66, 101), (101, 119)), 2: ((119, 142), (142, 158)), 1: ((158, 190), (190, 209))}
nm = {0: "base", 1: "shoulder", 2: "elbow", 3: "wrist pitch"}
def passes(j, win, sp):
    w = (t > win[0]) & (t < win[1]) & (np.abs(vc[:, j]) > 0.8 * sp)
    idx = np.flatnonzero(w); out = []
    for p in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
        if len(p) < 50: continue
        ang = q[p, j]; e = q[p, j] - qdes[p, j]; o = np.argsort(ang); out.append((np.sign(vc[p[0], j]), ang[o], e[o]))
    return out
def detrend(ang, e, width=6.0):
    """remove the slow part (moving average over `width` deg of angle): keeps the periodic ripple"""
    g = np.arange(ang.min(), ang.max(), 0.02); ei = np.interp(g, ang, e); k = max(int(width / 0.02), 1)
    sm = np.convolve(ei, np.ones(k) / k, mode="same"); return g, ei - sm, ei
tables = {}; fig, ax = plt.subplots(4, 2, figsize=(14, 11))
for r, j in enumerate([0, 3, 2, 1]):
    slow, fast = passes(j, W[j][0], 3.0), passes(j, W[j][1], 11.0)
    for c, sgn in enumerate((+1, -1)):
        S = [x for x in slow if x[0] == sgn]; F = [x for x in fast if x[0] == sgn]
        if not S: continue
        gs, rs, raw = detrend(S[0][1], S[0][2]); ax[r, c].plot(gs, rs, "tab:blue", lw=1, label="3 deg/s")
        txt = ""
        if F:
            gf, rf, _ = detrend(F[0][1], F[0][2]); ax[r, c].plot(gf, rf, "tab:red", lw=1, alpha=0.8, label="11 deg/s")
            lo, hi = max(gs.min(), gf.min()) + 3, min(gs.max(), gf.max()) - 3; gg = np.arange(lo, hi, 0.02)
            a, b = np.interp(gg, gs, rs), np.interp(gg, gf, rf); cc = np.corrcoef(a, b)[0, 1]
            txt = f"corr slow/fast {cc:+.2f}, p-p slow {np.ptp(a):.2f} fast {np.ptp(b):.2f} deg"
        ax[r, c].set_title(f"{nm[j]} {'+' if sgn > 0 else '-'} direction: {txt}", fontsize=8); ax[r, c].legend(fontsize=7)
        print(f"{nm[j]:12s} dir {'+' if sgn > 0 else '-'}: {txt}   range {gs.min():.1f}..{gs.max():.1f} deg")
        tables[f"j{j}_{'p' if sgn > 0 else 'm'}_ang"] = gs; tables[f"j{j}_{'p' if sgn > 0 else 'm'}_err"] = rs
for a in ax[-1]: a.set_xlabel("joint angle [deg]")
plt.tight_layout()
if len(sys.argv) > 3: plt.savefig(sys.argv[3], dpi=85)
if len(sys.argv) > 2: np.savez(sys.argv[2], **tables); print("saved", sys.argv[2])
