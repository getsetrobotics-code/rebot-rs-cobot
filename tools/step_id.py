"""Identify each joint's real frequency and damping from quick 3 deg steps (hold stage, k <joint> <deg>).
   python tools/step_id.py logs/hold_....npy "25:1,28:1,..." [png]"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
L = np.load(sys.argv[1]); t = L[:, 0]; q = L[:, 3:9]; qdes = L[:, 9:15]; d = np.degrees
steps = [(float(a), int(b)) for a, b in (s.split(":") for s in sys.argv[2].split(","))]
kp = np.array([120, 150, 150, 50, 30, 20.0]); kd = np.array([5.9, 10.0, 11.0, 2.4, 1.0, 0.5])
names = {1: "base", 2: "shoulder", 3: "elbow", 4: "wrist pitch"}
res = {}; fig, ax = plt.subplots(1, 4, figsize=(15, 3.4))
for t0, j in steps:
    j0 = j - 1; w = (t >= t0 - 0.2) & (t <= t0 + 2.5); tt = t[w] - t0
    y = d(q[w, j0]); yc = d(qdes[w, j0]); y0 = y[tt < 0].mean(); yf = yc[-1]; A = yf - y0
    yn = (y - y0) / A                                        # normalised: 0 -> 1
    after = tt > 0.12                                        # step command lasts 0.12 s
    os_ = max(yn[after].max() - 1.0, 0.0)
    final_err = d(np.radians(1)) * 0 + (y[-40:].mean() - yf)  # deg left at the end (friction holds it)
    # damped frequency from zero crossings of (y - final) after the peak
    e = yn[after] - yn[after][-40:].mean(); ta = tt[after]; zc = ta[1:][np.diff(np.sign(e)) != 0]
    fd = 1 / (2 * np.mean(np.diff(zc[:4]))) if len(zc) >= 3 else np.nan
    band = np.abs(yn[after] - yn[after][-40:].mean()) > 0.05
    ts = ta[np.flatnonzero(band)[-1]] if band.any() else 0.0
    zeta = -np.log(os_) / np.sqrt(np.pi**2 + np.log(os_)**2) if os_ > 0.01 else 1.0
    res.setdefault(j, []).append((os_, fd, zeta, ts, final_err))
    ax[[1, 4, 3, 2].index(j)].plot(tt, yn, lw=1)
for j, a in zip([1, 4, 3, 2], ax):
    a.axhline(1, color="k", lw=0.6); a.set_title(names[j], fontsize=9); a.set_xlabel("s after step"); a.set_ylim(-0.3, 1.8)
ax[0].set_ylabel("normalised response (1 = target)")
plt.suptitle("Quick 3 deg steps on the real arm (each line = one step)", fontsize=10); plt.tight_layout()
if len(sys.argv) > 3: plt.savefig(sys.argv[3], dpi=100)
print(f"{'joint':12s} {'overshoot':>10s} {'ring freq':>10s} {'damping ratio':>14s} {'settle 5%':>10s} {'end error':>10s}   -> inertia_eff, kd for zeta 0.9")
for j in sorted(res):
    r = np.array(res[j]); os_, fd, z, ts, fe = np.nanmean(r, axis=0)
    wd = 2 * np.pi * fd if np.isfinite(fd) else np.nan
    wn = wd / np.sqrt(max(1 - z**2, 0.05)) if np.isfinite(wd) else np.nan
    Ieff = kp[j - 1] / wn**2 if np.isfinite(wn) else np.nan
    kd09 = 2 * 0.9 * np.sqrt(kp[j - 1] * Ieff) if np.isfinite(Ieff) else np.nan
    print(f"{names[j]:12s} {100*os_:9.0f}% {fd:9.1f}Hz {z:14.2f} {ts:9.2f}s {fe:+9.2f}deg   -> I_eff {Ieff:.3f}, kd {kd09:.1f} (now {kd[j-1]})")
