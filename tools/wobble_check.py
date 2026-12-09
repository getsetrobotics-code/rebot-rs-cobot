"""Joint wobble (2-4 Hz ringing of the motor position loop) before/after.  python tools/wobble_check.py A.npy B.npy [png]"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
names = ["base", "shoulder", "elbow", "wrist pitch"]; d = np.degrees
def spec(f):
    L = np.load(f); t = L[:, 0]; st = L[:, 1]; m = L[:, 2]; q = L[:, 3:9]; qd_ = L[:, 9:15]; dt = np.median(np.diff(t))
    vm = np.gradient(q, t, axis=0); vc = np.gradient(qd_, t, axis=0); err = vm - vc; run = (st == 0) & (m == 1)
    out = {}
    for j in range(4):
        seg = run & (np.abs(vc[:, j]) > np.radians(3)); idx = np.flatnonzero(seg)
        chunks = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1); P = None; n = 0
        for c in chunks:
            for s in range(0, len(c) - 64, 32):
                x = err[c[s:s+64], j]; x = x - x.mean(); X = np.abs(np.fft.rfft(x * np.hanning(64)))**2; P = X if P is None else P + X; n += 1
        f = np.fft.rfftfreq(64, dt)
        rms = d(np.sqrt(np.mean(err[seg, j]**2))) if seg.any() else np.nan
        band = (f >= 1.5) & (f <= 6)
        wob = d(np.sqrt(P[band].sum() / max(n, 1) / 64 * 2 / (np.hanning(64)**2).mean() / 64)) if P is not None else np.nan
        out[j] = (rms, f, (P / max(n, 1)) if P is not None else None, wob)
    return out
A, B = spec(sys.argv[1]), spec(sys.argv[2])
print(f"{'joint':12s} {'speed-error RMS deg/s':>24s} {'2-6 Hz wobble deg/s':>22s}")
for j in range(4):
    print(f"{names[j]:12s} {A[j][0]:10.2f} -> {B[j][0]:6.2f}      {A[j][3]:8.2f} -> {B[j][3]:6.2f}")
if len(sys.argv) > 3:
    fig, ax = plt.subplots(1, 4, figsize=(14, 3.2))
    for j in range(4):
        for R, lab, c in ((A, "before (kd low, damping ratio ~0.35)", "tab:red"), (B, "after (kd for damping ratio ~0.9)", "tab:green")):
            if R[j][2] is not None: ax[j].semilogy(R[j][1], R[j][2], c, label=lab)
        ax[j].set_title(names[j], fontsize=9); ax[j].set_xlabel("Hz"); ax[j].axvspan(1.5, 6, color="0.9")
    ax[0].set_ylabel("speed-error power"); ax[0].legend(fontsize=7)
    plt.suptitle("Joint wobble spectrum during the mission (grey = 1.5-6 Hz ringing band)", fontsize=10)
    plt.tight_layout(); plt.savefig(sys.argv[3], dpi=100)
