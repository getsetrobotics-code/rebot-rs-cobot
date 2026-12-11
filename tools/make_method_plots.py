"""Make the two METHOD.md figures from real logs.
   python tools/make_method_plots.py   (run from the repo root, needs logs/ and config.yaml)"""
import sys, os, numpy as np, yaml, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.getcwd())
from dynamics import load_model

cfg = yaml.safe_load(open("config.yaml")); os.makedirs("media", exist_ok=True)
d = np.degrees

# ---------- Figure 1: one push during the recorded mission ----------
L = np.load("logs/auto_motorbridge_20261209_222841.npy")
t = L[:, 0]; mode = L[:, 2]; q = L[:, 3:9]; qdes = L[:, 9:15]; te = L[:, 27:33]
a, b = 140.0, 178.0; w = (t > a) & (t < b); tt = t[w] - a
db = np.array(cfg["admittance"]["deadband_auto"]); thr = np.array(cfg["supervisor"]["contact_thr_nm"])
fig, ax = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
comp = mode[w] == 3
for axx in ax:
    axx.fill_between(tt, 0, 1, where=comp, transform=axx.get_xaxis_transform(), color="tab:orange", alpha=0.18, lw=0)
for j, c in [(1, "tab:blue"), (2, "tab:green")]:
    ax[0].plot(tt, te[w, j], c, lw=1.2, label=f"joint {j+1} (shoulder)" if j == 1 else f"joint {j+1} (elbow)")
    ax[0].axhline(db[j] + thr[j], color=c, ls=":", lw=1); ax[0].axhline(-(db[j] + thr[j]), color=c, ls=":", lw=1)
ax[0].set_ylabel("estimated external\ntorque [Nm]"); ax[0].legend(loc="upper right", fontsize=8)
ax[0].set_title("A push during the mission (real log, 2026-12-09). Orange = COMPLIANT (following the hand); dotted = touch threshold", fontsize=10)
for j, c in [(1, "tab:blue"), (2, "tab:green")]:
    ax[1].plot(tt, d(q[w, j]), c, lw=1.4, label=f"joint {j+1} measured")
    ax[1].plot(tt, d(qdes[w, j]), c, ls="--", lw=1, label=f"joint {j+1} commanded")
ax[1].set_ylabel("joint angle [deg]"); ax[1].legend(loc="upper right", fontsize=8, ncol=2)
m = mode[w]; ax[2].step(tt, m, where="post", color="k", lw=1.2)
ax[2].set_yticks([1, 3]); ax[2].set_yticklabels(["AUTO\n(mission / return)", "COMPLIANT"]); ax[2].set_ylim(0.5, 3.5)
ax[2].set_xlabel(f"time [s] (from t = {a:.0f} s of the run)")
plt.tight_layout(); plt.savefig("media/method_push_follow_return.png", dpi=110); plt.close()

# ---------- Figure 2: gravity model, URDF vs identified, on still poses ----------
c0 = dict(cfg); c0 = yaml.safe_load(open("config.yaml")); c0.pop("gravity_model", None)
m_urdf = load_model(c0); m_fit = load_model(cfg)
rows = []
for f, win in [("hold_motorbridge_20261208_200153", [(6, 8), (11, 14), (19, 24), (27, 30), (33, 36)]),
               ("guide_motorbridge_20261208_213615", [(176, 205)])]:
    G = np.load(f"logs/{f}.npy")
    for lo, hi in win:
        s = (G[:, 0] > lo) & (G[:, 0] < hi); rows.append((G[s, 3:9].mean(0), G[s, 21:27].mean(0)))
labels = ["elbow 15", "elbow 30", "+ shoulder 15", "shoulder back", "elbow 15 again", "stretched (73 deg)"]
fig, ax = plt.subplots(1, 2, figsize=(11, 4))
for k, (j, name) in enumerate([(1, "shoulder (joint 2)"), (2, "elbow (joint 3)")]):
    meas = [r[1][j] for r in rows]; urdf = [m_urdf.gravity(r[0])[j] for r in rows]; fit = [m_fit.gravity(r[0])[j] for r in rows]
    x = np.arange(len(rows)); wdt = 0.27
    ax[k].bar(x - wdt, meas, wdt, label="measured motor torque", color="0.3")
    ax[k].bar(x, urdf, wdt, label="URDF model", color="tab:red", alpha=0.7)
    ax[k].bar(x + wdt, fit, wdt, label="identified model", color="tab:green", alpha=0.8)
    ax[k].set_xticks(x); ax[k].set_xticklabels(labels, rotation=30, ha="right", fontsize=8)
    ax[k].set_title(f"Gravity torque, {name}", fontsize=10); ax[k].set_ylabel("Nm"); ax[k].axhline(0, color="k", lw=0.6)
ax[0].legend(fontsize=8)
plt.tight_layout(); plt.savefig("media/method_gravity_model.png", dpi=110); plt.close()
print("wrote media/method_push_follow_return.png, media/method_gravity_model.png")
