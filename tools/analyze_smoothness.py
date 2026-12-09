"""Jerkiness analysis of a mission log: torques (empty / carrying / push), stick-slip, push transitions.
   python tools/analyze_smoothness.py logs/auto_motorbridge_....npy [prefix]"""
import sys, os, numpy as np, yaml, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, os.getcwd())
f = sys.argv[1]; pre = sys.argv[2] if len(sys.argv) > 2 else "analysis"
cfg = yaml.safe_load(open("config.yaml")); P = yaml.safe_load(open("taught_poses.yaml"))
L = np.load(f); t = L[:, 0]; st = L[:, 1]; mode = L[:, 2]; q = L[:, 3:9]; qdes = L[:, 9:15]
tm = L[:, 21:27]; te = L[:, 27:33]; g = L[:, 33:39]; d = np.degrees
vcmd = np.gradient(qdes, t, axis=0); vmeas = np.gradient(q, t, axis=0)
near = lambda k, tol=2.5: d(np.abs(q - np.array(P[k])).max(1)) < tol
# phases: carrying = from leaving pick to arriving at place (per cycle)
pk = np.flatnonzero(near("pick")); pl = np.flatnonzero(near("place"))
carry = np.zeros(len(t), bool); pick_times = []
i = 0
while i < len(pk):
    j0 = pk[i]; nxt = pl[pl > j0]
    if not len(nxt): break
    j1 = nxt[0]; last_pick = pk[(pk > j0) & (pk < j1)]; s = last_pick[-1] if len(last_pick) else j0
    carry[s:j1] = True; pick_times.append((t[s], t[j1])); i = np.searchsorted(pk, j1)
comp = mode == 3; run = st == 0
empty = run & ~carry & ~comp & (mode == 1)
loaded = run & carry & ~comp
print("carrying windows (s):", [(round(a), round(b)) for a, b in pick_times])
names = ["base", "shoulder", "elbow", "wrist pitch"]
print("\nmean |motor torque| / |estimated external| [Nm]   empty | carrying | while pushed")
for j in range(4):
    print(f"  j{j+1} {names[j]:11s} tau_meas {np.mean(np.abs(tm[empty, j])):.2f} | {np.mean(np.abs(tm[loaded, j])):.2f} | {np.mean(np.abs(tm[comp, j])):.2f}"
          f"    tau_ext {np.mean(np.abs(te[empty, j])):.2f} | {np.mean(np.abs(te[loaded, j])):.2f} | {np.mean(np.abs(te[comp, j])):.2f}")
# same-pose comparison: above_pick going down (empty) vs coming up (carrying)
# --- figure 1: whole run torques with phases ---
fig, ax = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
for j in range(4):
    a = ax[j]
    for w, c in [(carry & run, "tab:green"), (comp, "tab:orange")]:
        a.fill_between(t, 0, 1, where=w, transform=a.get_xaxis_transform(), color=c, alpha=0.18, lw=0)
    a.plot(t, tm[:, j], "k", lw=0.8, label="measured motor torque")
    a.plot(t, g[:, j], "tab:blue", lw=0.9, ls="--", label="model gravity g(q)")
    a.plot(t, te[:, j], "tab:red", lw=0.8, label="estimated external torque (push)")
    a.set_ylabel(f"j{j+1} {names[j]}\n[Nm]", fontsize=8)
ax[0].legend(fontsize=7, ncol=3, loc="upper right")
ax[0].set_title("Torques over the recorded mission. White = moving empty, green = carrying the cube, orange = being pushed (COMPLIANT)", fontsize=9)
ax[-1].set_xlabel("time [s]"); plt.tight_layout(); plt.savefig(f"media/{pre}_torques.png", dpi=100); plt.close()
# --- figure 2: stick-slip zoom (elbow) ---
mv = run & (mode == 1)
seg = np.flatnonzero(mv & (np.abs(d(vcmd[:, 2])) > 3))
s0 = t[seg[len(seg) // 3]] - 2; s1 = s0 + 10; w = (t > s0) & (t < s1)
fig, ax = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
ax[0].plot(t[w], d(qdes[w, 2]), "k--", lw=1, label="commanded"); ax[0].plot(t[w], d(q[w, 2]), "tab:green", lw=1.4, label="measured")
ax[0].set_ylabel("elbow angle [deg]"); ax[0].legend(fontsize=8)
ax[1].plot(t[w], d(vcmd[w, 2]), "k--", lw=1, label="commanded"); ax[1].plot(t[w], d(vmeas[w, 2]), "tab:green", lw=1, label="measured")
ax[1].set_ylabel("elbow speed [deg/s]"); ax[1].legend(fontsize=8)
ax[2].plot(t[w], tm[w, 2] - g[w, 2], "tab:purple", lw=1); ax[2].set_ylabel("motor torque - gravity\n[Nm] (= friction fight)")
ax[2].set_xlabel("time [s]"); ax[0].set_title("Stick-slip on the elbow during a mission move: it stalls, torque builds, then it jumps", fontsize=9)
plt.tight_layout(); plt.savefig(f"media/{pre}_stickslip.png", dpi=100); plt.close()
# --- figure 3: a push transition ---
e = np.flatnonzero((mode[1:] == 3) & (mode[:-1] != 3)) + 1
if len(e):
    k = e[min(1, len(e) - 1)]; w = (t > t[k] - 2) & (t < t[k] + 8); j = int(np.argmax(np.abs(te[k])))
    fig, ax = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    for a in ax: a.fill_between(t[w], 0, 1, where=comp[w], transform=a.get_xaxis_transform(), color="tab:orange", alpha=0.18, lw=0)
    ax[0].plot(t[w], te[w, j], "tab:red", lw=1); ax[0].set_ylabel(f"push estimate j{j+1} [Nm]")
    dbA, dbG, thr = cfg["admittance"]["deadband_auto"][j], cfg["admittance"]["deadband"][j], cfg["supervisor"]["contact_thr_nm"][j]
    for y, c, lab in [(dbA + thr, "k", "touch threshold"), (dbA, "tab:gray", "mission deadband"), (dbG, "tab:blue", "follow deadband")]:
        ax[0].axhline(np.sign(te[k, j]) * y, color=c, ls=":", lw=1, label=lab)
    ax[0].legend(fontsize=7)
    ax[1].plot(t[w], d(vcmd[w, j]), "k--", lw=1, label="commanded"); ax[1].plot(t[w], d(vmeas[w, j]), "tab:green", lw=1, label="measured")
    ax[1].set_ylabel(f"j{j+1} speed [deg/s]"); ax[1].legend(fontsize=8)
    acc = np.gradient(vcmd[:, j], t); ax[2].plot(t[w], d(acc[w]), "k", lw=1); ax[2].set_ylabel("commanded accel\n[deg/s^2]")
    ax[2].set_xlabel("time [s]"); ax[0].set_title("A push: detection, following (orange), release and return", fontsize=9)
    plt.tight_layout(); plt.savefig(f"media/{pre}_push.png", dpi=100); plt.close()
    # step size at touch onset and at release
    for kk in e:
        r = kk + np.flatnonzero(mode[kk:] != 3)[0] if np.any(mode[kk:] != 3) else len(t) - 1
        jj = int(np.argmax(np.abs(te[kk])))
        a_on = np.max(np.abs(np.gradient(vcmd[:, jj], t)[kk:kk + 15])); a_off = np.max(np.abs(np.gradient(vcmd[:, jj], t)[r:r + 15]))
        print(f"push at {t[kk]:6.1f}s joint{jj+1}: peak commanded accel after touch {d(a_on):6.0f} deg/s^2, after release {d(a_off):6.0f} deg/s^2")
print("wrote", [f"media/{pre}_{n}.png" for n in ("torques", "stickslip", "push")])
