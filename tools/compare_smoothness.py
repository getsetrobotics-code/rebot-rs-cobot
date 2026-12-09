"""Before/after smoothness numbers for two mission logs.  python tools/compare_smoothness.py BEFORE.npy AFTER.npy"""
import sys, numpy as np
d = np.degrees
def stats(f):
    L = np.load(f); t = L[:, 0]; st = L[:, 1]; m = L[:, 2]; q = L[:, 3:9]; qd_ = L[:, 9:15]; te = L[:, 27:33]; T = L[:, 45:51]
    vc = np.gradient(qd_, t, axis=0); vm = np.gradient(q, t, axis=0); ac = np.gradient(vc, t, axis=0)
    run = (st == 0) & (m == 1); r = {}
    for j in range(4):
        mv = run & (np.abs(d(vc[:, j])) > 2)
        r[f"stall_j{j+1}"] = 100 * np.mean(np.abs(d(vm[mv, j])) < 0.5)
        r[f"speedratio_j{j+1}"] = np.std(d(vm[mv, j])) / max(np.std(d(vc[mv, j])), 1e-6)
        r[f"track_j{j+1}"] = np.mean(np.abs(d(qd_ - q)[mv, j]))
    e = np.flatnonzero((m[1:] == 3) & (m[:-1] != 3)) + 1
    r["pushes"] = len(e); r["onset_acc"] = np.mean([d(np.abs(ac[k:k + 25, :4]).max()) for k in e]) if len(e) else np.nan
    comp = m == 3
    r["follow_speed_std"] = np.std(d(vm[comp, 1:3])) if comp.any() else np.nan
    def episodes(mask, tmin=0.3):
        n, k = 0, 0
        while k < len(mask):
            if mask[k]:
                k0 = k
                while k < len(mask) and mask[k]: k += 1
                n += (t[min(k, len(t) - 1)] - t[k0]) > tmin
            k += 1
        return n
    still_m = np.abs(d(vm[:, :4])).max(1) < 0.5; still_c = np.abs(d(vc[:, :4])).max(1) < 0.3
    mins = run.sum() * np.median(np.diff(t)) / 60
    r["arm_standstills_per_min"] = episodes(still_m & run) / mins
    r["commanded_stops_per_min"] = episodes(still_c & run) / mins
    r["temp_max_elbow"] = T[:, 2].max(); r["duration"] = t[-1]
    return r
a, b = stats(sys.argv[1]), stats(sys.argv[2])
print(f"{'metric':32s} {'before':>9s} {'after':>9s}")
for k in a:
    print(f"{k:32s} {a[k]:9.2f} {b[k]:9.2f}")
