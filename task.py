"""Min-jerk trajectory, pick&place sequencer, and the cobot supervisor (AUTO / HOLD / COMPLIANT / RETURN_HOME)."""
import numpy as np
from enum import Enum

class Mode(Enum):
    AUTO = 1; HOLD = 2; COMPLIANT = 3; RETURN_HOME = 4

RAMP = 0.3                                     # fraction of a move spent speeding up (and slowing down)

def profile(u, r=RAMP):
    """Smooth trapezoid on u in [0,1]: cosine speed ramps (acceleration continuous), constant cruise.
       Returns h(u) (0..1) and dh/du. Peak dh/du = 1/(1-r) = 1.43 for r=0.3 (min-jerk: 1.875),
       so far less time is spent crawling at low speed (where the gearboxes stick)."""
    u = min(max(u, 0.0), 1.0); V = 1.0 / (1.0 - r)
    if u < r:
        return V * (u / 2 - r / (2 * np.pi) * np.sin(np.pi * u / r)), V * (1 - np.cos(np.pi * u / r)) / 2
    if u > 1 - r:
        w = 1 - u; return 1 - V * (w / 2 - r / (2 * np.pi) * np.sin(np.pi * w / r)), V * (1 - np.cos(np.pi * w / r)) / 2
    return V * r / 2 + V * (u - r), V

class Trajectory:
    """Point-to-point move with the smooth trapezoid profile; phase advances by dt*speed_scale
       -> smooth slow-down/stop/resume."""
    def __init__(self, q0, q1, vmax):
        self.q0, self.q1 = np.array(q0), np.array(q1)
        self.T = max(1.0, float(np.max(np.abs(self.q1 - self.q0) / vmax)) / (1.0 - RAMP))
        self.s = 0.0
    @property
    def done(self): return self.s >= 1.0
    def step(self, dt, scale):
        self.s = min(1.0, self.s + dt * scale / self.T)
        h, dh = profile(self.s)
        return self.q0 + (self.q1 - self.q0) * h, (self.q1 - self.q0) * dh / self.T * scale

class ViaTrajectory:
    """Smooth path through several poses WITHOUT stopping at the intermediate ones.
    Quintic segments with position, velocity and acceleration continuous (acceleration 0 at the poses).
    Velocity at an intermediate pose = blend * average of the neighbouring segment slopes, and 0 for a joint
    that reverses direction there (no overshoot). Endpoints start and stop at rest. Phase advances by
    dt * scale, so slowing down / pausing / resuming stays smooth like Trajectory."""
    def __init__(self, points, vmax, blend=0.8, tmin=0.8, snap_deg=2.0, amax=3.0):
        P = [np.array(p, float) for p in points]; self.P = P; n = len(P) - 1
        self.T = [max(tmin, 1.6 * float(np.max(np.abs(P[i + 1] - P[i]) / vmax))) for i in range(n)]
        V = [np.zeros_like(P[0]) for _ in P]
        for i in range(1, n):
            a = (P[i] - P[i - 1]) / self.T[i - 1]; b = (P[i + 1] - P[i]) / self.T[i]
            v = blend * 0.5 * (a + b); v[np.sign(a) * np.sign(b) <= 0] = 0.0; V[i] = v
        self.V = V
        # sample the geometric path, then re-time it: l = "time at full speed" along the path
        Q, segid = [], []
        for i, T in enumerate(self.T):
            for u in np.linspace(0, 1, 300, endpoint=(i == n - 1)):
                Q.append(self._eval(i, u, T)[0]); segid.append(i)
        Q = np.array(Q); vmax = np.asarray(vmax, float)
        start, end = Q[0], Q[-1]
        tiny = (np.max(np.abs(Q - start), axis=0) < np.radians(snap_deg)) & (np.abs(end - start) < np.radians(snap_deg))
        self.tiny, self.q_start, self.q_end, self.snap_T = tiny, start, end, 0.5
        dl = np.max(np.abs(np.diff(Q[:, ~tiny], axis=0)) / vmax[~tiny], axis=1) if np.any(~tiny) else np.zeros(len(Q) - 1)
        l = np.concatenate([[0.0], np.cumsum(np.maximum(dl, 1e-9))])
        self.Q, self.l, self.L, self.segid = Q, l, l[-1], np.array(segid)
        self.dQ = np.gradient(Q, l, axis=0)
        # --- time-parameterisation with speed AND acceleration limits (forward / backward pass) ---
        # l = "time at full speed" along the path, so dq/dl <= vmax and the path speed sdot = dl/dt <= 1.
        # Joint accel  qdd = q''(l) sdot^2 + q'(l) sddot  must stay below amax: limit sdot at tight turns
        # (curvature term) and the path acceleration sddot (tangent term). Then start/stop at rest.
        amax = np.asarray(amax, float) if np.ndim(amax) else np.full(Q.shape[1], float(amax))
        ddQ = np.gradient(self.dQ, l, axis=0)
        k = np.ones(len(l))
        for j in np.flatnonzero(~tiny):
            k = np.minimum(k, np.sqrt(amax[j] / np.maximum(np.abs(ddQ[:, j]), 1e-9)))
        a_s = float(np.min(amax[~tiny] / np.maximum(np.max(np.abs(self.dQ[:, ~tiny]), axis=0), 1e-9))) if np.any(~tiny) else 1.0
        sd = np.minimum(k, 1.0); sd[0] = sd[-1] = 0.0
        dls = np.diff(l)
        for i in range(1, len(l)):  sd[i] = min(sd[i], np.sqrt(sd[i - 1] ** 2 + 2 * a_s * dls[i - 1]))
        for i in range(len(l) - 2, -1, -1): sd[i] = min(sd[i], np.sqrt(sd[i + 1] ** 2 + 2 * a_s * dls[i]))
        w = 15; sd = np.convolve(np.pad(sd, w, mode="edge"), np.ones(2 * w + 1) / (2 * w + 1), mode="same")[w:-w]   # limit jerk
        sd[0] = sd[-1] = 0.0
        dt_seg = 2 * dls / np.maximum(sd[1:] + sd[:-1], 1e-6)
        self.tl = np.concatenate([[0.0], np.cumsum(dt_seg)]); self.sd = sd
        self.Ttot = max(tmin, self.tl[-1]); self.t = 0.0; self.seg = 0
    @property
    def done(self): return self.t >= self.Ttot
    def _eval(self, i, u, T):
        p0, p1, v0, v1 = self.P[i], self.P[i + 1], self.V[i] * T, self.V[i + 1] * T     # tangents in phase units
        h00 = 1 - 10*u**3 + 15*u**4 - 6*u**5; h01 = 10*u**3 - 15*u**4 + 6*u**5
        h10 = u - 6*u**3 + 8*u**4 - 3*u**5;   h11 = -4*u**3 + 7*u**4 - 3*u**5
        d00 = -30*u**2 + 60*u**3 - 30*u**4;   d01 = -d00
        d10 = 1 - 18*u**2 + 32*u**3 - 15*u**4; d11 = -12*u**2 + 28*u**3 - 15*u**4
        return h00*p0 + h01*p1 + h10*v0 + h11*v1, (d00*p0 + d01*p1 + d10*v0 + d11*v1) / T
    def step(self, dt, scale):
        self.t = min(self.Ttot, self.t + dt * scale)
        lnow = float(np.interp(self.t, self.tl, self.l)); ldot = float(np.interp(lnow, self.l, self.sd))
        k = min(max(int(np.searchsorted(self.l, lnow)), 1), len(self.l) - 1); self.seg = int(self.segid[k])
        f = (lnow - self.l[k - 1]) / max(self.l[k] - self.l[k - 1], 1e-12)          # one lookup, all joints
        q = self.Q[k - 1] + f * (self.Q[k] - self.Q[k - 1])
        qd = (self.dQ[k - 1] + f * (self.dQ[k] - self.dQ[k - 1])) * ldot
        if np.any(self.tiny):                    # tiny moves: done quickly at the start instead of creeping
            hs, dhs = profile(self.t / self.snap_T)
            q[self.tiny] = self.q_start[self.tiny] + (self.q_end[self.tiny] - self.q_start[self.tiny]) * hs
            qd[self.tiny] = (self.q_end[self.tiny] - self.q_start[self.tiny]) * dhs / self.snap_T
        return q, qd * scale

class PickPlace:
    """Sequence: home -> above_pick -> pick -> grip -> above_pick -> above_place -> place -> release -> home.
       Pick pose is replaced by IK on the camera-detected object if available."""
    def __init__(self, cfg, model):
        self.wp = {k: np.array(v) for k, v in cfg["waypoints"].items()}
        self.model, self.vmax = model, np.array(cfg["limits"]["v_max"])
        self.grip_wait = cfg.get("gripper", {}).get("wait_s", 1.0)
        self.blend = cfg.get("path", {}).get("blend", 0.8)
        # continuous paths between grips: it only stops at pick, place and home
        self.steps = [("grip", 1.0), ("path", ["above_pick", "pick"]), ("grip", 0.0),
                      ("path", ["above_pick", "above_place", "place"]), ("grip", 1.0),
                      ("path", ["above_place", "home"])]
        self.i = 0; self.traj = None; self.wait = 0.0; self.gripper_cmd = None
        self.settle = None             # waypoint we arrived at; main settles on it before advancing
    def finished(self): return self.i >= len(self.steps)
    def retarget_objects(self, objects, q):
        for name, xyz in objects.items():
            above = self.model.ik_position(xyz + np.array([0, 0, 0.10]), q)
            grasp = self.model.ik_position(xyz + np.array([0, 0, 0.02]), q)
            if above is not None and grasp is not None:
                self.wp["above_pick"], self.wp["pick"] = above, grasp; return True
        return False
    def _goal(self, arg): return self.wp[arg[-1] if isinstance(arg, list) else arg]
    def _new_traj(self, q, arg):
        if isinstance(arg, list): return ViaTrajectory([q] + [self.wp[a] for a in arg], self.vmax, self.blend)
        return Trajectory(q, self.wp[arg], self.vmax)
    def current_goal(self):
        kind, arg = self.steps[self.i]; return self._goal(arg) if kind != "grip" else None
    def step(self, q_start, dt, scale):
        """returns q_ref, qd_ref or None if finished"""
        if self.finished(): return None
        kind, arg = self.steps[self.i]
        if kind == "grip":
            self.gripper_cmd = arg; self.wait += dt
            if self.wait > self.grip_wait: self.wait = 0; self.i += 1; self.traj = None
            return q_start, np.zeros_like(q_start)
        if self.settle is not None: return self.settle.copy(), np.zeros_like(q_start)
        if self.traj is None: self.traj = self._new_traj(q_start, arg)
        q, qd = self.traj.step(dt, scale)
        if self.traj.done: self.settle = np.array(self._goal(arg), float)
        return q, qd
    def settle_name(self):
        a = self.steps[self.i][1]; return a[-1] if isinstance(a, list) else a
    def settle_tol(self):  return np.radians(1.0 if self.settle_name() in ("pick", "place") else 2.5)
    def advance(self): self.i += 1; self.traj = None; self.settle = None
    def replan_from(self, q):
        """After a touch/pause: restart the current move from where the arm is now."""
        if not self.finished() and self.steps[self.i][0] != "grip":
            arg = self.steps[self.i][1]
            if isinstance(arg, list) and isinstance(self.traj, ViaTrajectory): arg = arg[self.traj.seg:]   # poses still ahead
            self.settle = None; self.traj = self._new_traj(q, arg)

class Supervisor:
    def __init__(self, cfg):
        s = cfg["supervisor"]; self.cfg = s
        self.mode = Mode.AUTO; self.quiet = 0.0; self.human_close = 0.0
    def update(self, tau_eff, human_dist, dt, stop_dist):
        touched = bool(np.any(np.abs(tau_eff) > np.asarray(self.cfg["contact_thr_nm"])))
        close = human_dist is not None and human_dist < stop_dist
        self.human_close = self.human_close + dt if close else 0.0
        prev = self.mode
        if touched:
            self.mode, self.quiet = Mode.COMPLIANT, 0.0            # touch always wins -> float with the human
        elif self.mode == Mode.COMPLIANT:
            self.quiet += dt
            if self.quiet > self.cfg["release_time_s"]: self.mode = Mode.AUTO
        elif self.mode == Mode.RETURN_HOME: pass                    # finished by main loop
        elif close:
            self.mode = Mode.RETURN_HOME if self.human_close > self.cfg["return_home_on_human_s"] else Mode.HOLD
        else:
            self.mode = Mode.AUTO
        return self.mode, prev
