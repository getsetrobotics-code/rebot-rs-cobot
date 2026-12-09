"""Outer-loop ADMITTANCE: tau_ext -> motion offset.   M x'' + D x' + K x = tau_ext
   (Z = impedance = force-from-motion, Y = admittance = motion-from-force; the arm renders Y on top of a joint-Z inner loop.)"""
import numpy as np

class Admittance:
    def __init__(self, cfg, n, dt):
        a = cfg["admittance"]; self.n, self.dt = n, dt
        self.M = np.array(a["M"]); self.D = np.array(a["D"])
        self.K_auto = np.array(a["K_auto"]); self.K_free = a["K_free"]
        self.x_max = a["x_max"]; self.db = np.array(a["deadband"])
        self.alpha = 1 - np.exp(-2 * np.pi * a["lowpass_hz"] * dt)
        self.v_cap = cfg["limits"]["v_comp_max"]
        self.x = np.zeros(n); self.xd = np.zeros(n); self.f = np.zeros(n)
    def filter(self, tau_ext):
        """Low-pass ONCE per control cycle (the original filtered twice: in main and again in step)."""
        self.f += self.alpha * (tau_ext - self.f); return self.f
    def effective(self):
        """Torque after deadband (ignores friction / model error)."""
        return np.sign(self.f) * np.maximum(np.abs(self.f) - self.db, 0.0)
    def step(self, compliant, lo=None, hi=None, K=None):
        """Integrate with the already-filtered torque. lo/hi = allowed range for x (joint limits),
           velocity is zeroed at any bound so it does not wind up against a limit."""
        tau = self.effective()
        if K is None: K = self.K_free if compliant else self.K_auto
        xdd = (tau - self.D * self.xd - K * self.x) / self.M
        self.xd = np.clip(self.xd + xdd * self.dt, -self.v_cap, self.v_cap)
        x_new = self.x + self.xd * self.dt
        lo = -self.x_max if lo is None else np.maximum(lo, -self.x_max)
        hi = self.x_max if hi is None else np.minimum(hi, self.x_max)
        x_cl = np.clip(x_new, lo, hi)
        self.xd[x_cl != x_new] = 0.0
        self.x = x_cl
        return self.x, self.xd
    def reset(self): self.x[:] = 0; self.xd[:] = 0


class ShapedFollow:
    """Joint-space following with Jacobian-shaped virtual mass and damping (used while a human moves the arm).

    Plain joint admittance treats each joint on its own (diagonal M, D): the hand then moves up to ~50 deg away
    from the push and is several times easier to move in one direction than another. A full hand-space
    admittance needs a clean hand force, but the force estimated from motor currents is too noisy (2.9 N median,
    6-14 N peaks with nobody touching). So the push is still cleaned per joint (joint deadband), and then drives
        M(q) x'' + D(q) x' = tau_eff,   M(q) = J^T Mc J + m0 I,   D(q) = J^T Dc J + d0 I
    which makes the HAND behave like one mass-damper, the same in every direction (Mc, Dc diagonal in hand space)."""
    def __init__(self, cfg, model, dt):
        c = cfg["admittance"]["shaped"]; self.model, self.dt = model, dt
        self.Mc = np.diag([c["mass"]] * 3 + [c["inertia"]] * 3)
        self.Dc = np.diag([c["damping"]] * 3 + [c["rot_damping"]] * 3)
        self.d0 = c["reg_damping"]; self.m0 = self.d0 * c["mass"] / c["damping"]
        self.ramp = c.get("ramp_s", 0.4); self.t_on = 0.0; self.amax = c.get("acc_max", 2.5)
    def reset(self): self.t_on = 0.0
    def step(self, q, tau_eff, xd):
        J = self.model.jacobian6(q); n = J.shape[1]
        Mq = J.T @ self.Mc @ J + self.m0 * np.eye(n); Dq = J.T @ self.Dc @ J + self.d0 * np.eye(n)
        self.t_on += self.dt; s = min(self.t_on / self.ramp, 1.0); gain = s * s * (3 - 2 * s)   # smooth ramp-in
        xdd = np.linalg.solve(Mq, gain * tau_eff - Dq @ xd)
        peak = np.max(np.abs(xdd))
        if peak > self.amax: xdd *= self.amax / peak                     # acceleration limit, keeps the direction
        return xd + xdd * self.dt
