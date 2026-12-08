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
    def step(self, compliant, lo=None, hi=None):
        """Integrate with the already-filtered torque. lo/hi = allowed range for x (joint limits),
           velocity is zeroed at any bound so it does not wind up against a limit."""
        tau = self.effective()
        K = self.K_free if compliant else self.K_auto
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
