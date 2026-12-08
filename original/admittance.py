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
    def filtered(self, tau_ext):
        self.f += self.alpha * (tau_ext - self.f); return self.f
    def effective(self):
        """Torque after deadband (ignores friction / model error)."""
        return np.sign(self.f) * np.maximum(np.abs(self.f) - self.db, 0.0)
    def step(self, tau_ext, compliant):
        self.filtered(tau_ext); tau = self.effective()
        K = self.K_free if compliant else self.K_auto
        xdd = (tau - self.D * self.xd - K * self.x) / self.M
        self.xd = np.clip(self.xd + xdd * self.dt, -self.v_cap, self.v_cap)
        self.x = np.clip(self.x + self.xd * self.dt, -self.x_max, self.x_max)
        return self.x, self.xd
    def reset(self): self.x[:] = 0; self.xd[:] = 0
