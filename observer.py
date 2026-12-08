"""Momentum observer: estimates external joint torque (a human touch) with no F/T sensor.
   r = K * ( p - p0 - INT( tau_m + C^T qd - g - tau_fric + r ) ),  p = M(q) qd   ->  r ~ tau_ext"""
import numpy as np

class MomentumObserver:
    def __init__(self, model, cfg):
        self.model = model; self.K = cfg["gain"]
        self.fv = np.array(cfg["friction_viscous"]); self.fc = np.array(cfg["friction_coulomb"])
        self.integral = None; self.p0 = None; self.r = np.zeros(len(self.fv))
    def update(self, q, qd, tau_applied, dt):
        p = self.model.mass(q) @ qd
        if self.p0 is None:
            self.p0 = p.copy(); self.integral = np.zeros_like(p)
        fric = self.fv * qd + self.fc * np.tanh(qd / 0.02)
        beta = self.model.coriolis_T_qd(q, qd) - self.model.gravity(q) - fric
        self.integral += (tau_applied + beta + self.r) * dt
        self.r = self.K * (p - self.p0 - self.integral)
        return self.r.copy()
