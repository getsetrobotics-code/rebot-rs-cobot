"""Momentum observer: estimates external joint torque (a human touch) with no F/T sensor.
   r = K * ( p - p0 - INT( tau_m + C^T qd - g - tau_fric + r ) ),  p = M(q) qd   ->  r ~ tau_ext
   tau_m must be the torque the motors really apply: on the real arm use the measured feedback torque
   (the MIT PD runs inside the motor, a Python-side recomputation is only an approximation)."""
import numpy as np

class MomentumObserver:
    def __init__(self, model, cfg, gravity_fn=None):
        self.model = model; self.K = cfg["gain"]
        self.g = gravity_fn or model.gravity
        self.fv = np.array(cfg["friction_viscous"]); self.fc = np.array(cfg["friction_coulomb"])
        self.vc = cfg.get("coulomb_vel", 0.1)   # rad/s; must stay above the velocity noise (~0.03 on the real arm)
        self.integral = None; self.p0 = None; self.r = np.zeros(len(self.fv))
    def reset(self):
        self.integral = None; self.p0 = None; self.r[:] = 0
    def update(self, q, qd, tau_applied, dt, qd_cmd=None):
        p = self.model.mass(q) @ qd
        if self.p0 is None:
            self.p0 = p.copy(); self.integral = np.zeros_like(p)
        vf = qd if qd_cmd is None else np.where(np.abs(qd) > self.vc, qd, qd_cmd)   # stuck: friction opposes the command
        fric = self.fv * qd + self.fc * np.tanh(vf / self.vc)
        beta = self.model.coriolis_T_qd(q, qd) - self.g(q) - fric
        self.integral += (tau_applied + beta + self.r) * dt
        self.r = self.K * (p - self.p0 - self.integral)
        return self.r.copy()
