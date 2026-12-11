"""Speed-and-separation monitoring + torque/joint limits (ISO/TS 15066 idea, simplified)."""
import numpy as np

class Safety:
    def __init__(self, cfg):
        s = cfg["supervisor"]; L = cfg["limits"]
        self.stop, self.slow = s["stop_dist_m"], s["slow_dist_m"]
        self.qmin, self.qmax = np.array(L["q_min"]), np.array(L["q_max"])
        self.vmax, self.tau_max = np.array(L["v_max"]), np.array(L["tau_max"])
        self.estop_ratio = s["estop_tau_ratio"]
    def speed_scale(self, human_dist):
        if human_dist is None: return 1.0
        if human_dist <= self.stop: return 0.0
        if human_dist >= self.slow: return 1.0
        return (human_dist - self.stop) / (self.slow - self.stop)
    def clip_q(self, q): return np.clip(q, self.qmin, self.qmax)
    def clip_tau(self, tau): return np.clip(tau, -self.tau_max, self.tau_max)
    def estop_needed(self, tau_ext):
        return bool(np.any(np.abs(tau_ext) > self.estop_ratio * self.tau_max))
