"""Speed-and-separation monitoring + torque/joint limits (ISO/TS 15066 idea, simplified)."""
import numpy as np

class Safety:
    def __init__(self, cfg):
        s = cfg["supervisor"]; L = cfg["limits"]
        self.stop, self.slow = s["stop_dist_m"], s["slow_dist_m"]
        self.qmin, self.qmax = np.array(L["q_min"], float), np.array(L["q_max"], float)
        self.vmax, self.tau_max = np.array(L["v_max"]), np.array(L["tau_max"], float)
        self.estop_tau = np.array(s["estop_tau_nm"], float)
        self.trk_max, self.trk_time = L["track_err_max"], L["track_err_time_s"]; self._trk = 0.0

    def speed_scale(self, human_dist):
        if human_dist is None: return 1.0
        if human_dist <= self.stop: return 0.0
        if human_dist >= self.slow: return 1.0
        return (human_dist - self.stop) / (self.slow - self.stop)

    def clip_q(self, q_des, q_now):
        """Joint limits, but a joint that is already outside (e.g. resting on its stop just below the
           limit) may stay where it is: it can move back inside, never further out. No start-up jump."""
        lo = np.minimum(self.qmin, q_now); hi = np.maximum(self.qmax, q_now)
        return np.clip(q_des, lo, hi)

    def torque_safe_q(self, q_des, q, tau_ff, kp):
        """The motor computes tau = kp(q_des-q) + kd(...) + tau_ff itself, so clipping a Python-side tau
           does nothing on hardware. Limit the position error instead so kp*err + tau_ff <= tau_max."""
        room = np.maximum(self.tau_max - np.abs(tau_ff), 0.1 * self.tau_max)
        e = room / np.maximum(kp, 1e-6)
        return np.clip(q_des, q - e, q + e)

    def estop_needed(self, tau_ext):
        return bool(np.any(np.abs(tau_ext) > self.estop_tau))

    def tracking_fault(self, q_des, q, dt):
        self._trk = self._trk + dt if np.max(np.abs(q_des - q)) > self.trk_max else 0.0
        return self._trk > self.trk_time
