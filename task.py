"""Min-jerk trajectory, pick&place sequencer, and the cobot supervisor (AUTO / HOLD / COMPLIANT / RETURN_HOME)."""
import numpy as np
from enum import Enum

class Mode(Enum):
    AUTO = 1; HOLD = 2; COMPLIANT = 3; RETURN_HOME = 4

class Trajectory:
    """Min-jerk move whose phase advances by dt*speed_scale -> smooth slow-down/stop/resume."""
    def __init__(self, q0, q1, vmax):
        self.q0, self.q1 = np.array(q0), np.array(q1)
        self.T = max(1.0, 1.875 * float(np.max(np.abs(self.q1 - self.q0) / vmax)))
        self.s = 0.0
    @property
    def done(self): return self.s >= 1.0
    def step(self, dt, scale):
        self.s = min(1.0, self.s + dt * scale / self.T); s = self.s
        h = 10 * s**3 - 15 * s**4 + 6 * s**5
        dh = (30 * s**2 - 60 * s**3 + 30 * s**4) / self.T
        return self.q0 + (self.q1 - self.q0) * h, (self.q1 - self.q0) * dh * scale

class PickPlace:
    """Sequence: home -> above_pick -> pick -> grip -> above_pick -> above_place -> place -> release -> home.
       Pick pose is replaced by IK on the camera-detected object if available."""
    def __init__(self, cfg, model):
        self.wp = {k: np.array(v) for k, v in cfg["waypoints"].items()}
        self.model, self.vmax = model, np.array(cfg["limits"]["v_max"])
        self.grip_wait = cfg.get("gripper", {}).get("wait_s", 1.0)
        self.steps = [("grip", 1.0), ("move", "above_pick"), ("move", "pick"), ("grip", 0.0), ("move", "above_pick"),
                      ("move", "above_place"), ("move", "place"), ("grip", 1.0),
                      ("move", "above_place"), ("move", "home")]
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
    def current_goal(self):
        kind, arg = self.steps[self.i]; return self.wp[arg] if kind == "move" else None
    def step(self, q_start, dt, scale):
        """returns q_ref, qd_ref or None if finished"""
        if self.finished(): return None
        kind, arg = self.steps[self.i]
        if kind == "grip":
            self.gripper_cmd = arg; self.wait += dt
            if self.wait > self.grip_wait: self.wait = 0; self.i += 1; self.traj = None
            return q_start, np.zeros_like(q_start)
        if self.settle is not None: return self.settle.copy(), np.zeros_like(q_start)
        if self.traj is None: self.traj = Trajectory(q_start, self.wp[arg], self.vmax)
        q, qd = self.traj.step(dt, scale)
        if self.traj.done: self.settle = np.array(self.wp[arg], float)
        return q, qd
    def settle_name(self): return self.steps[self.i][1]
    def settle_tol(self):  return np.radians(1.0 if self.settle_name() in ("pick", "place") else 2.5)
    def advance(self): self.i += 1; self.traj = None; self.settle = None
    def replan_from(self, q):
        """After a touch/pause: restart the current move from where the arm is now."""
        if not self.finished() and self.steps[self.i][0] == "move":
            self.settle = None
            self.traj = Trajectory(q, self.wp[self.steps[self.i][1]], self.vmax)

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
