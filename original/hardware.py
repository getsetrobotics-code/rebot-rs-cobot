"""Hardware abstraction. The control stack only talks to ArmInterface."""
import time, numpy as np

class ArmInterface:
    def enable(self): ...
    def disable(self): ...
    def read(self):            # -> (q, qd) rad, rad/s
        raise NotImplementedError
    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):   # MIT-mode impedance command
        raise NotImplementedError
    def set_gripper(self, opening: float): ...            # 0 closed .. 1 open

class SimArm(ArmInterface):
    """Simple joint-space simulator. Lets you test 'touch' with inject_torque()."""
    def __init__(self, model, n, dt):
        self.model, self.n, self.dt = model, n, dt
        self.q = np.array([0.0, 0.3, 0.8, 0, 0.5, 0.0][:n]); self.qd = np.zeros(n)
        self.ext = np.zeros(n); self.gripper = 1.0
    def inject_torque(self, tau): self.ext = np.asarray(tau, float)   # simulated human push
    def read(self): return self.q.copy(), self.qd.copy()
    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):
        tau = kp * (q_des - self.q) + kd * (qd_des - self.qd) + tau_ff
        g = self.model.gravity(self.q)
        qdd = np.linalg.solve(self.model.mass(self.q),
                              tau + self.ext - g - 0.2 * self.qd)
        self.qd += qdd * self.dt; self.q += self.qd * self.dt
        return tau
    def set_gripper(self, opening): self.gripper = opening

class MotorBridgeArm(ArmInterface):
    """
    Adapter for reBot Arm B601-RS (RobStride RS00/RS06 over CAN, Seeed 'motorbridge' SDK).
    !! I could not verify the motorbridge API from here. Fill the 4 TODO spots using
    !! example/0x01rs06_test.py and the MIT-mode demo (3_mit_control.py) from Seeed's repo,
    !! and set hardware_yaml: rebotarm_rs.yaml (otherwise Damiao protocol is used and RS motors fail).
    Check: joint zero offsets, rotation signs, gear ratios, per-motor kp/kd/torque ranges.
    """
    def __init__(self, n, cfg):
        self.n, self.cfg = n, cfg
        self.sign = np.ones(n)        # TODO: +1/-1 per joint to match URDF convention
        self.offset = np.zeros(n)     # TODO: zero offsets (rad)
        # TODO(1): open CAN (e.g. can0 @ 1Mbps via CANable) and create the 6 RS motor handles
    def enable(self):
        raise NotImplementedError("TODO(2): enable motors in MIT mode")
    def disable(self):
        pass  # TODO(3): disable motors / send zero torque
    def read(self):
        raise NotImplementedError("TODO(4a): read position & velocity of each motor")
    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):
        raise NotImplementedError("TODO(4b): per motor send (pos, vel, kp, kd, torque_ff); apply sign/offset")
    def set_gripper(self, opening):
        pass  # TODO: gripper command

def make_arm(cfg, model):
    dt = 1.0 / cfg["rate_hz"]
    if cfg["backend"] == "sim": return SimArm(model, cfg["n_joints"], dt)
    return MotorBridgeArm(cfg["n_joints"], cfg)
