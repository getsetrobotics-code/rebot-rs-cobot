"""Robot model: gravity, inertia, Coriolis, Jacobian, IK. Pinocchio if URDF given, else numpy fallback."""
import numpy as np

class FallbackModel:
    """Diagonal-inertia model with no gravity. ONLY for simulation / smoke tests."""
    def __init__(self, n):
        self.n = n; self._M = np.diag([0.8, 0.8, 0.5, 0.2, 0.15, 0.1][:n])
    def gravity(self, q): return np.zeros(self.n)
    def mass(self, q): return self._M
    def coriolis_T_qd(self, q, qd): return np.zeros(self.n)
    def ee_pos(self, q): return np.array([0.3, 0.0, 0.3]) + 0.1 * np.sin(q[:3])
    def ik_position(self, target, q0): return None   # not available -> use waypoints

class PinocchioModel:
    def __init__(self, urdf, ee_frame, n, corr=None):
        import pinocchio as pin
        self.pin = pin
        self.m = pin.buildModelFromUrdf(urdf)
        if corr: self._correct(corr)
        self.d = self.m.createData()
        assert self.m.nq >= n, f"URDF has nq={self.m.nq}, expected >= {n}"
        self.n = n
        self.fid = self.m.getFrameId(ee_frame)
        if self.fid >= self.m.nframes: raise ValueError(f"frame {ee_frame} not in URDF")
    def _correct(self, c):
        """Mass/COM corrections identified on the real arm (scale mass + rotational inertia, shift COM)."""
        pin = self.pin
        def scale(i, s):
            I = self.m.inertias[i]; self.m.inertias[i] = pin.Inertia(I.mass * s, I.lever, I.inertia * s)
        scale(3, c.get("forearm_mass_scale", 1.0))                         # link3
        for i in range(4, self.m.njoints): scale(i, c.get("wrist_mass_scale", 1.0))   # link4..6 + gripper
        I = self.m.inertias[2]; lev = I.lever.copy(); lev[0] += c.get("link2_com_x_shift", 0.0)
        self.m.inertias[2] = pin.Inertia(I.mass, lev, I.inertia)
    def _full(self, q):
        qf = np.zeros(self.m.nq); qf[:self.n] = q; return qf
    def gravity(self, q):
        return self.pin.computeGeneralizedGravity(self.m, self.d, self._full(q))[:self.n]
    def mass(self, q):
        M = self.pin.crba(self.m, self.d, self._full(q))
        M = np.triu(M) + np.triu(M, 1).T
        return M[:self.n, :self.n]
    def coriolis_T_qd(self, q, qd):
        v = np.zeros(self.m.nv); v[:self.n] = qd
        C = self.pin.computeCoriolisMatrix(self.m, self.d, self._full(q), v)
        return (C.T @ v)[:self.n]
    def ee_pos(self, q):
        self.pin.forwardKinematics(self.m, self.d, self._full(q))
        self.pin.updateFramePlacements(self.m, self.d)
        return self.d.oMf[self.fid].translation.copy()
    def jacobian6(self, q):
        """6 x n frame Jacobian of the gripper (linear; angular), world-aligned axes."""
        qf = self._full(q); pin = self.pin
        pin.computeJointJacobians(self.m, self.d, qf); pin.updateFramePlacements(self.m, self.d)
        return pin.getFrameJacobian(self.m, self.d, self.fid, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, :self.n]
    def ik_position(self, target, q0, iters=200, damping=1e-2, tol=2e-3):
        """Damped-least-squares position-only IK, seeded at q0."""
        pin = self.pin; q = self._full(q0)
        for _ in range(iters):
            pin.forwardKinematics(self.m, self.d, q); pin.updateFramePlacements(self.m, self.d)
            err = target - self.d.oMf[self.fid].translation
            if np.linalg.norm(err) < tol: return q[:self.n]
            J = pin.computeFrameJacobian(self.m, self.d, q, self.fid,
                                         pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:3, :self.n]
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(3), err)
            q[:self.n] += 0.5 * dq
        return None

def load_model(cfg):
    if cfg.get("urdf_path"):
        return PinocchioModel(cfg["urdf_path"], cfg["ee_frame"], cfg["n_joints"], cfg.get("gravity_model"))
    print("[dynamics] No URDF -> FallbackModel (no gravity comp! sim only)")
    return FallbackModel(cfg["n_joints"])
