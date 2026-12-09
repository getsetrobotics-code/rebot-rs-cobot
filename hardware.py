"""Hardware abstraction. The control stack only talks to ArmInterface.
   All angles/torques at this interface are in the URDF convention."""
import time, numpy as np


class ArmFault(RuntimeError):
    pass


class ArmInterface:
    read_only = False
    def enable(self, hold_cmd): ...            # hold_cmd(q) -> (q_des, qd_des, kp, kd, tau_ff)
    def disable(self): ...
    def read(self):                             # -> (q, qd, tau_measured)
        raise NotImplementedError
    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):
        raise NotImplementedError
    def health(self):                           # -> None if OK, else a fault string
        return None
    def info(self):                             # -> dict for printing (temps, status)
        return {}
    def set_gripper(self, opening: float): ...  # 0 closed .. 1 open
    def close(self): ...


class SimArm(ArmInterface):
    """Joint-space simulator. The MIT PD runs at `sub` x the loop rate, like the real motor firmware
       (one explicit Euler step at 200 Hz is unstable for the light wrist joints of the real URDF)."""
    def __init__(self, model, n, dt, q0=None, sub=20, fric=None):
        self.model, self.n, self.dt, self.sub = model, n, dt, sub
        self.q = np.array(q0 if q0 is not None else [0.0, 0.3, 0.8, 0, 0.5, 0.0][:n], float)
        self.qd = np.zeros(n); self.ext = np.zeros(n); self.gripper = 1.0; self.tau = np.zeros(n)
        self.cmd = None; self.fc = np.zeros(n) if fric is None else np.asarray(fric, float)[:n]
    def inject_torque(self, tau): self.ext = np.asarray(tau, float)   # simulated human push
    def enable(self, hold_cmd): self.cmd = hold_cmd(self.q.copy())
    def disable(self): self.cmd = None
    def read(self): return self.q.copy(), self.qd.copy(), self.tau.copy()
    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):
        self.cmd = (q_des, qd_des, kp, kd, tau_ff)
        h = self.dt / self.sub
        for _ in range(self.sub):
            if self.cmd is None: tau = np.zeros(self.n)
            else: tau = kp * (q_des - self.q) + kd * (qd_des - self.qd) + tau_ff
            g = self.model.gravity(self.q)
            qdd = np.linalg.solve(self.model.mass(self.q) + 0.01 * np.eye(self.n),   # + rotor inertia
                                  tau + self.ext - g - 0.2 * self.qd - self.fc * np.tanh(self.qd / 0.01))
            self.qd += qdd * h; self.q += self.qd * h                                  # semi-implicit
        self.tau = tau
        return tau
    def set_gripper(self, opening): self.gripper = opening


class MotorBridgeArm(ArmInterface):
    """reBot Arm B601-RS: 6 RobStride motors (RS06 x3, RS00 x3) on SocketCAN via Seeed's motorbridge.
       read_only=True never enables or commands a motor (probe stage)."""
    def __init__(self, cfg, read_only=False):
        from motorbridge import Controller, Mode
        h = cfg["hardware"]; self.n = cfg["n_joints"]; self.read_only = read_only; self.Mode = Mode
        self.ids, self.models = h["motor_ids"][:self.n], h["models"][:self.n]
        self.sign = np.array(h["sign"][:self.n], float); self.offset = np.array(h["offset"][:self.n], float)
        self.max_temp = h["max_temp_c"]; self.check = np.radians(h["enable_check_deg"])
        self.tau_lim = np.array(cfg["limits"]["tau_max"], float); self.write_tlim = h["motor_torque_limit"]
        self.channel = h["channel"]
        self.ctrl = Controller(self.channel)
        self.m = [self.ctrl.add_robstride_motor(i, h["host_id"], mdl) for i, mdl in zip(self.ids, self.models)]
        self.enabled = [False] * self.n; self.status0 = None
        self._rx_path = f"/sys/class/net/{self.channel}/statistics/rx_packets"; self._rx = self._rx_count()
        self._quiet = 0; self._last = None
        # presence check (read-only). NOTE: motorbridge request_feedback() sends nothing for RobStride:
        # a disabled RS motor only answers explicit queries, so it is read via param 0x7019 (mechPos).
        missing = []
        for i, mot in zip(self.ids, self.m):
            try: mot.robstride_ping()
            except Exception: missing.append(i)
        if missing: raise ArmFault(f"no answer from motor id(s) {missing}: power? wiring? bitrate?")
        self.dt = 1.0 / cfg["rate_hz"]; self.gm = None; self.g_on = False
        g = cfg.get("gripper", {})
        if g.get("enabled"):
            try:
                gm = self.ctrl.add_robstride_motor(g["motor_id"], h["host_id"], g["model"]); gm.robstride_ping()
                gp = gm.robstride_get_param_f32(0x7019, 200)
                lo, hi = sorted([g["closed_rad"], g["open_rad"]])
                if lo - 0.3 <= gp <= hi + 0.3:
                    self.gm = gm; self.g = g; self.g_pos = gp; self.g_cmd = gp; self.g_target = gp
                else:
                    print(f"[gripper] reading {gp:+.2f} rad outside calibrated {lo:+.2f}..{hi:+.2f} (turn offset after power cycle?)"
                          " -> gripper left OFF, recalibrate")
            except Exception as e:
                print(f"[gripper] not available ({e}) -> left OFF")

    # --- helpers ---
    def _rx_count(self):
        try: return int(open(self._rx_path).read())
        except OSError: return -1
    def _states(self):
        """MIT-reply states of the ENABLED motors (None for disabled ones)."""
        st = [mot.get_state() if en else None for mot, en in zip(self.m, self.enabled)]
        if any(en and s is None for s, en in zip(st, self.enabled)): raise ArmFault("motor state missing")
        return st
    def _raw(self):
        """Motor-side positions (rad) and torques (Nm): MIT replies when enabled, param read when disabled."""
        self.ctrl.poll_feedback_once()
        st = self._states(); qm = np.zeros(self.n); tm = np.zeros(self.n)
        for j, (mot, s) in enumerate(zip(self.m, st)):
            if s is not None: qm[j], tm[j] = s.pos, s.torq
            else:
                try: qm[j] = mot.robstride_get_param_f32(0x7019, 100)
                except Exception as e: raise ArmFault(f"joint{j+1} position read failed: {e}")
        return qm, tm
    def _guard(self):
        if self.read_only: raise ArmFault("read-only arm: refusing to enable/command motors")

    # --- interface ---
    def read(self):
        qm, tm = self._raw()
        return self.sign * (qm - self.offset), None, self.sign * tm      # qd: estimated by the caller

    def read_raw(self):
        return self._raw()[0]

    def enable(self, hold_cmd):
        """Enable joint6 -> joint1 one at a time; each one immediately gets the hold command
           (current pose + gravity). Abort and disable if anything moves more than enable_check_deg."""
        self._guard()
        q0, _, _ = self.read()
        if self.write_tlim:
            for mot, t in zip(self.m, self.tau_lim): mot.robstride_write_param_f32(0x700B, float(t))
        for j in reversed(range(self.n)):
            self.m[j].ensure_mode(self.Mode.MIT, 1000)
            self.m[j].enable(); self.enabled[j] = True
            for _ in range(10):                          # 50 ms of hold commands for the enabled joints
                self.send_mit(*hold_cmd(q0)); time.sleep(0.005)
            q, _, _ = self.read()
            moved = np.abs(q - q0)
            if np.any(moved > self.check):
                k = int(np.argmax(moved))
                self.disable()
                raise ArmFault(f"joint{k+1} moved {np.degrees(moved[k]):.1f} deg while enabling -> disabled. "
                               "Check sign/offset/gravity model before retrying.")
        if self.gm is not None:                          # gripper last: hold where it is
            self.g_pos = self.gm.robstride_get_param_f32(0x7019, 200); self.g_cmd = self.g_target = self.g_pos
            self.gm.ensure_mode(self.Mode.MIT, 1000); self.gm.enable(); self.g_on = True
        self.status0 = [s.status_code for s in self._states()]
        self._rx = self._rx_count(); self._quiet = 0

    def disable(self):
        if self.gm is not None and self.g_on:
            try: self.gm.disable()
            except Exception as e: print(f"[disable] gripper: {e}")
            self.g_on = False
        for j, mot in enumerate(self.m):
            try: mot.disable()
            except Exception as e: print(f"[disable] joint{j+1}: {e}")
            self.enabled[j] = False

    def send_mit(self, q_des, qd_des, kp, kd, tau_ff):
        self._guard()
        qm = self.sign * np.asarray(q_des) + self.offset
        vm = self.sign * np.asarray(qd_des); tm = self.sign * np.asarray(tau_ff)
        for j, mot in enumerate(self.m):
            if self.enabled[j]:
                mot.send_mit(float(qm[j]), float(vm[j]), float(kp[j]), float(kd[j]), float(tm[j]))
        if self.g_on:                                    # gripper: speed-limited target, torque-limited by error clamp
            s = self.gm.get_state()
            if s is not None: self.g_pos = s.pos
            step = self.g["vel"] * self.dt
            self.g_cmd += float(np.clip(self.g_target - self.g_cmd, -step, step))
            e = self.g["tau_max"] / self.g["kp"]
            qg = float(np.clip(self.g_cmd, self.g_pos - e, self.g_pos + e))
            self.gm.send_mit(qg, 0.0, float(self.g["kp"]), float(self.g["kd"]), 0.0)

    def health(self):
        """Comm watchdog on the CAN RX counter (MotorState has no timestamp) + temp + status."""
        rx = self._rx_count()
        if rx >= 0:
            self._quiet = self._quiet + 1 if rx == self._rx else 0; self._rx = rx
            if self._quiet > 20: return "no CAN frames for 100 ms (power/cable?)"
        st = self._states()
        hot = [f"joint{j+1} {max(s.t_mos, s.t_rotor):.0f}C" for j, s in enumerate(st)
               if s is not None and max(s.t_mos, s.t_rotor) > self.max_temp]
        if hot: return "over temperature: " + ", ".join(hot)
        if self.status0 is not None:
            bad = [f"joint{j+1} status {s.status_code:#04x} (was {s0:#04x}; RobStride byte: mode={s.status_code >> 6} "
                   f"fault_bits={s.status_code & 0x3F:#04x})" for j, (s, s0) in enumerate(zip(st, self.status0))
                   if s is not None and s.status_code != s0]
            if bad: return "motor status changed: " + ", ".join(bad)
        return None

    def info(self):
        st = self._states()
        out = {"temp": [round(max(s.t_mos, s.t_rotor)) if s else None for s in st],
               "status": [s.status_code if s else None for s in st]}
        if self.g_on: out["gripper_rad"] = round(self.g_pos, 2)
        return out

    def set_gripper(self, opening):
        """0 = closed .. 1 = open (motor 7, calibrated range)."""
        if self.gm is None: return
        o = float(np.clip(opening, 0.0, 1.0))
        self.g_target = self.g["closed_rad"] + o * (self.g["open_rad"] - self.g["closed_rad"])

    def close(self):
        try: self.ctrl.close()
        except Exception: pass


def make_arm(cfg, model, read_only=False):
    dt = 1.0 / cfg["rate_hz"]
    if cfg["backend"] == "sim":
        return SimArm(model, cfg["n_joints"], dt, q0=cfg["waypoints"]["home"], fric=cfg["observer"]["friction_coulomb"])
    return MotorBridgeArm(cfg, read_only=read_only)
