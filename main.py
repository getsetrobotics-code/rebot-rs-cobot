"""Human-friendly cobot controller for reBot Arm B601-RS.
   python main.py --config config.yaml           (sim by default)"""
import argparse, time, yaml, numpy as np
from dynamics import load_model
from hardware import make_arm
from observer import MomentumObserver
from admittance import Admittance
from safety import Safety
from perception import make_perception
from task import PickPlace, Supervisor, Mode, Trajectory

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--demo-touch", action="store_true", help="sim: push joint 2 at t=4..6 s")
    ap.add_argument("--duration", type=float, default=0)
    args = ap.parse_args()
    cfg = yaml.safe_load(open(args.config)); n = cfg["n_joints"]; dt = 1.0 / cfg["rate_hz"]

    model = load_model(cfg); arm = make_arm(cfg, model)
    obs = MomentumObserver(model, cfg["observer"]); adm = Admittance(cfg, n, dt)
    safe = Safety(cfg); sup = Supervisor(cfg); task = PickPlace(cfg, model)
    percep = make_perception(cfg["perception"], cfg["backend"]); percep.start()
    kp, kd = np.array(cfg["impedance"]["kp"]), np.array(cfg["impedance"]["kd"])
    home = np.array(cfg["waypoints"]["home"]); vmax = np.array(cfg["limits"]["v_max"])

    arm.enable()
    q, qd = arm.read()
    q_ref, qd_ref = q.copy(), np.zeros(n)         # start from where the arm IS (no jump)
    home_traj = None; tau_cmd = np.zeros(n); t0 = time.time(); k = 0; retargeted = False
    print("running; Ctrl-C to stop")
    try:
        while True:
            t_loop = time.time()
            q, qd = arm.read()
            tau_ext = obs.update(q, qd, tau_cmd, dt)

            if safe.estop_needed(tau_ext):           # something is pushing HARD -> go limp
                print("!! E-STOP: excessive external torque"); arm.send_mit(q, 0*qd, 0*kp, 2*kd, 0*q); break

            p = percep.latest(); scale = safe.speed_scale(p.human_dist)
            adm.filtered(tau_ext)
            mode, prev = sup.update(adm.effective(), p.human_dist, dt, safe.stop)

            # ---- reference generation ----
            if mode == Mode.AUTO:
                if prev == Mode.COMPLIANT:            # touch ended: continue from current pose, no jump
                    q_ref = safe.clip_q(q_ref + adm.x)
                    adm.reset(); task.replan_from(q_ref)
                if not retargeted and p.objects and task.i == 0:
                    retargeted = task.retarget_objects(p.objects, q)
                out = task.step(q_ref, dt, scale)
                if out is None: print("task done"); break
                q_ref, qd_ref = out
                if task.gripper_cmd is not None: arm.set_gripper(task.gripper_cmd); task.gripper_cmd = None
            elif mode == Mode.HOLD:
                qd_ref = np.zeros(n)                  # freeze; resumes smoothly when human leaves
            elif mode == Mode.COMPLIANT:
                qd_ref = np.zeros(n)                  # reference frozen, admittance offset floats freely
            elif mode == Mode.RETURN_HOME:
                if home_traj is None: home_traj = Trajectory(q_ref, home, vmax)
                q_ref, qd_ref = home_traj.step(dt, max(scale, 0.3))
                if home_traj.done:
                    home_traj = None; sup.mode = Mode.HOLD; sup.human_close = 0; task.replan_from(q_ref)

            # ---- admittance (force -> motion) ----
            x, xd = adm.step(tau_ext, compliant=(mode == Mode.COMPLIANT))
            q_des = safe.clip_q(q_ref + x); qd_des = qd_ref + xd

            # ---- impedance inner loop via MIT mode ----
            tau_ff = model.gravity(q)
            tau_cmd = safe.clip_tau(kp * (q_des - q) + kd * (qd_des - qd) + tau_ff)
            arm.send_mit(q_des, qd_des, kp, kd, tau_ff)

            # ---- sim helpers ----
            if args.demo_touch and cfg["backend"] == "sim":
                tt = time.time() - t0; arm.inject_torque([0, 3.0 if 4 < tt < 6 else 0, 0, 0, 0, 0])
            if k % int(cfg["rate_hz"]) == 0:
                print(f"t={time.time()-t0:5.1f}s mode={mode.name:11s} scale={scale:.2f} "
                      f"|tau_ext|max={np.max(np.abs(tau_ext)):.2f} offset={np.round(x[:3],2)}")
            k += 1
            if args.duration and time.time() - t0 > args.duration: break
            time.sleep(max(0.0, dt - (time.time() - t_loop)))
    except KeyboardInterrupt: pass
    finally:
        percep.stop(); arm.disable(); print("arm disabled")

if __name__ == "__main__": main()
