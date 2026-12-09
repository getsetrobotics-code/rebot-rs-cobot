"""Human-friendly cobot controller for reBot Arm B601-RS (joint impedance inner loop + admittance outer loop).

Stages (do them in this order on the real arm):
  probe  read-only: never enables a motor. Move the arm by hand, check angles / signs / zero / TCP.
  hold   enable and hold the start pose (gravity feed-forward). Compares measured torque with the model,
         shows the external-torque noise floor. Push gently: the arm resists like a spring.
  guide  hand-guiding (admittance, free float). Teach poses with 's <name>'.
  auto   pick & place on the taught waypoints, yields to touch. Starts only after 'g'.

Keys (type + Enter):  q = park & disable   x = EXIT NOW, motors stay ON holding   r = resume after FLOAT
                      g = go (auto)        s <name> = save current pose (guide/hold)   h = help
                      m <joint> <deg> = hold stage: move one joint's hold target (max 15 deg, 0.2 rad/s)
Ctrl-C = q (park).  Second Ctrl-C while parking = x.

  python main.py --stage probe --backend motorbridge
  python main.py --stage hold  --backend motorbridge
  python main.py --stage guide --backend sim --demo-touch --duration 12        (sim test)
"""
import argparse, os, signal, sys, threading, queue, time, yaml, numpy as np
from dynamics import load_model
from hardware import make_arm, ArmFault
from observer import MomentumObserver
from admittance import Admittance
from safety import Safety
from perception import make_perception
from task import PickPlace, Supervisor, Mode, Trajectory

HERE = os.path.dirname(os.path.abspath(__file__))
POSES = os.path.join(HERE, "taught_poses.yaml")
TASK_POSES = ["home", "above_pick", "pick", "above_place", "place"]
deg = np.degrees


def load_cfg(path, backend):
    cfg = yaml.safe_load(open(path))
    if backend: cfg["backend"] = backend
    cfg["_taught"] = {}
    if os.path.exists(POSES):
        cfg["_taught"] = yaml.safe_load(open(POSES)) or {}
        for k, v in cfg["_taught"].items(): cfg["waypoints"][k] = v
    return cfg


def keyboard(qu):
    for line in sys.stdin:
        qu.put(line.strip())


def probe(cfg, model):
    """Read-only. Never enables or commands a motor."""
    arm = make_arm(cfg, model, read_only=True)
    print("PROBE (read-only, motors stay disabled). Move each joint by hand. Ctrl-C to stop.")
    try:
        for j, mot in enumerate(getattr(arm, "m", [])):
            try:
                print(f"  joint{j+1}: limit_torque(0x700B)={mot.robstride_get_param_f32(0x700B, 300):.1f} Nm  "
                      f"limit_cur(0x7018)={mot.robstride_get_param_f32(0x7018, 300):.1f} A")
            except Exception as e:
                print(f"  joint{j+1}: param read failed ({e})")
        while True:
            q, _, tau = arm.read()
            raw = arm.read_raw()
            inf = arm.info()
            print(f"q[deg] {np.round(deg(q), 1)}  raw[deg] {np.round(deg(raw), 1)}  tau {np.round(tau, 2)}  "
                  f"TCP[m] {np.round(model.ee_pos(q), 3)}  g(q) {np.round(model.gravity(q), 2)}  {inf}")
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(HERE, "config.yaml"))
    ap.add_argument("--backend", choices=["sim", "motorbridge"])
    ap.add_argument("--stage", choices=["probe", "hold", "guide", "auto"], default="hold")
    ap.add_argument("--speed", type=float, default=0.25, help="auto: fraction of v_max (start slow)")
    ap.add_argument("--cycles", type=int, default=1, help="auto: repeat the pick & place mission N times")
    ap.add_argument("--log-every", type=int, default=4, help="log one row every N control cycles (1 = 200 Hz)")
    ap.add_argument("--record", default="", help="record the webcam with a status overlay to this .mp4")
    ap.add_argument("--camera", default="http://127.0.0.1:8792/cam/top.mjpg",
                    help="for --record: webcam index (e.g. 0) or an MJPEG URL (default: nwaves-cams stream, shares the camera)")
    ap.add_argument("--gravity", type=float, default=1.0,
                    help="gravity feed-forward scale 0..1 (0 = pure PD, to verify the gravity model safely)")
    ap.add_argument("--park-to", choices=["start", "rest"], default="start",
                    help="where q / Ctrl-C parks before disabling: the pose at enable (default) or waypoints.rest")
    ap.add_argument("--demo-touch", action="store_true", help="sim: push joint 2 at t=4..6 s")
    ap.add_argument("--keys", default="", help="sim/test: scripted keys 't:cmd,t:cmd' e.g. '9:q'")
    ap.add_argument("--duration", type=float, default=0)
    args = ap.parse_args()
    cfg = load_cfg(args.config, args.backend); n = cfg["n_joints"]; dt = 1.0 / cfg["rate_hz"]
    real = cfg["backend"] != "sim"

    if real and not cfg.get("urdf_path"):
        sys.exit("Real arm needs urdf_path (gravity model). Refusing to run with the no-gravity fallback.")
    model = load_model(cfg)
    if args.stage == "probe":
        if not real: sys.exit("probe is for the real arm: add --backend motorbridge")
        return probe(cfg, model)
    if args.stage == "auto" and real:
        missing = [k for k in TASK_POSES + ["rest"] if k not in cfg["_taught"]] if not cfg["waypoints"]["taught"] else []
        if missing: sys.exit(f"auto needs taught waypoints, missing {missing}: teach them with --stage guide")

    gs = np.array(cfg["impedance"]["gravity_scale"], float)
    grav = lambda q: model.gravity(q) * gs                       # model gravity (observer)
    ff = lambda q: grav(q) * float(np.clip(args.gravity, 0.0, 1.0))  # feed-forward actually sent
    kp, kd = np.array(cfg["impedance"]["kp"], float), np.array(cfg["impedance"]["kd"], float)
    vmax = np.array(cfg["limits"]["v_max"], float); vpark = np.full(n, cfg["park"]["speed"])
    home = np.array(cfg["waypoints"]["home"], float)
    va = 1 - np.exp(-2 * np.pi * cfg["observer"]["vel_lowpass_hz"] * dt)
    use_meas = real and cfg["observer"]["tau_source"] == "measured"

    rec = None
    if args.record:
        from recorder import Recorder
        import builtins
        cam = int(args.camera) if str(args.camera).isdigit() else args.camera
        rec = Recorder(args.record, camera=cam); rec.start(); _print = builtins.print
        def _rec_print(*a, **k):                           # event lines also go onto the video
            _print(*a, **k); s = " ".join(str(x) for x in a)
            if s and not s.startswith(("t=", " ")): rec.event(s[:90])
        globals()["print"] = _rec_print                    # module-level name: main() keeps using the global print
    arm = make_arm(cfg, model)
    obs = MomentumObserver(model, cfg["observer"], gravity_fn=grav); adm = Admittance(cfg, n, dt)
    db_guide = np.array(cfg["admittance"]["deadband"], float)
    db_auto = np.array(cfg["admittance"].get("deadband_auto", cfg["admittance"]["deadband"]), float)
    if args.stage == "auto": adm.db = db_auto.copy()
    D_follow = np.array(cfg["admittance"]["D"], float); D_auto = np.array(cfg["admittance"].get("D_auto", cfg["admittance"]["D"]), float)
    if args.stage == "auto": adm.D = D_auto.copy()
    fcomp = np.array(cfg.get("friction_comp", {}).get("coulomb", [0.0] * n), float); fvs = cfg.get("friction_comp", {}).get("v_s", 0.03)
    fric_ff = lambda v: fcomp * np.tanh(v / fvs)                       # push along the commanded motion
    fc_cfg = cfg.get("friction_comp", {})
    dith_a = np.array(fc_cfg.get("dither_nm", [0.0] * n), float); dith_hz = fc_cfg.get("dither_hz", 25.0)
    dith_von = fc_cfg.get("dither_v_on", 0.02)
    cog = cfg.get("cogging_comp", {}); cog_gain = float(cog.get("gain", 0.0)) if cog.get("enabled") else 0.0
    cog_tab = []
    if cog_gain > 0 and os.path.exists(os.path.join(HERE, cog.get("file", "cogging.yaml"))):
        cdat = yaml.safe_load(open(os.path.join(HERE, cog.get("file", "cogging.yaml"))))["cogging"]
        for j in range(n):
            e = cdat.get(f"joint{j+1}"); cog_tab.append(None if e is None else (np.radians(e["period_deg"]), np.array(e["coef"], float)))
        print(f"cogging compensation ON (gain {cog_gain}) for joints {[j+1 for j, e in enumerate(cog_tab) if e is not None]}")
    def cog_ff(qq):
        """Cancel the motors' cogging torque (periodic in joint angle, identified from slow sweeps)."""
        out = np.zeros(n)
        for j, e in enumerate(cog_tab):
            if e is None: continue
            P, c = e; ph = 2 * np.pi * qq[j] / P; H = len(c) // 2
            out[j] = sum(c[2 * k] * np.cos((k + 1) * ph) + c[2 * k + 1] * np.sin((k + 1) * ph) for k in range(H))
        return -cog_gain * out
    def dither(v, tnow):                                               # keeps the gearboxes from sticking while moving
        return dith_a * np.sin(2 * np.pi * dith_hz * tnow) * np.clip(np.abs(v) / dith_von, 0.0, 1.0)
    cart = None                                            # Jacobian-shaped following (see admittance.ShapedFollow)
    if cfg["admittance"].get("shaped", {}).get("enabled") and hasattr(model, "jacobian6"):
        from admittance import ShapedFollow
        cart = ShapedFollow(cfg, model, dt)
    ki_settle = cfg.get("settle", {}).get("ki", 1.5); settle_max = cfg.get("settle", {}).get("timeout_s", 3.0)
    safe = Safety(cfg); sup = Supervisor(cfg); task = PickPlace(cfg, model)
    pcfg = cfg["perception"]; percep = make_perception(pcfg, cfg["backend"]); percep.start()

    # ---- keys + Ctrl-C ----
    keys = queue.Queue(); threading.Thread(target=keyboard, args=(keys,), daemon=True).start()
    scripted = sorted((float(t), c) for t, c in (s.split(":", 1) for s in args.keys.split(",") if s))
    sigs = {"n": 0}
    def on_sigint(*_):
        sigs["n"] += 1
        if sigs["n"] >= 2:
            print("\n!! second Ctrl-C: exiting NOW, motors stay ENABLED and HOLD the last command"); os._exit(2)
        keys.put("q")
    signal.signal(signal.SIGINT, on_sigint)

    # ---- enable at the measured pose (no jump) ----
    q, _, _ = arm.read()
    hold_cmd = lambda qq: (qq, np.zeros(n), kp, kd, ff(qq))
    try:
        arm.enable(hold_cmd)
    except ArmFault as e:
        percep.stop(); arm.close(); sys.exit(f"!! enable aborted: {e}")
    temps = [x for x in arm.info().get("temp", []) if x is not None]
    tmax0 = cfg.get("hardware", {}).get("start_temp_max_c", 50)
    if real and temps and max(temps) > tmax0:
        arm.disable(); percep.stop(); arm.close()
        sys.exit(f"!! motors too hot to start ({temps} C > {tmax0} C). Disabled again at the start pose; let them cool.")
    q, _, _ = arm.read(); q0 = q.copy(); q_prev = q.copy(); qd = np.zeros(n)
    q_ref, qd_ref = q.copy(), np.zeros(n); q_des = q.copy(); tau_cmd = grav(q); qd_des_prev = np.zeros(n)
    park_target = q0 if args.park_to == "start" else np.array(cfg["waypoints"]["rest"], float)
    state = "RUN"; started = args.stage != "auto"; park = None; home_traj = None; guide_quiet = 0.0; nudge = None; quit_now = False; q_float = None; guide_follow = False; blend_t = 0.0
    cycle = 1; path_pt = None; ret_traj = None; decel_src = None; decel_ret = None; decel_t = 0.0; EASE_S = 0.5
    resume_t = 1e9; RESUME_S = 0.6
    TAIL_S = 0.15; tail_v = np.zeros(n); tail_x = np.zeros(n); tail_t = 1e9; integ = np.zeros(n); settle_t = 0.0
    mode, prev = (Mode.AUTO if args.stage == "auto" else Mode.HOLD), Mode.HOLD
    log = []; t0 = time.time(); k = 0; overruns = 0; t_next = time.perf_counter()
    estop_on = args.gravity >= 1.0
    if not estop_on:
        print("note: --gravity < 1 -> external-torque E-stop OFF (the stops/friction carry the arm and read as "
              "external torque). Tracking-error check and torque clamp stay on.")
    print(f"[{args.stage}] enabled at q[deg]={np.round(deg(q0), 1)}  (park target {args.park_to})  "
          f"status {arm.info().get('status')}")
    print("keys: q=park+disable  x=exit leaving motors ON  r=resume  g=go  s <name>=save pose" +
          ("   -> type g + Enter to start the task" if not started else ""))
    try:
        while True:
            # ---------- sense ----------
            q, qd_m, tau_meas = arm.read()
            if qd_m is None:                         # real arm: filtered finite difference
                qd += va * ((q - q_prev) / dt - qd)
            else: qd = qd_m
            q_prev = q.copy(); g = ff(q)
            tau_ext = obs.update(q, qd, tau_meas if use_meas else tau_cmd, dt, qd_cmd=qd_des_prev)
            adm.filter(tau_ext)
            bad = arm.health()
            if bad and "no CAN" in bad:
                print(f"!! {bad}: cannot command the arm. Exiting, motors keep their last command."); os._exit(3)
            if bad and "temperature" in bad and state != "PARK":
                print(f"!! {bad} -> PARK + disable so the motors can cool on the stops")
                state = "PARK"; park = Trajectory(q_des, park_target, vpark); park_wait = 0.0
            elif bad and state not in ("FLOAT", "PARK"):
                print(f"!! {bad} -> FLOAT (gravity comp only). Support the arm, then 'r' to resume or 'q' to park.")
                state = "FLOAT"

            # ---------- keys ----------
            tt = time.time() - t0
            while scripted and scripted[0][0] <= tt: keys.put(scripted.pop(0)[1])
            while not keys.empty():
                c = keys.get().strip()
                if len(c) > 1 and " " not in c and set(c.lower()) == {c[0].lower()}: c = c[0]   # "qq" -> "q"
                c = c[:1].lower() + c[1:] if c else c
                if c == "x":
                    print("!! exit now: motors stay ENABLED holding the last command"); os._exit(2)
                elif c == "q" and state != "PARK":
                    print("parking..."); state = "PARK"; park = Trajectory(q_des, park_target, vpark); park_wait = 0.0
                elif c == "q" and state == "PARK" and park.done:
                    print("q again: disabling now (support the arm)"); quit_now = True
                elif c == "r" and state == "FLOAT":
                    q_ref, qd_ref = q.copy(), np.zeros(n); adm.reset(); obs.reset(); task.replan_from(q_ref)
                    state = "RUN"; q_float = None; mode = Mode.HOLD if args.stage != "auto" else Mode.AUTO; print("resumed")
                elif c == "g" and not started:
                    started = True; print("task started")
                elif c.startswith("s ") and state == "RUN":
                    name = c.split(None, 1)[1].strip(); data = cfg["_taught"]
                    data[name] = [round(float(v), 4) for v in q]
                    yaml.safe_dump(data, open(POSES, "w"), default_flow_style=None)
                    print(f"saved '{name}' = {data[name]} (deg {np.round(deg(q), 1)}) -> {POSES}")
                elif c.startswith("w ") and args.stage == "hold" and state == "RUN":
                    try:                                     # constant-speed sweep for calibration: max 40 deg, 1-15 deg/s
                        _, j, dd, sp = c.split(); j = int(j) - 1; dd = float(np.clip(float(dd), -40, 40)); sp = float(np.clip(float(sp), 1, 15))
                        tgt = q_ref.copy(); tgt[j] += np.radians(dd); tgt = safe.clip_q(tgt, q_ref)
                        nudge = Trajectory(q_ref, tgt, np.full(n, np.radians(sp)))
                        print(f"sweep joint{j+1} {dd:+.0f} deg at {sp:.0f} deg/s, t={tt:.2f}")
                    except (ValueError, IndexError): print("usage: w <joint 1-6> <deg> <deg/s>")
                elif c.startswith("k ") and args.stage == "hold" and state == "RUN":
                    try:                                     # quick step for identification: max 5 deg, ~0.1 s
                        _, j, dd = c.split(); j = int(j) - 1; dd = float(np.clip(float(dd), -5, 5))
                        tgt = q_ref.copy(); tgt[j] += np.radians(dd); tgt = safe.clip_q(tgt, q_ref)
                        nudge = Trajectory(q_ref, tgt, np.full(n, 1.5)); nudge.T = 0.12
                        print(f"step joint{j+1} {dd:+.0f} deg at t={tt:.2f}")
                    except (ValueError, IndexError): print("usage: k <joint 1-6> <deg>")
                elif c.startswith("m ") and args.stage == "hold" and state == "RUN":
                    try:
                        _, j, dd = c.split(); j = int(j) - 1; dd = float(np.clip(float(dd), -15, 15))
                        tgt = q_ref.copy(); tgt[j] += np.radians(dd); tgt = safe.clip_q(tgt, q_ref)
                        nudge = Trajectory(q_ref, tgt, np.full(n, 0.2)); print(f"nudge joint{j+1} {dd:+.0f} deg")
                    except (ValueError, IndexError): print("usage: m <joint 1-6> <deg>")
                elif c in ("h", "?"): print(__doc__)
                elif c:
                    why = {"FLOAT": "arm is in FLOAT (fault hold): 'r' resume or 'q' park",
                           "PARK": "parking: wait, 'q' again once parked to disable, 'x' to exit"}.get(state, "unknown key")
                    print(f"ignored '{c}': {why}")

            if quit_now: break

            # ---------- safety latches ----------
            if state == "RUN" and estop_on and safe.estop_needed(tau_ext):
                print(f"!! E-STOP: |tau_ext| {np.round(np.abs(tau_ext), 1)} -> FLOAT. 'r' resume, 'q' park."); state = "FLOAT"

            # ---------- reference ----------
            compliant = False; x = np.zeros(n); xd = np.zeros(n)
            if state == "FLOAT":
                if args.gravity < 1.0:                    # gravity not trusted yet: hold where the fault happened
                    if q_float is None: q_float = q.copy()
                    arm.send_mit(q_float, np.zeros(n), kp, kd, g); q_des = q_float.copy()
                    tau_cmd = kp * (q_float - q) - kd * qd + g
                else:                                     # verified gravity: float (gravity comp + damping)
                    arm.send_mit(q, np.zeros(n), 0 * kp, kd, g); q_des = q.copy()
                    tau_cmd = -kd * qd + g
            elif state == "PARK":
                q_ref, qd_ref = park.step(dt, 1.0)
                park_wait = park_wait + dt if park.done else 0.0
                if park.done and park_wait > 2.0 and int(park_wait / dt) % int(2 * cfg["rate_hz"]) == 0:
                    print(f"!! park error {np.round(deg(q - park_target), 1)} deg > 3: still holding. "
                          "Support the arm and press q again to disable, or x to exit holding.")
                if park.done and np.max(np.abs(q - park_target)) < np.radians(3):
                    for _ in range(int(0.5 / dt)):
                        arm.send_mit(park_target, np.zeros(n), kp, kd, ff(park_target)); time.sleep(dt)
                    print("parked"); break
            elif args.stage == "hold":
                qd_ref = np.zeros(n)
                if nudge is not None:
                    q_ref, qd_ref = nudge.step(dt, 1.0)
                    if nudge.done: nudge = None
            elif args.stage == "guide":
                touched = bool(np.any(np.abs(adm.effective()) > np.asarray(cfg["supervisor"]["contact_thr_nm"])))
                if touched and mode != Mode.COMPLIANT and cart is not None: cart.reset()
                guide_quiet = 0.0 if touched else guide_quiet + dt
                mode = Mode.COMPLIANT if touched else mode
                if mode == Mode.COMPLIANT and guide_quiet > cfg["supervisor"]["release_time_s"]:
                    q_ref = safe.clip_q(q_ref + adm.x, q); adm.reset(); mode = Mode.HOLD   # stay where left
                compliant = True; qd_ref = np.zeros(n)
                guide_follow = mode == Mode.COMPLIANT     # only follow force after a real touch (no drift on model bias)
            elif args.stage == "auto":
                p = percep.latest(); hd = p.human_dist
                if pcfg.get("enabled") and (p.stamp is None or time.time() - p.stamp > cfg["supervisor"]["percept_timeout_s"]):
                    hd = 0.0                                      # stale camera = assume someone is close
                scale = safe.speed_scale(hd) * args.speed
                if not started:
                    mode, prev = Mode.HOLD, Mode.HOLD; qd_ref = np.zeros(n)
                else:
                    mode, prev = sup.update(adm.effective(), hd, dt, safe.stop)
                if mode != Mode.RETURN_HOME: home_traj = None     # never reuse a stale home trajectory
                if started and mode == Mode.COMPLIANT and prev != Mode.COMPLIANT:
                    # touched: follow the hand with the light guide feel; remember where we left the path
                    # touched: ease out whatever was moving (mission path OR return), never freeze at speed
                    decel_src = "path" if (path_pt is None and ret_traj is None) else ("return" if ret_traj is not None else None)
                    decel_ret = ret_traj; decel_t = 0.0
                    if path_pt is None: path_pt = q_ref.copy()
                    ret_traj = None; print("touched -> following you")
                    if cart is not None: cart.reset()
                    blend_t = 0.0
                if not started: pass
                elif mode == Mode.AUTO:
                    if prev == Mode.COMPLIANT:                    # released: go BACK to the path, then resume
                        q_here = safe.clip_q(q_ref + adm.x, q)
                        tail_v = np.clip(adm.xd.copy(), -vmax, vmax); tail_x = tail_v * TAIL_S; tail_t = 0.0   # coast out, no stop
                        adm.reset(); adm.db = db_auto.copy(); adm.D = D_auto.copy()
                        if cart is not None: cart.reset()
                        ret_traj = Trajectory(safe.clip_q(q_here + tail_x, q), path_pt, vmax * max(args.speed, 0.1)); q_ref = q_here
                        print(f"released -> returning to the path ({np.degrees(np.max(np.abs(path_pt - q_here))):.0f} deg away)")
                    if ret_traj is not None:
                        q_ref, qd_ref = ret_traj.step(dt, max(scale, 0.0))
                        if tail_t < 6 * TAIL_S:                       # the hand's last velocity fades out (exponential)
                            e = np.exp(-tail_t / TAIL_S); q_ref = q_ref - tail_x * e; qd_ref = qd_ref + tail_v * e; tail_t += dt
                        if ret_traj.done:
                            q_ref = path_pt.copy(); ret_traj = None; path_pt = None; settle_t = 0.0; resume_t = 0.0
                            print("back on the path -> resuming")
                    else:
                        if pcfg.get("retarget") and p.objects and task.i == 0 and not getattr(task, "_rt", False):
                            task._rt = task.retarget_objects(p.objects, q)
                        u = min(resume_t / RESUME_S, 1.0); resume_t += dt          # ease back in after a return (no jump to path speed)
                        out = task.step(q_ref, dt, scale * u * u * (3 - 2 * u))
                        if out is None and cycle < args.cycles:
                            cycle += 1; task.i = 0; task.traj = None; task.settle = None
                            print(f"cycle {cycle}/{args.cycles}"); out = task.step(q_ref, dt, scale)
                        if out is None:
                            print("task done -> parking"); state = "PARK"; park = Trajectory(q_des, park_target, vpark); park_wait = 0.0
                        else:
                            q_ref, qd_ref = out
                            if task.gripper_cmd is not None:
                                if task.gripper_cmd != getattr(task, "_last_grip", None):
                                    print("gripper " + ("OPEN" if task.gripper_cmd > 0.5 else "CLOSE")); task._last_grip = task.gripper_cmd
                                arm.set_gripper(task.gripper_cmd); task.gripper_cmd = None
                            if task.settle is not None:           # arrived: slow integral removes the stiction offset
                                err = task.settle - q; settle_t += dt
                                integ = np.clip(integ + ki_settle * err * dt, -0.07, 0.07)
                                q_ref = task.settle + integ
                                if np.max(np.abs(err)) < task.settle_tol() or settle_t > settle_max:
                                    print(f"at {task.settle_name()}: err {np.round(np.degrees(err[:4]), 1)} deg"
                                          + ("" if np.max(np.abs(err)) < task.settle_tol() else " (settle timeout)"))
                                    task.advance(); integ[:] = 0; settle_t = 0.0
                elif mode == Mode.COMPLIANT and decel_src is not None and decel_t < EASE_S:
                    # ease the motion to a stop with an S-curve (no abrupt freeze at speed), the hand-follow ramps in
                    u = decel_t / EASE_S; sc = scale * (1.0 - u * u * (3 - 2 * u)); decel_t += dt
                    if decel_src == "path" and task.traj is not None and task.settle is None:
                        out = task.step(q_ref, dt, sc)
                        if out is not None: q_ref, qd_ref = out; path_pt = q_ref.copy()
                    elif decel_src == "return" and decel_ret is not None:
                        q_ref, qd_ref = decel_ret.step(dt, sc)            # path_pt stays the original path point
                        if tail_t < 6 * TAIL_S:
                            e = np.exp(-tail_t / TAIL_S); q_ref = q_ref - tail_x * e; qd_ref = qd_ref + tail_v * e; tail_t += dt
                    else: qd_ref = np.zeros(n)
                elif mode in (Mode.HOLD, Mode.COMPLIANT):
                    qd_ref = np.zeros(n)
                elif mode == Mode.RETURN_HOME:                    # moves only once the human is out of the stop zone
                    if home_traj is None: home_traj = Trajectory(q_ref, home, vmax)
                    q_ref, qd_ref = home_traj.step(dt, scale)
                    if home_traj.done:
                        home_traj = None; sup.mode = Mode.HOLD; sup.human_close = 0; task.replan_from(q_ref)
                compliant = mode == Mode.COMPLIANT

            if state != "FLOAT":
                # ---------- admittance (force -> motion) ----------
                if args.stage in ("guide", "auto") and state == "RUN" and started and (args.stage == "auto" or guide_follow):
                    lo = np.minimum(safe.qmin, q) - q_ref; hi = np.maximum(safe.qmax, q) - q_ref
                    following = compliant and (args.stage == "guide" or mode == Mode.COMPLIANT)
                    if following and cart is not None:      # shaped following: the hand moves the way you push
                        if args.stage == "auto":            # blend the deadband from mission to follow level
                            blend_t += dt; bl = min(blend_t / 0.4, 1.0); adm.db = db_auto + bl * (db_guide - db_auto)
                        qv = cart.step(q, adm.effective(), adm.xd)
                        qv = np.clip(qv, -cfg["limits"]["v_comp_max"], cfg["limits"]["v_comp_max"])
                        adm.xd = qv.copy(); adm.x = np.clip(adm.x + qv * dt, np.maximum(lo, -adm.x_max), np.minimum(hi, adm.x_max))
                        x, xd = adm.x.copy(), adm.xd.copy()
                    elif args.stage == "auto" and mode == Mode.COMPLIANT:   # joint-space follow, blended in over 0.4 s
                        blend_t += dt; bl = min(blend_t / 0.4, 1.0)
                        adm.db = db_auto + bl * (db_guide - db_auto); adm.D = D_auto + bl * (D_follow - D_auto)
                        x, xd = adm.step(True, lo, hi, K=(1.0 - bl) * adm.K_auto)
                    else:
                        x, xd = adm.step(compliant, lo, hi)
                    if args.stage == "guide":             # move the offset into the reference: no 1.2 rad wall
                        q_ref = safe.clip_q(q_ref + x, q); adm.x[:] = 0.0; x = np.zeros(n)
                q_tgt = safe.clip_q(q_ref + x, q)
                if state == "RUN" and safe.tracking_fault(q_tgt, q, dt):
                    print(f"!! tracking error {np.round(deg(q_tgt - q), 1)} deg -> FLOAT"); state = "FLOAT"; continue
                # ---------- impedance inner loop via MIT mode ----------
                qd_des = np.clip(qd_ref + xd, -vmax, vmax)
                tff = g + fric_ff(qd_des) + dither(qd_des, tt) + cog_ff(q)   # gravity + friction + dither + cogging cancel
                q_des = safe.torque_safe_q(q_tgt, q, tff, kp)
                arm.send_mit(q_des, qd_des, kp, kd, tff)
                tau_cmd = kp * (q_des - q) + kd * (qd_des - qd) + tff; qd_des_prev = qd_des

            # ---------- sim helpers / print / log ----------
            if args.demo_touch and not real:
                arm.inject_torque([0, 3.0 if (4 < tt < 6 or 9.0 < tt < 10.5) else 0, 0, 0, 0, 0])   # 2nd push lands during the return
            if k % int(cfg["rate_hz"] / 2) == 0:
                line = (f"t={tt:5.1f}s {state:5s} mode={mode.name:11s} |tau_ext|={np.round(np.abs(tau_ext), 2)} "
                        f"x={np.round(adm.x[:3], 2)}")
                if args.stage == "hold":
                    line += (f"\n        tau_meas={np.round(tau_meas, 2)} g_model={np.round(grav(q), 2)} "
                             f"ff_sent={np.round(g, 2)} q[deg]={np.round(deg(q), 1)} q_err[deg]={np.round(deg(q_ref - q), 1)}")
                print(line)
            if rec is not None and k % 10 == 0:
                step = task.settle_name() if (args.stage == "auto" and not task.finished() and task.steps[task.i][0] != "grip") else ""
                rec.status = (f"{args.stage.upper()}  {state}  {mode.name}" + (f"  cycle {cycle}/{args.cycles}  -> {step}" if args.stage == "auto" else ""))
            if k % max(args.log_every, 1) == 0:
                inf = arm.info(); stc = [s if s is not None else -1 for s in inf.get("status", [-1] * n)]
                tmp = [s if s is not None else -1 for s in inf.get("temp", [-1] * n)]
                log.append(np.concatenate([[tt, ["RUN", "FLOAT", "PARK"].index(state), mode.value],
                                           q, q_des, qd, tau_meas, tau_ext, g, stc, tmp]))
            k += 1
            if args.duration and tt > args.duration: print("duration reached"); break
            t_next += dt; slack = t_next - time.perf_counter()
            if slack > 0: time.sleep(slack)
            else:
                overruns += 1
                if slack < -0.05: t_next = time.perf_counter()        # don't try to catch up a long stall
    finally:
        percep.stop()
        if rec is not None: rec.stop()
        if state == "PARK" or not real:
            arm.disable(); print("motors disabled")
        else:
            print("!! leaving motors ENABLED (not parked). Run again (it starts holding) and press q to park.")
        os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
        f = os.path.join(HERE, "logs", f"{args.stage}_{cfg['backend']}_{time.strftime('%Y%m%d_%H%M%S')}.npy")
        np.save(f, np.array(log)); print(f"log {f}  ({len(log)} rows; cols t,state,mode,q,q_des,qd,tau_meas,tau_ext,g,status,temp)"
                                          f"  overruns {overruns}/{k}")
        arm.close()


if __name__ == "__main__": main()
