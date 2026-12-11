# reBot B601-RS cobot: impedance + admittance control on the real arm

A 6-axis reBot Arm **B601-RS** (Seeed, RobStride motors) that behaves like a **collaborative robot (cobot)**:

- it runs a **pick-and-place mission** on its own (taught by hand),
- you can **push it at any time**: it stops fighting, **moves along with your hand**,
- when you **let go** it **drives back to where it left its path and resumes the mission**,
- you can **teach it by hand** (hand-guiding) and save poses,
- a **hard shove** (collision) makes it go soft at once and wait.

There is **no force/torque sensor**. The arm "feels" your hand from the motor currents alone
(momentum observer + an identified gravity model).

**How it works, with diagrams and real-data plots: [METHOD.md](METHOD.md).**

**Smoothness analysis (why it was jerky, what changed, before/after on the real arm): [METHOD.md section 10](METHOD.md#10-smoothness-why-the-motion-was-jerky-and-what-was-changed-2026-12-10).**

**Status (2026-12-10): final.** Smooth continuous pick-and-place at 50 % speed (~37 s per cycle), every push
followed, released, returned to the path and resumed; pick/place/home within 0.3 deg; joints never stick
(<= 0.2 %); position ripple 0.03-0.07 deg; mission accelerations <= 63 deg/s^2 even through pushes, releases and
resumes; gripper picks and places the cube; no faults. Numbers: [section 10](#10-measured-results).

---

## Summary: what we used, and how the wobble, creeping and jerks were fixed

### What we used

**Hardware**: Seeed reBot Arm **B601-RS** (RobStride **RS06** on base / shoulder / elbow, **RS00** on the wrist and
gripper), a CANable flashed as **PCAN-USB** (`can0`, 1 Mbit/s), an **NVIDIA GB10** computer (DGX Spark), and a Logitech
**Brio 100** webcam for the videos (read through the shared `nwaves-cams` stream).

**Software**: Python, one **200 Hz** control loop; Seeed's **motorbridge** driver (motor MIT mode); **Pinocchio** with
the B601-RS URDF for the dynamics; numpy, OpenCV; our own analysis and calibration tools (`tools/`).

**Control method**
1. **Impedance inside each motor**: every motor is a spring + damper and carries the arm's weight (gravity feedforward).
2. **Gravity model identified on this arm**: the forearm is 1.5x heavier than the URDF.
3. **Momentum observer**: estimates your push from the motor currents, no force sensor.
4. **Admittance**: turns that push into motion; following is shaped by the Jacobian so the hand moves the way you push.
5. **Supervisor**: mission, follow, return, resume, E-stop, park, temperature limits.

### How each problem was fixed

Every fix was found by **measuring on the real arm first**: logs, frequency spectra, step tests, A/B runs and
calibration sweeps.

| Problem | Cause (measured) | Fix | Result |
|---|---|---|---|
| **Creeping / stick-slip** (stop-go-stop) | joints asked to move very slowly (1-6 deg/s) where gearbox friction grips; motor spring 3x softer than Seeed's defaults, so a joint sticks, builds force, then jumps | faster smooth speed profile at `--speed 0.5`; friction feedforward along the motion; stiff motor gains (kp 120/150/150/50) with matching damping | joints stuck up to 25 % of the time -> ~0 % |
| **Stopping at every pose** | the mission was 9 separate moves, each starting and ending at zero speed | 3 continuous smooth paths, stopping only at pick, place and home | ~10 stops per cycle -> 3; cycle 115 s -> 37 s |
| **Wobble, 2-4 Hz rhythm** | motor loop badly under-damped (damping ratio 0.34) | kd set for a damping ratio of ~0.9 | the rhythmic ringing removed |
| **Wobble that no setting changed** | the shudder repeats every **2.86 deg of joint angle**, the same in both directions: the motors' **cogging** (magnets pulling the rotor to detent points, ~1 Nm) | measured each motor's cogging with slow sweeps (`cogging.yaml`); the controller cancels it every cycle | ripple ~0.2 deg -> 0.03-0.07 deg |
| **Jerk when touched** | the motion froze instantly | the motion slows down smoothly over 0.5 s (S-curve); following starts gently (0.6 s ramp, acceleration limit) | push jolt mean 242 -> 153 deg/s^2 |
| **Jerk when released** | the arm stopped dead while still moving | its last velocity fades out into the return | release jolt max 219 -> 88 deg/s^2 |
| **Jerk when resuming** | the path restarted at full speed | the path eases back in over 0.6 s | mission accelerations up to 533 -> <= 63 deg/s^2 |
| **Sharp corners at pass-through poses** | path timing only limited speed | path timing limits speed **and** acceleration | (included in the line above) |
| **Pushing felt wrong** | too heavy; the hand went off in a different direction; the arm went soft by itself during the mission (friction looked like a push) | lower damping; Jacobian-shaped following; separate, higher push threshold in the mission than in hand-guiding | light, follows the push direction, no false stops |

### Final result (real arm)

| | |
|---|---|
| Cycle time | 37 s at 50 % speed, 3 stops per cycle |
| Accuracy at pick / place / home | <= 0.3-0.4 deg |
| Ripple while moving | 0.03-0.07 deg |
| Joints sticking | ~0 % |
| Mission accelerations | <= 63 deg/s^2 |
| Pushes | every push followed, returned and resumed |

Full method with diagrams and every before/after measurement: [METHOD.md](METHOD.md).

---

## Contents
0. [Summary: what we used and how the wobble, creeping and jerks were fixed](#summary-what-we-used-and-how-the-wobble-creeping-and-jerks-were-fixed)
1. [What it does (demo)](#1-what-it-does)
2. [Hardware and software used](#2-hardware-and-software-used)
3. [How it works: the method](#3-how-it-works-the-method)
4. [How it reacts when you push it](#4-how-it-reacts-when-you-push-it)
5. [Quick start](#5-quick-start)
6. [Bring-up procedure (step by step, how we did it)](#6-bring-up-procedure)
7. [Recording a video](#7-recording-a-video)
8. [Configuration and tuning](#8-configuration-and-tuning)
9. [Safety design](#9-safety-design)
10. [Measured results](#10-measured-results)
11. [Problems we hit and how they were fixed](#11-problems-we-hit-and-fixes)
12. [Where you can use this](#12-where-you-can-use-this)
13. [Limitations and next steps](#13-limitations-and-next-steps)
14. [File map](#14-file-map)

---

## 1. What it does

| Mode (`--stage`) | What happens |
|---|---|
| `probe` | Read-only. Motors stay **off**. Prints joint angles, gripper position, temperatures. |
| `hold`  | Motors on, the arm holds its pose with gravity compensation. Push it: it springs back. |
| `guide` | **Hand-guiding**: push the arm and it follows, let go and it stays. Teach poses with `s <name>`. |
| `auto`  | **Mission**: open gripper, go above the object, down, close gripper, up, over, down, open, up, home. Push it any time: it follows you, then returns to its path and continues. |

![final push response](media/final_push_highlight.gif)

_Final version (2026-12-10, 2.5x speed): smooth mission, a hand pushes the arm several times, it eases out, follows the
hand, coasts out when released, returns to its path and eases back in. More pictures and videos:
[section 7](#7-recording-a-video)._

---

## 2. Hardware and software used

**Hardware**

| Part | Details |
|---|---|
| Arm | Seeed reBot Arm **B601-RS**, 6 DOF + gripper |
| Joints 1-3 (base, shoulder, elbow) | RobStride **RS06** (36 Nm peak) |
| Joints 4-6 (wrist pitch, wrist yaw, wrist roll) | RobStride **RS00** (14 Nm peak) |
| Gripper | RobStride RS00, motor id 7 |
| CAN adapter | CANable flashed with PCAN firmware = **PCAN-USB**, Linux `can0`, **1 Mbit/s** |
| Computer | NVIDIA GB10 (DGX Spark, Ubuntu, aarch64) |
| Camera (recording only) | Logitech **Brio 100** USB webcam |

CAN IDs: motors 1-7, host id `0xFD`. Joint angles use the URDF convention (all signs +1, zero = folded on the rest stops).

**Software**

| Component | Use |
|---|---|
| Python 3.12 venv `~/rebot-holoscan/.venv-holoscan` | runs everything |
| `motorbridge` 0.5.6 (Seeed) | RobStride CAN driver: MIT command, enable/disable, parameter read |
| `pinocchio` 4.1 | URDF kinematics + dynamics: gravity g(q), mass matrix M(q), Coriolis, forward kinematics |
| `numpy`, `pyyaml` | maths, config |
| `opencv` (cv2) | webcam recording (optional) |
| Seeed URDF `ReBot_Arm_RS.urdf` | robot model (`~/robots/rebotarm_ros2/third_party/reBotArm_control_py/urdf/RS/`) |

No ROS needed. One Python process, one 200 Hz control loop.

---

## 3. How it works: the method

> Full explanation with diagrams (control loops, observer, admittance, supervisor states, safety, bring-up) and plots from the real logs: **[METHOD.md](METHOD.md)**. Summary below.

Two control loops stacked, plus a "touch sensor" made from motor currents:

```
          taught waypoints                         your hand
                 |                                     |
        +--------v---------+                           | (pushes the arm)
        |  Mission planner |  smooth continuous path   |
        |  + supervisor    |  q_ref(t)                 |
        +--------+---------+                           |
                 |  q_ref                              |
                 v                                     |
        +------------------+   x (compliance offset)   |
        |   ADMITTANCE     |<---- tau_ext (estimated)--+---+
        | M x''+D x'+K x = |                               |
        |      tau_ext     |                               |
        +--------+---------+                               |
                 | q_des = q_ref + x                       |
                 v                                         |
        +------------------+   MIT command per motor       |
        |   IMPEDANCE      |   (q_des, qd_des, kp, kd,     |
        | (inside motor,   |    tau_ff = g(q))             |
        |  kHz)            |                               |
        +--------+---------+                               |
                 v                                         |
              6 motors  --- position, motor torque -->  MOMENTUM OBSERVER
                                                        (estimates tau_ext)
```

### 3.1 Inner loop: joint impedance (inside each motor)
Each RobStride motor runs **MIT mode**: it computes its own torque at kHz rate

    tau = kp (q_des - q) + kd (qd_des - qd) + tau_ff

We send `q_des, qd_des, kp, kd, tau_ff` at 200 Hz. The feedforward is

    tau_ff = g(q)  +  Fc tanh(qd_des / v_s)  -  T_cog(q)
             gravity   sliding friction       motor cogging, cancelled

so the motors carry the arm's weight and the springs (`kp`) only deal with errors. The arm feels like a
spring-damper around the commanded pose (an "impedance").

The motor loop is **stiff** (kp 120/150/150/50/30/20 Nm/rad, kd for a damping ratio of ~0.9, about Seeed's
defaults): a soft spring lets gearbox stiction hold a joint 1-2 deg off target, which shows up as creeping and
stick-slip. The softness you feel when pushing the arm comes from the admittance loop (3.4), not from `kp`.

**Cogging**: the RobStride motors have a cogging torque (~1 Nm, repeating every 2.86 deg of joint angle on the RS06,
2.59 deg on the RS00) that made the arm shudder. It was measured with slow calibration sweeps, fitted per joint
(`cogging.yaml`) and is cancelled every cycle (ripple -53 to -76 %).

### 3.2 Gravity model (identified on this arm)
The URDF masses were wrong. Measured on the real arm, holding still in many poses:
- the **forearm is ~1.5x heavier** than the URDF (the URDF most likely misses the elbow motor/cables),
- the **upper-arm centre of mass is 78 mm further out**,
- the wrist + gripper are close (x1.03).

These three numbers were fitted by least squares on 601 still poses (`gravity_model` in `config.yaml`) and are
applied to the Pinocchio model, so gravity **and** the mass matrix are corrected. With it, the gravity
error at a stretched pose dropped from 1.45 Nm to 0.09 Nm.

### 3.3 Touch sensing without a sensor: momentum observer
Generalized momentum `p = M(q) qd`. With the motor torques `tau_m` (from the motor feedback) the observer

    r = K ( p - p0 - INT( tau_m + C(q,qd)^T qd - g(q) - tau_friction + r ) dt )

converges to the **external torque** `tau_ext` on every joint (your hand, an obstacle). Gain K = 40 1/s,
friction = viscous + smoothed Coulomb model. Velocity is a filtered finite difference of positions
(RobStride's velocity feedback was not trusted).

### 3.4 Outer loop: admittance
The external torque is turned into **motion**. Per joint, a virtual mass-damper(-spring)

    M x'' + D x' + K x = tau_ext,      q_des = q_ref + x

- during the mission `K = K_auto` with damping `D_auto` (damping ratio ~0.9): small pushes are absorbed and spring
  back to the path without overshoot,
- when you really touch it (`touched`), `K = 0`: **it floats with your hand**. The mass and damping are shaped by the
  Jacobian (`M = J^T Mc J`, `D = J^T Dc J`, 5 kg and 20 N/(m/s) at the hand), so the hand moves in the direction you push
  with the same feel in every direction; it ramps in over 0.6 s with a 1.8 rad/s^2 acceleration limit
  (speed limited to 0.6 rad/s),
- a **deadband** ignores the few tenths of Nm of model error and gearbox stiction.

### 3.5 Supervisor (the cobot behaviour)
States: `AUTO` (mission), `COMPLIANT` (following you), `HOLD`, `RETURN_HOME`, plus `FLOAT` (fault) and `PARK`.
- **touched** (filtered tau_ext above deadband + threshold on any joint) -> `COMPLIANT`, mission paused,
- **mission motion**: three continuous paths (home -> pick, pick -> place, place -> home) through the taught poses,
  timed with joint speed **and** acceleration limits; it only stops where the gripper works,
- **touched** while moving -> the motion (mission path or return) eases to a stop over 0.5 s (S-curve) while the
  hand-follow ramps in,
- **released** (no touch for 1.5 s) -> the hand's last velocity fades out, the arm drives back to the exact point
  where it left the path, and the mission **eases back in** over 0.6 s (same trajectory, same phase),
- **arrived at pick / place / home** -> settle: a slow integral on the position error removes the gearbox stiction
  offset until the arm is within 1 deg (pick/place) or 2.5 deg (home), max 3 s (in practice within 0.3 deg),
- **grip steps** -> gripper open/close with a 1 Nm torque limit.

---

## 4. How it reacts when you push it

| What you do | Torque needed | What the arm does |
|---|---|---|
| Light touch during the mission | below ~2.3 Nm base/shoulder, ~2.6 Nm elbow | absorbs it (spring), stays on its path |
| Firm push (~9 N at the forearm) | above that | **"touched -> following you"**: its motion eases out (0.5 s) and it floats with your hand, light feel, moving the way you push |
| Let go | no touch for 1.5 s | **"released -> returning to the path"** (it coasts out, no sudden stop), then **"back on the path -> resuming"** (eases back in, no jump) |
| Push again while it returns | | follows you again, still returns to the *original* path point |
| Hard shove / collision | > 8 Nm (base, shoulder), 6 Nm (elbow), 3/2/1.5 Nm (wrist) | **E-STOP -> FLOAT**: no spring, gravity compensation only, latched until `r` |
| Hand-guiding (`guide`) | ~1.3 Nm to start | follows, stays where you leave it |

Why two thresholds (auto vs guide): when the motors drive the arm along the path, gearbox stiction makes the
observer read up to ~1.4-1.7 Nm even with nobody touching. The mission therefore uses a larger deadband to
*start* following; once it follows, it switches to the light guide deadband so it is easy to move.

---

## 5. Quick start

On the robot computer, arm folded on its rest, power on, you next to the arm.

```bash
# after every reboot of the robot computer (needs sudo):
sudo ip link set can0 up type can bitrate 1000000

cd ~/admittance_cobot
P=~/rebot-holoscan/.venv-holoscan/bin/python

$P main.py --backend motorbridge --stage probe                    # read-only check
$P main.py --backend motorbridge --stage guide                    # hand-guide / teach
$P main.py --backend motorbridge --stage auto --speed 0.5 --cycles 2      # mission (type g)
$P main.py --backend motorbridge --stage auto --speed 0.5 --cycles 2 --record media/run.mp4   # + video
```

**Keys** (type + Enter): `g` start mission, `q` park & disable, `r` resume after FLOAT,
`s <name>` save current pose, `m <joint> <deg>` nudge a joint, `k <joint> <deg>` quick step (identification),
`w <joint> <deg> <deg/s>` constant-speed sweep (cogging calibration) (`m`/`k`/`w` in the hold stage), `x` exit leaving
motors ON (emergency only), `h` help.
Ctrl-C = `q`. A second Ctrl-C while parking = `x`.

Remote/scripted control: start with `tail -f /tmp/cobot_keys | $P main.py ...` and send keys with
`echo g >> /tmp/cobot_keys` (this is how the runs were operated from another machine).

Simulation (no arm): `$P main.py --backend sim --stage auto --demo-touch --keys "1:g" --duration 60`.

**Recalibrate the cogging table** after a motor is replaced or re-zeroed (it is tied to each rotor angle): run the
hold stage with `--log-every 1` and slow sweeps (`w <joint> <+-deg> 3`) over each joint's working range in both
directions, then `python tools/cogging_fit.py logs/<that log>.npy cogging.yaml media/cogging_fit.png` (adjust the
sweep time windows at the top of the script). METHOD.md section 10, round 5 shows the procedure that was used.

---

## 6. Bring-up procedure

This is the order we used. Each step was checked before the next one; the motors were never commanded
before the previous step passed.

| Step | Command | What we checked | Result |
|---|---|---|---|
| 0 Bus | `ip -d link show can0`, RobStride ping | adapter, bitrate, all 7 motors answer | OK, rest reads ~0 deg |
| 1 Probe (motors off) | `--stage probe` | move each joint by hand: direction and zero match the URDF | all signs +1, zero = folded |
| 2a Hold, no gravity | `--stage hold --gravity 0`, nudges `m 3 15`, `m 2 15` | measured motor torque vs model gravity: same sign? | same sign, within 13 % |
| 2b Hold, gravity on | `--stage hold` + nudges | tracking error, noise floor | <= 1 deg settled, noise 0.05-0.27 Nm |
| 3 Guide | `--stage guide` | feel, drift after release, teach 6 poses | tuned damping/thresholds, poses saved |
| 4 Auto | `--stage auto --speed 0.25` | full mission, pushes, accuracy, temperature | 3 cycles, 6 pushes OK, pick/place <= 1 deg |

Taught poses (`taught_poses.yaml`, joint angles in rad; gripper tip position from the base):

| Pose | gripper x, y, z [m] |
|---|---|
| rest / home | 0.30, 0.01, 0.22 (folded) |
| above_pick | 0.31, -0.13, 0.11 |
| pick | 0.32, -0.15, 0.05 |
| above_place | 0.32, -0.02, 0.14 |
| place | 0.33, -0.01, 0.07 |

To re-teach: `--stage guide`, move the arm, let go, wait 2 s, `s <name>`. Keep pick/place within ~0.35 m of
the base (the elbow heats less).

---

## 7. Recording a video

```bash
$P main.py --backend motorbridge --stage auto --speed 0.5 --cycles 2 --record media/mission.mp4
```

`recorder.py` records in its own thread and writes the controller state on the
video: mode, cycle, next waypoint, and the events ("touched -> following you", "released -> returning to
the path", "at pick: err ...", "gripper CLOSE"). If the camera cannot be opened, the arm still runs normally
and a warning is printed.

Make a small H.264 + GIF for sharing:
```bash
ffmpeg -i media/mission.mp4 -c:v libx264 -crf 23 -pix_fmt yuv420p media/mission_h264.mp4
ffmpeg -i media/mission.mp4 -vf "fps=10,scale=640:-1" media/mission.gif
```

Camera source (`--camera`): by default the recorder reads the **nwaves-cams** stream
`http://127.0.0.1:8792/cam/top.mjpg` (the Brio 100 shared through the NWaves camera service, many readers at once), so it
never fights other programs for the webcam. `--camera 0` opens the webcam directly instead; that only works if nothing
else holds `/dev/video0` (on the development machine `nwaves-cams` and the `rebot-teleop` container both do).

**Final push-response run** (2026-12-10 01:40, all fixes: accel-limited paths, S-curve ease-out on touch,
coast-out on release, ease-in on resume; 2 missions, 9 pushes, pick/place within 0.3 deg, mission accelerations
<= 63 deg/s^2)

| | |
|---|---|
| ![pick](media/push_01_pick_grip.jpg) | ![push](media/push_02_hand_push_following.jpg) |
| At `pick`: gripper CLOSE | A hand pushes: the arm eases out and follows |
| ![return](media/push_03_returning_to_path.jpg) | ![place](media/push_04_place_release.jpg) |
| Released: returning to the path | At `place`: gripper OPEN |

Videos: [`media/final_push_response_h264.mp4`](media/final_push_response_h264.mp4) (whole run, 87 s) and
[`media/final_push_highlight_2x.mp4`](media/final_push_highlight_2x.mp4) (15 s highlight).

**Earlier final run** (2026-12-10 01:15, after the smoothness work: stiff motor loop, cogging cancellation, continuous paths, speed 0.5;
2 missions, 12 pushes, pick/place within 0.4 deg, every push followed, returned and resumed)

| | |
|---|---|
| ![pick](media/final_01_pick_grip.jpg) | ![push](media/final_02_hand_push_following.jpg) |
| At `pick`: settled, gripper CLOSE | A hand pushes the arm: "touched -> following you" |
| ![return](media/final_03_returning_to_path.jpg) | ![place](media/final_04_place_release.jpg) |
| Released: "returning to the path" | At `place`: gripper OPEN, cube in the box |

Videos: [`media/final_mission_h264.mp4`](media/final_mission_h264.mp4) (whole run, 100 s) and
[`media/final_highlight_2x.mp4`](media/final_highlight_2x.mp4) (18 s highlight).

**First recorded run** (2026-12-09, before the smoothness work: 2 missions at 25 % speed, 6 pushes)

![highlight: push, follow, return, grasp](media/highlight.gif)

_Highlight (2.5x speed): the arm is pushed away twice, follows the hand, returns to its path, then picks the cube._

| | |
|---|---|
| ![start](media/01_start_folded.jpg) | ![pushed while carrying](media/02_touched_following.jpg) |
| 1. Start: folded on its rest, mission waiting for `g` | 2. Pushed up while carrying the cube: `COMPLIANT`, follows the hand |
| ![place](media/03_place_gripper_open.jpg) | ![hand push](media/04_hand_push_compliant.jpg) |
| 3. At `place`: settled within 1 deg, gripper OPEN, cube in the box | 4. A hand push during the 2nd mission: "touched -> following you" |
| ![pick](media/05_pick_cube_gripped_lifting.jpg) | |
| 5. Cube gripped (1 Nm grip limit) and lifted to `above_pick` | |

Videos:
- [`media/mission_h264.mp4`](media/mission_h264.mp4): the whole run, 3 min 53 s, 960 px, with the status overlay
- [`media/highlight_push_resume_grasp.mp4`](media/highlight_push_resume_grasp.mp4): 26 s highlight at 2x speed
- `media/mission.mp4`: original 1280x720 recording (144 MB, not in git)

Run facts: 233 s, 2 cycles, 6 pushes (each followed, returned 12-21 deg to the path, resumed), pick/place settled within
1 deg, 0 control-loop overruns in 46 650 cycles, elbow 31 -> 50 C. Log: `logs/auto_motorbridge_20261209_222841.npy`.

---

## 8. Configuration and tuning

Everything is in `config.yaml`. The values that matter most:

| Key | Value | Meaning / when to change |
|---|---|---|
| `impedance.kp` / `kd` | 120/150/150/50/30/20, 5.9/10/11/2.4/1.0/0.5 (stiff, damping ratio ~0.9) | joint stiffness/damping (inside the motor) |
| `gravity_model` | forearm x1.497, wrist x1.031, link2 COM +78 mm | re-fit if you add a tool or payload |
| `admittance.D` | 3/3/2.2/0.8/0.6/0.5 | joint damping while following (fallback when `shaped` is off) |
| `admittance.D_auto` | 7/7/5.1/2.2/1.6/1.25 | mission damping with `K_auto` (damping ratio ~0.9) |
| `admittance.shaped` | 5 kg, 20 N/(m/s), accel 2.5 rad/s^2 | **following feel** at the hand: lower damping = lighter, higher mass = smoother |
| `cogging_comp.gain` | 0.8 | fraction of the motors' cogging torque cancelled (`cogging.yaml`, recalibrate after a motor change) |
| `friction_comp.coulomb` | 0.6/0.2/0.3/0.1/0.06/0.14 Nm | anti stick-slip feedforward; too high -> buzzing/overshoot |
| `admittance.M` | 0.6/0.6/0.4/0.15/0.1/0.08 | virtual inertia (smoothness) |
| `admittance.deadband` | 0.6/0.7/0.7/0.2/0.15/0.1 Nm | guide mode; raise if it drifts alone |
| `admittance.deadband_auto` | 1.6/1.6/1.9/0.8/0.35/0.5 Nm | mission; raise if it stops by itself, lower to react to lighter touches |
| `supervisor.contact_thr_nm` | 0.7/0.7/0.7/0.4/0.3/0.3 Nm | extra torque above the deadband = touch |
| `supervisor.release_time_s` | 1.5 s | time without touch before it returns |
| `supervisor.estop_tau_nm` | 8/8/6/3/2/1.5 Nm | collision level -> FLOAT |
| `settle.ki` / `timeout_s` | 1.5 1/s, 3 s | waypoint accuracy |
| `gripper.tau_max` | 1.0 Nm | grip force; raise for heavier objects |
| `gripper.closed_rad` / `open_rad` | -0.10 / 5.13 rad | gripper range, calibrated by hand |
| `limits.v_max` x `--speed` | 0.8 rad/s x 0.25 | mission speed |
| `hardware.max_temp_c` | 65 C | above: park and disable |

---

## 9. Safety design

- **Staged start**: read-only probe first, motors enabled one at a time (joint 6 -> 1), each immediately holding its
  measured pose; start-up is aborted (motors off) if anything moves > 3 deg.
- **No jumps**: every motion starts from the measured pose; joint limits allow a joint already resting on its stop
  to stay there.
- **Torque limit that really works**: the motor computes its own PD torque, so the commanded position is limited
  to `|kp (q_des - q) + g| <= tau_max` per joint.
- **Never drops the arm**: `q` / Ctrl-C / end of mission = slow joint-space **park** back to the start pose, then
  disable. Faults go to FLOAT (gravity comp) or HOLD, never straight to "motors off" in the air.
- **Collision**: estimated external torque above `estop_tau_nm` -> FLOAT, latched until `r`.
- **Tracking error** > 0.35 rad for 0.3 s -> FLOAT.
- **Temperature**: > 65 C -> park + disable (so the elbow can cool on its stops); > 50 C at start -> refuse to run.
- **Comm watchdog**: no CAN frames for 100 ms -> exit (motors keep their last command).
- **Gripper**: 1 Nm grip limit; if its reading is outside the calibrated range after power-up (turn offset), it stays off.

---

## 10. Measured results

Final version, real arm, 2 missions at `--speed 0.5` with 9 hand pushes (recorded run 2026-12-10 01:40, log
`logs/auto_motorbridge_20261210_013946.npy`; details and earlier runs in METHOD.md sections 10-11):

| Item | Value |
|---|---|
| Control loop | 200 Hz (5.0 +- 0.2 ms), 0 late cycles |
| Enable | < 0.1 deg movement |
| Mission cycle | ~37 s at 50 % speed (first version: ~115 s at 25 %), 3 stops per cycle (pick, place, home) |
| Pick / place / home accuracy | <= 0.3 deg on all joints (first version: 19 mm short, then <= 1 deg) |
| Joints stuck while commanded to move | base 0.0 %, shoulder 0.0 %, elbow 0.0 %, wrist pitch 0.2 % (first version: up to 25 %) |
| Position ripple while moving (RMS) | 0.046 / 0.031 / 0.037 / 0.070 deg (first version: ~0.2 deg) |
| Tracking lag | 0.11 / 0.17 / 0.22 / 0.19 deg (first version: 0.3-0.9 deg) |
| Mission accelerations (incl. resumes) | max 63 deg/s^2 (before the fixes: up to 533) |
| When touched | motion eases out over 0.5 s; touch-onset accel mean 153 deg/s^2 (was 242); the highest values are the arm following a firm hand push |
| When released | coasts out into the return, max 88 deg/s^2 (was up to 219) |
| Pushes | 9 of 9 followed, returned to the path and resumed, 0 false stops, 0 faults |
| Push needed to start following | ~2.3 Nm base/shoulder, ~2.6 Nm elbow in the mission (~9 N on the forearm); ~1.3 Nm when hand-guiding |
| Hand direction vs push direction (following) | 9-14 deg off (plain joint admittance: 30-51 deg) |
| Gravity model residual | <= 0.77 / 0.95 / 0.17 Nm (shoulder/elbow/wrist), rest = stiction |
| Cogging cancellation | ripple -76 / -68 / -71 / -53 % (base / shoulder / elbow / wrist pitch) |
| Elbow temperature | max 52-54 C after back-to-back runs (limit 65 C, start refused above 50 C) |

Logs: `logs/<stage>_<backend>_<time>.npy` (columns: t, state, mode, q[6], q_des[6], qd[6], tau_meas[6],
tau_ext[6], g[6], status[6], temp[6]).

---

## 11. Problems we hit and fixes

| Problem | Cause | Fix |
|---|---|---|
| Original code: torque limit did nothing | the motor computes the PD itself; clipping a Python torque has no effect | limit the position error instead (`torque_safe_q`) |
| Original code: E-stop / end / Ctrl-C dropped the arm | motors disabled in the air | park first, FLOAT on faults |
| `end_link` frame missing | RS URDF uses `gripper_end` | config fixed |
| Read-only probe got no answer | `motorbridge.request_feedback()` sends nothing for RobStride | read position param `0x7019`, ping for presence |
| Hold with gravity off tripped E-stop | stops carry the arm and read as "external torque" | E-stop off when `--gravity < 1` |
| Arm drifted / heavy in stretched poses | URDF masses wrong (forearm x1.5) | identified 3-parameter gravity model |
| Guide hit a "wall" at 69 deg | admittance offset limit `x_max` | guide moves the offset into the reference every cycle |
| Mission stopped itself 68 times | PD fighting gearbox stiction looks like a push (1.4-1.7 Nm) | separate, larger mission deadbands |
| Elbow reached 66 C | forearm is heavy, 7 Nm continuous | over-temp parks + disables; refuse hot start; keep motors off between runs |
| Pick 19 mm short | stiction + finite kp | settle phase with slow integral |
| Pushed arm continued from where it was left | (design) | now returns to the path point, then resumes |
| Stop-and-go at every pose | 9 separate rest-to-rest moves + settle at each | continuous paths, stop only at pick / place / home |
| Creeping / stick-slip | joints asked to move at 1-6 deg/s; soft motor loop (kp 3x below Seeed defaults) | faster smooth profile, speed 0.5, stiff kp with damping ratio 0.9 |
| 2-4 Hz wobble | motor loop under-damped (damping ratio 0.34) | kd set for damping ratio 0.9 |
| Remaining shudder, unaffected by gains | **motor cogging** (~1 Nm, 2.86 deg period) | identified per joint and cancelled (`cogging.yaml`) |
| Dither | tried at 3 strengths | no effect, kept small |
| Hand moved 30-51 deg off the push | joint-space admittance treats joints separately | Jacobian-shaped following (true hand-space admittance needs a clean force: the sensorless hand force is 3-14 N of noise) |
| Jolt when touched | instant freeze of the path / return | S-curve ease-out, gentler follow ramp |
| Jump when resuming / sharp corners / stop at release | path continued at paused speed; timing ignored acceleration; return started from rest | ease-in on resume; speed + acceleration limited path timing; velocity fade-out on release |
| `can0` down after reboot | not persistent | `sudo ip link set can0 up type can bitrate 1000000` |
| Webcam busy | `nwaves-cams` (and `rebot-teleop`) hold `/dev/video0` | the recorder reads the shared nwaves-cams stream |
| Runs without `--record` crashed at start | `print` override made a local name | fixed |

---

## 12. Where you can use this

The same structure (impedance inside the drive, admittance outside, sensorless contact estimation, return-to-path)
is what commercial cobots do. Uses:

- **Shared workcells / assembly**: the robot works next to a person; if they bump or push it, it yields instead of hurting them, and then continues.
- **Teaching by demonstration**: move the arm by hand to teach poses (no teach pendant), as done here for the 6 waypoints.
- **Hand-guided positioning**: an operator moves a heavy tool or part while the arm carries its weight (gravity compensation).
- **Education and labs**: shows impedance vs admittance control, momentum observers and system identification on cheap hardware.
- **Data collection for robot learning**: kinesthetic teaching (guide mode) to record demonstrations for imitation learning (ACT, SmolVLA, ...).
- **Assistive / service robots**: robots that must be safe to touch (feeding, handing over objects).
- **Contact tasks**: polishing, inserting, wiping, where the arm must be compliant against a surface (with a tuned K and force target).
- **Collision detection** on any arm with current-sensing motors, no F/T sensor needed.

---

## 13. Limitations and next steps

- Not a certified safety system: no safety-rated stop, no ISO 10218 / ISO/TS 15066 validation. Use with a hand on the power switch.
- Torque from motor current: ~0.5-1 Nm stiction makes very light touches invisible, and the hand force estimated from
  currents is too noisy for a true hand-space admittance; a joint torque or wrist F/T sensor would help.
- Elbow heating: it carries ~7 Nm all the time (the forearm is 1.5x heavier than the URDF), ~52-54 C after back-to-back
  runs. Keep the motors off between sessions; a lighter tool or a counter-spring would help.
- The cogging table is tied to each motor: recalibrate after replacing or re-zeroing a motor.
- When a firm hand push arrives while the arm moves fast, the follow start can still reach ~200-300 deg/s^2 (the arm is
  following the hand); the ease-out is kept at 0.5 s on purpose so the arm stops within ~6 deg of a touch.
- Joint-space paths between taught poses (no Cartesian straight lines, no obstacle avoidance).
- Human detection (`perception.py`, RealSense + YOLO speed and separation monitoring) is written but not used: no depth camera on the robot computer yet.
- Gripper force is set by a fixed torque limit, no grasp detection yet.

---

## 14. File map

| File | Content |
|---|---|
| `main.py` | control loop, stages, supervisor glue, keys, park/float, logging, recording hook |
| `hardware.py` | `MotorBridgeArm` (RobStride over motorbridge, sign/offset, enable sequence, gripper, health), `SimArm` |
| `dynamics.py` | Pinocchio model + identified gravity corrections, FK, IK |
| `observer.py` | momentum observer (external torque) |
| `admittance.py` | admittance filter, deadband, anti-windup; `ShapedFollow` (Jacobian-shaped following) |
| `safety.py` | limits, torque-safe command, E-stop, tracking check, speed scaling |
| `task.py` | smooth trajectories, continuous via-point paths (speed + acceleration limited), pick-and-place sequence with settle, supervisor states |
| `perception.py` | optional RealSense + YOLO human/object detection (off) |
| `recorder.py` | webcam recording with status overlay |
| `METHOD.md` | the method explained with diagrams and plots |
| `tools/make_method_plots.py` | regenerates the METHOD.md plots from `logs/` |
| `config.yaml` | all parameters |
| `cogging.yaml` | identified cogging torque per joint (period + 4 harmonics) |
| `taught_poses.yaml` | the 6 taught poses |
| `STEPS.md` | the original step-by-step bring-up notes |
| `original/` | the code as received (before the fixes) |
| `tools/can_sniff.py` | raw CAN frame dump for debugging |
| `tools/analyze_smoothness.py`, `tools/compare_smoothness.py` | jerkiness plots / before-after numbers from mission logs |
| `tools/wobble_check.py`, `tools/step_id.py`, `tools/dither_ab.py`, `tools/ripple_angle.py` | wobble spectrum, step-response identification, A/B ripple tests, ripple vs joint angle |
| `tools/cogging_fit.py` | fits `cogging.yaml` from a calibration sweep log |
| `logs/` | run logs (`.npy`) |
| `media/` | recordings |

## Author

**Arun M.**  
*Head of AI Robotics & Developer Relations — GetSetRobotics*

Contributed to the development, implementation, testing, and real-hardware validation of the sensorless impedance and admittance control system for the Seeed reBot B601-RS collaborative robot.

**Key Contributions:**
- Impedance and admittance control implementation.
- Sensorless contact detection using a momentum observer.
- Gravity model identification and compensation.
- Hand-guiding and compliant robot interaction.
- Collision detection and safety supervision.
- Smooth trajectory planning and return-to-path behaviour.
- Real-world testing, motor calibration, performance analysis, and technical documentation.

## License

MIT - see [LICENSE](LICENSE).
