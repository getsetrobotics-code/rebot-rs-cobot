# The method: how the reBot B601-RS behaves like a cobot

This page explains **how** the arm runs a mission, feels a human push **without a force sensor**, moves
along with the hand, and then returns to its mission. For setup and commands see the [README](README.md).

In one sentence: **each motor is a spring-damper (impedance) that carries the arm's weight; the push is
estimated from the motor currents (momentum observer); the push is turned into motion (admittance); and a
supervisor decides when to follow the human and when to return to the mission.**

Status (2026-12-10): working smoothly on the real arm. Final results, video and remaining limits:
[section 11](#11-final-results-2026-12-10). The jerkiness investigation (stick-slip, damping, motor cogging) is in
[section 10](#10-smoothness-why-the-motion-was-jerky-and-what-was-changed-2026-12-10).

---

## 1. The whole system

```mermaid
flowchart TB
    subgraph PC["GB10 PC: Python, 200 Hz loop"]
        WP["Taught waypoints<br/>(taught_poses.yaml)"] --> MP["Mission planner<br/>min-jerk trajectory, settle, gripper"]
        MP -->|"q_ref: where the arm should be"| SUP{"Supervisor<br/>AUTO / COMPLIANT / RETURN"}
        OBS["Momentum observer<br/>estimates the push: tau_ext"] --> ADM["Admittance<br/>M x'' + D x' + K x = tau_ext"]
        OBS --> SUP
        SUP -->|"K = K_auto or 0"| ADM
        SUP -->|"q_ref"| SUM(("+"))
        ADM -->|"x: offset caused by the push"| SUM
        SUM -->|"q_des = q_ref + x"| SAFE["Safety<br/>joint limits, torque limit,<br/>E-stop, temperature"]
        GM["Feedforward<br/>gravity g(q) (identified model)<br/>+ friction + cogging cancel"] -->|"tau_ff"| SAFE
        GM --> OBS
    end
    SAFE -->|"CAN 1 Mbit/s<br/>MIT command: q_des, qd_des, kp, kd, tau_ff"| MOT
    subgraph ARM["reBot B601-RS"]
        MOT["6 RobStride motors<br/>impedance loop inside, ~kHz"] --> LINKS["Arm + gripper"]
    end
    HAND(["Human hand"]) -->|"pushes"| LINKS
    MOT -->|"angle q, motor torque tau_m"| OBS
```

Two loops are stacked:

| Loop | Where | Rate | Job |
|---|---|---|---|
| **Impedance** (inner) | inside each motor (MIT mode) | ~kHz | behave like a spring-damper around `q_des`, carry the weight with `g(q)` |
| **Admittance** (outer) | Python on the GB10 | 200 Hz | move `q_des` when a push is felt |

---

## 2. Inner loop: impedance control (inside the motor)

Every RobStride motor computes its own torque from what we send:

```
tau_motor = kp * (q_des - q) + kd * (qd_des - qd) + tau_ff
                 \_____ spring _____/   \__ damper __/    \ gravity /
```

```mermaid
flowchart LR
    QD["q_des, qd_des"] --> E(("error"))
    Q["measured q, qd"] --> E
    E --> PD["kp * angle error<br/>+ kd * speed error"]
    PD --> S(("+"))
    G["tau_ff = g(q)<br/>gravity compensation"] --> S
    S --> M["motor torque"]
```

The feedforward `tau_ff` that we send every cycle has three parts:

```
tau_ff = g(q)                       gravity (identified model, section 3)
       + Fc * tanh(qd_des / v_s)    sliding friction along the commanded motion (anti stick-slip)
       - T_cog(q)                   the motors' cogging torque, cancelled (identified table, section 10 round 5)
```

- **Gravity compensation** `tau_ff = g(q)`: the motors carry the arm's weight, so the spring (`kp`) does not have
  to "sag" to hold it. Without it the elbow sagged 12 deg below its target; with it the error is about 1 deg or less.
- The joint is a **spring** (stiffness `kp`) and a **damper** (`kd`): if you push it, it gives a little and springs
  back. That is *impedance*: force as a function of motion. Final gains: kp 120/150/150/50/30/20 Nm/rad (base,
  shoulder, elbow, wrist pitch, wrist yaw, wrist roll), kd 5.9/10/11/2.4/1.0/0.5 for a damping ratio of about 0.9.
- **Why stiff**: the first version used kp 40/40/30/15 (3x below Seeed's defaults). A soft spring lets gearbox
  stiction hold the joint 1-2 deg away from its target, which shows up as creeping and stick-slip. The softness you
  feel when you push the arm comes from the admittance loop (section 5), so the motor loop itself should be stiff.
- **Torque limit**: because the motor computes this itself, limiting a Python torque does nothing. We limit the
  **commanded angle** instead, so `|kp * (q_des - q) + g| <= tau_max` for every joint.

---

## 3. The gravity model (measured on this arm)

`g(q)` comes from the URDF via Pinocchio, but the URDF masses were wrong. We **identified** the arm from data:

1. hold the arm still in many poses (601 samples, shoulder 0-77 deg, elbow 0-56 deg),
2. in a still pose, the motor torque is the gravity torque (plus a little stiction),
3. fit three physical corrections by least squares, and check them on poses left out of the fit.

| Correction | Value | Meaning |
|---|---|---|
| forearm mass (link 3) | x 1.497 | the forearm is about 1.5x heavier than the URDF (the URDF most likely misses the elbow motor/cables) |
| upper-arm centre of mass | +78 mm | further out than the URDF |
| wrist + gripper mass | x 1.031 | almost right |

![gravity model](media/method_gravity_model.png)

_Measured motor torque (grey) against the URDF model (red) and the identified model (green). In the
stretched pose the URDF was 0.9 Nm off on the shoulder and 1.1 Nm off on the elbow; the identified model is
within 0.1-0.3 Nm. What remains everywhere (<= 0.8 Nm) is gearbox stiction._

A free fit of all 10 inertial parameters per link was tried first and rejected: it fitted the data but gave
impossible values (a 0.03 kg wrist), so it would not work in poses it had not seen.

---

## 4. Feeling the push without a sensor: momentum observer

The arm has no force/torque sensor. It knows only its joint angles and the motor torques (from current).
The **momentum observer** compares *what the motors are doing* with *how the arm actually moves*; the
difference is a force from outside: the human hand, or a collision.

```mermaid
flowchart LR
    TM["motor torques tau_m"] --> INT
    MOD["model terms:<br/>gravity g(q), Coriolis,<br/>friction model"] --> INT["integrate expected<br/>momentum change"]
    INT --> CMP(("compare"))
    P["actual momentum<br/>p = M(q) * qd"] --> CMP
    CMP -->|"x gain K"| R["r = tau_ext<br/>estimated push<br/>(per joint, Nm)"]
    R -->|"feedback"| INT
```

```
p      = M(q) * qd                                   (generalized momentum)
r      = K * ( p - p0 - INTEGRAL( tau_m + C(q,qd)^T qd - g(q) - tau_friction + r ) dt )
r  ->  tau_ext                                       (first-order, time constant 1/K = 25 ms)
```

- `M(q)` (mass matrix), `C` (Coriolis) and `g(q)` come from the identified Pinocchio model.
- Friction model: viscous + smoothed Coulomb per joint.
- Velocity `qd` is a filtered finite difference of the angles (the motor's own speed feedback was not trusted).
- The estimate is low-pass filtered (8 Hz) and a **deadband** removes what is really model error or stiction.

The limit of this method is **stiction**: while the motors drive the arm along its path, the gearbox stiction
reads as up to 1.4-1.7 Nm of "push" with nobody touching. That is why the mission uses a larger deadband
to *start* following than hand-guiding does (section 6).

---

## 5. Outer loop: admittance control (push -> motion)

The estimated push drives a virtual mass-damper-spring per joint. Its output `x` is added to the mission path:

```
M * x'' + D * x' + K * x = tau_ext            q_des = q_ref + x
```

```mermaid
flowchart LR
    TE["tau_ext<br/>(after deadband)"] --> VD["virtual mass M<br/>virtual damper D<br/>virtual spring K"]
    VD -->|"x, x'"| ADD(("+"))
    QR["q_ref from the mission"] --> ADD
    ADD --> QD["q_des to the motors"]
```

| Situation | K | Feel |
|---|---|---|
| Mission, light touch | `K_auto` (25/25/20/10/8/6) | gives a little, springs back to the path |
| Mission, real touch / hand-guiding | `0` | floats with the hand; it stays where you leave it |

- During the mission (`K_auto`) the damping `D_auto` 7/7/5.1/2.2/1.6/1.25 gives a damping ratio of ~0.9: a light
  touch is absorbed without overshoot (the first version had 0.35, i.e. ~30 % overshoot).
- **Following a hand** uses Jacobian-shaped mass and damping (section 10): the push is cleaned per joint, then
  `M(q) = J^T Mc J`, `D(q) = J^T Dc J` with a 5 kg virtual hand mass and 20 N/(m/s) hand damping, so the hand moves
  in the direction you push with the same feel in every direction. A touch ramps in over 0.6 s (S-curve) with a
  1.8 rad/s^2 acceleration limit. Speed is capped at 0.6 rad/s while following a hand.
- **Impedance vs admittance**: impedance = *motion -> force* (the motor spring); admittance = *force -> motion*
  (this loop). Stacking them gives a stiff, accurate arm that still yields to a person.

---

## 6. The supervisor: follow, return, resume

```mermaid
stateDiagram-v2
    [*] --> HOLD_AT_START: enable at the measured pose
    HOLD_AT_START --> AUTO: key g
    AUTO --> COMPLIANT: touched (push above threshold)
    COMPLIANT --> RETURN: released (no touch for 1.5 s)
    RETURN --> COMPLIANT: touched again
    RETURN --> AUTO: back on the path (same trajectory, same phase)
    AUTO --> SETTLE: waypoint reached
    SETTLE --> AUTO: within 1 deg (pick, place) or 2.5 deg, max 3 s
    AUTO --> PARK: mission done or key q
    AUTO --> FLOAT: hard shove (E-stop), tracking error
    COMPLIANT --> FLOAT: hard shove
    FLOAT --> AUTO: key r
    FLOAT --> PARK: key q
    AUTO --> PARK: motor too hot (65 C)
    PARK --> [*]: at the start pose, motors off
```

What each state does:

| State | Command to the motors |
|---|---|
| `AUTO` | follow a **continuous path** through the taught poses (quintic, smooth trapezoid speed profile); it only stops at pick, place and home (`K = K_auto`) |
| `COMPLIANT` | the path (or a return) eases to a stop over 0.5 s (S-curve), then the arm follows the hand (shaped admittance, `K = 0`, **light guide deadband**) |
| `RETURN` | starts with the hand's last velocity fading out (no stop at release), smooth move back to the **exact point where it left the path**, then the same path eases back in over 0.6 s |
| `SETTLE` | at pick / place / home only: slow integral on the angle error removes the stiction offset (now within 0.4 deg) |
| `FLOAT` | no spring (`kp = 0`), gravity compensation + damping only; latched until `r` |
| `PARK` | slow move back to the start pose, then motors off (never off in the air) |

Touch detection with two thresholds:

```mermaid
flowchart LR
    A["tau_ext filtered"] --> B{"AUTO?"}
    B -->|"yes"| C["deadband_auto 1.6/1.6/1.9 Nm<br/>+ contact 0.7 Nm<br/>(ignores stiction while driving)"]
    B -->|"COMPLIANT"| D["deadband 0.6/0.7/0.7 Nm<br/>+ contact 0.7 Nm<br/>(light to move)"]
    C --> E{"above?"}
    D --> E
    E -->|"yes"| F["touched: follow the hand"]
    E -->|"no for 1.5 s"| G["released: return to the path"]
```

### A real push, from the recorded run

![push follow return](media/method_push_follow_return.png)

_Real log (2026-12-09). Top: the estimated push on shoulder and elbow; dotted lines = touch threshold.
At 5 s and 16 s the hand pushes the elbow above the threshold. Middle: the joints follow the hand (orange =
COMPLIANT). After release, the commanded angles (dashed) bring the arm back to the path and the mission
continues. Bottom: supervisor state._

---

## 7. Safety layers

```mermaid
flowchart TB
    A["q_des from admittance"] --> B["joint limits<br/>(a joint resting on its stop may stay)"]
    B --> C["torque limit<br/>angle error clamped so that<br/>kp x error + g stays under tau_max"]
    C --> D["motors"]
    E["tau_ext above E-stop level<br/>8/8/6/3/2/1.5 Nm"] --> F["FLOAT"]
    G["tracking error above 0.35 rad for 0.3 s"] --> F
    H["temperature above 65 C"] --> I["PARK + motors off"]
    J["no CAN frames for 100 ms"] --> K["exit, motors keep last command"]
    L["temperature above 50 C at start"] --> M["refuse to run"]
```

Plus: motors enabled one at a time at the measured pose (abort if anything moves > 3 deg), slow park before
every disable, gripper torque limited to 1 Nm, gripper switched off if its reading is outside the calibrated range.

---

## 8. How it was brought up (engineering method)

```mermaid
flowchart LR
    S0["0 Bus check<br/>7 motors answer"] --> S1["1 Probe, motors OFF<br/>hand-move: directions, zero"]
    S1 --> S2a["2a Hold, gravity OFF<br/>nudges: measured vs model sign"]
    S2a --> S2b["2b Hold, gravity ON<br/>tracking, noise floor"]
    S2b --> ID["Identify gravity model<br/>from still poses"]
    ID --> S3["3 Hand-guide<br/>tune D and thresholds,<br/>teach 6 poses"]
    S3 --> S4["4 Mission 25 %<br/>stiction deadband, settle,<br/>return to path, gripper"]
    S4 --> REC["Recorded run<br/>2 missions, 6 pushes"]
    REC --> SM["Smoothness rounds 1-5<br/>friction, paths, damping,<br/>stiff loop, cogging cancel"]
    SM --> FIN["Final recorded run<br/>2 missions, 12 pushes"]
```

Each step was checked with logged data before the next one moved the arm more. Every problem was fixed from the
data: wrong URDF masses (identification), false touches from stiction (separate mission deadband), elbow
heating (temperature park, start check), stopping short at pick (settle integral), jerky motion (section 10:
measured with spectra, step responses, A/B tests and calibration sweeps before each change).

---

## 9. Key numbers

| Quantity | Value |
|---|---|
| Control loop | 200 Hz (5.0 +- 0.2 ms), 0 late cycles in the final run |
| Observer gain | 40 1/s (25 ms) |
| Motor stiffness kp / damping kd | 120/150/150/50/30/20 Nm/rad, 5.9/10/11/2.4/1.0/0.5 (damping ratio ~0.9) |
| Feedforward | gravity (identified) + friction 0.6/0.2/0.3/0.1/0.06/0.14 Nm + cogging cancel (gain 1.0) |
| Mission admittance damping D_auto | 7/7/5.1/2.2/1.6/1.25 (damping ratio ~0.9 with K_auto) |
| Following a hand | shaped: 5 kg hand mass, 20 N/(m/s), 0.6 s ramp-in, accel limit 1.8 rad/s^2 |
| Push to start following | ~2.3 Nm base/shoulder, ~2.6 Nm elbow (about 9 N on the forearm) in the mission; ~1.3 Nm when hand-guiding |
| Release time | 1.5 s |
| Touch response | motion eases out in 0.5 s, coasts out on release, eases back in on resume; mission accel <= 63 deg/s^2 |
| Collision (E-stop) | 8/8/6/3/2/1.5 Nm |
| Mission speed | `--speed 0.5`: joints up to ~23 deg/s, one cycle ~37 s |
| Waypoint accuracy | <= 0.4 deg at pick / place / home |
| Position ripple while moving | 0.04-0.08 deg RMS (was ~0.2) |
| Gravity model residual | <= 0.8 Nm (stiction) |

The same architecture (impedance in the drive, admittance outside, sensorless contact estimation) is what
industrial cobots use; here it runs on a low-cost arm with only motor current sensing.

---

## 10. Smoothness: why the motion was jerky and what was changed (2026-12-10)

Analysis of the recorded mission (`tools/analyze_smoothness.py`, `tools/compare_smoothness.py`):

| Cause | Evidence | Fix |
|---|---|---|
| **Stick-slip** in the gearboxes | elbow stalled 25 % of the time it was commanded to move, moving in 0 -> 25 deg/s pulses; breakaway ~1.5 Nm vs sliding 0.34 Nm | **friction feedforward** along the commanded motion (`friction_comp`, ~85 % of the identified sliding friction); base/elbow kp 40->55, 30->40 |
| **Jolt when a push is detected** | commanded acceleration 210-280 deg/s^2 at every touch: the deadband switched 1.6 -> 0.6 Nm instantly | deadband blended over 0.4 s, S-curve ramp-in, **acceleration limit** 2.5 rad/s^2 while following |
| **Underdamped virtual spring** in the mission | M, D, K_auto gave damping ratio 0.33-0.39 (27-34 % overshoot) | `D_auto` for damping ratio ~0.9; light `D` kept only for following |
| **Force independency** (joints react on their own) | the hand moved 30-51 deg off the push direction, 20x easier in one direction than another | **Jacobian-shaped following** (below) |
| Payload | torques empty vs carrying the cube differ by 0.1-0.2 Nm | not a cause |

### Jacobian-shaped following

A true hand-space admittance needs a clean hand force, but the force estimated from motor currents is too noisy:
2.9 N median and 6-14 N peaks with nobody touching (your pushes are ~4 N). So the push is first cleaned per joint
(joint deadband, as before) and then drives a joint-space mass-damper whose matrices are shaped by the Jacobian:

```
M(q) x'' + D(q) x' = tau_eff,     M(q) = J^T Mc J + m0 I,     D(q) = J^T Dc J + d0 I
```

With `Mc`, `Dc` diagonal in hand space (5 kg, 20 N/(m/s)), the **hand** behaves like one mass-damper, the same in every
direction. For a 10 N push the hand now moves 9-14 deg off the push direction (was 34-49 deg), and the speed differs
1.4x between directions (was ~2x, up to 20x for small pushes).

```mermaid
flowchart LR
    T["joint push estimate<br/>tau_ext"] --> DB["per-joint deadband<br/>(removes noise, stiction)"]
    DB --> S["M(q) x'' + D(q) x' = tau_eff<br/>M, D = J^T (hand mass, damping) J"]
    S --> L["S-ramp + accel limit"]
    L --> X["joint offset x, x'"]
    X --> Q["q_des = q_ref + x"]
```

### Before / after on the real arm (2 missions, 8 pushes each)

| Metric | Before | After |
|---|---|---|
| Elbow stalled while commanded to move | 25 % | 15 % |
| Base stalled | 21 % | 13 % |
| Elbow mean tracking error | 2.2 deg | 1.2 deg |
| Base mean tracking error | 1.2 deg | 0.5 deg |
| Wrist pitch stalled | 19 % | 17 % |
| Jolt at push detection (mean peak) | 252 deg/s^2 | 183 deg/s^2 (most pushes 113-155) |
| Faults / settle timeouts | 0 | 0 |

| Before | After |
|---|---|
| ![before stick-slip](media/analysis_before_stickslip.png) | ![after stick-slip](media/analysis_after_stickslip.png) |
| ![before push](media/analysis_before_push.png) | ![after push](media/analysis_after_push.png) |

Torques over the whole mission (white = moving empty, green = carrying the cube, orange = being pushed):
![torques after](media/analysis_after_torques.png)

Video of the run after the changes: [`media/mission_smooth_h264.mp4`](media/mission_smooth_h264.mp4).

**Still open:** the elbow and wrist still stick-slip when moving slowly (15-17 % stalls at 25 % speed). Breakaway
friction (~1.5 Nm) is far above sliding friction, which feedforward alone cannot cover. Next options: run faster
(stick-slip falls with speed), a small torque dither while moving, more elbow stiffness, or a velocity-based
friction observer.

### Round 2: continuous paths + dither (2026-12-10)

"Each move stops and starts": the mission was 9 separate moves, each starting and ending at zero speed, plus a
settle wait at every pose. Now:

- **Continuous paths** (`task.ViaTrajectory`): quintic segments through the poses with position, velocity and
  acceleration continuous. The mission is 3 paths (home -> pick, pick -> place, place -> home); it only stops where
  the gripper works. Intermediate poses are passed (`above_pick` at 33-42 mm/s; `above_place` slows to ~7 mm/s
  because one joint reverses there). `path.blend` (0..1) sets how much corners are rounded.
- **Dither**: 25 Hz torque (0.05-0.4 Nm per joint) only while a joint is commanded to move, to keep the gearboxes
  from sticking. Off when holding still.
- Elbow kp 40 -> 50, grip wait 2 -> 1.5 s.

| Real arm | Original | Friction feedforward | Continuous + dither |
|---|---|---|---|
| Stops per mission cycle | 7 poses + 3 grips | 7 + 3 | **3** (pick, place, home) |
| Elbow stalled while commanded to move | 25 % | 15 % | **12 %** |
| Base stalled | 21 % | 13 % | 13 % |
| Shoulder stalled | 6 % | 6 % | 3 % |
| Wrist pitch stalled | 19 % | 17 % | 13 % |
| Elbow mean tracking error | 2.2 deg | 1.2 deg | 0.9 deg |
| Jolt at push detection | 252 deg/s^2 | 183 | 155 |

![continuous stick-slip](media/analysis_continuous_stickslip.png)

_The elbow tracks smoothly when it moves fast (right, 30 deg/s); the remaining pulses happen only when it creeps
at ~4 deg/s (its share of a long move where other joints do most of the travel). Video:
[`media/mission_continuous_h264.mp4`](media/mission_continuous_h264.mp4)._

### Round 3: faster smooth profile (2026-12-10)

Stick-slip depends almost only on how slowly a joint is asked to move (3 real runs): 19-31 % stalled at 1-3 deg/s,
0-4 % above 10 deg/s, and the joints spent more than half the mission below 3 deg/s. The admittance (virtual mass /
damping / spring) moved the arm during only 3-4 % of the untouched mission, so it was not the cause.
Changes: mission at `--speed 0.5`; a smooth trapezoid speed profile (cosine ramps, 30 % of the time, then cruise;
peak/average 1.43 instead of 1.875 for min-jerk); paths re-timed by the joint speed limits; joints that move less than
2 deg on a path do it in 0.5 s at the start. Result: elbow stalls 12 -> 3.6 %, base 13 -> 6.7 %, wrist pitch 13 -> 6.2 %.

### Round 4: the wobble = under-damped motor position loop (2026-12-10)

The remaining wobble had a fixed rhythm: 2.3-3.9 Hz on every main joint (90-96 % of the speed-error power in
1-8 Hz), close to each joint's natural frequency sqrt(kp / inertia). The damping ratio of the motor's own spring-damper
was only 0.34 (elbow) and 0.35 (shoulder): kp had been raised against stick-slip without raising kd. It was the same
when lifting and lowering, so not gravity related. Fix: `kd = 2 * 0.9 * sqrt(kp * inertia)` per joint
(kd 4.0 / 5.1 / 6.4 / 1.3 / 0.55 / 0.4), plus a 0.3 s ease-out of the path when a touch is detected.

| Joint | 2-6 Hz wobble before -> after [deg/s] | speed error RMS before -> after |
|---|---|---|
| shoulder | 5.4 -> 2.0 | 5.7 -> 3.0 |
| elbow | 6.3 -> 2.7 | 6.3 -> 3.5 |
| base | 6.7 -> 5.6 | 5.7 -> 5.0 |
| wrist pitch | 7.4 -> 5.4 | 8.1 -> 6.0 |

![wobble spectrum](media/wobble_spectrum.png)

![after damping](media/analysis_damped_stickslip.png)

_Shoulder and elbow resonance peaks dropped ~5x. The base and wrist pitch barely changed: their wobble is not only
missing damping (next: check dither and friction on those two joints)._

### Round 5: the real cause of the remaining wobble = motor cogging, and cancelling it (2026-12-10)

Tests that ruled things out (same slow moves, real arm, 200 Hz logs):

| Test | Result |
|---|---|
| Dither current / off / 2x strong | identical ripple: dither is not the cause and not the fix |
| Control-loop timing | 5.0 +- 0.2 ms: regular, not the cause |
| Motor stiffness kp x3 (55/40/50/15 -> 120/150/150/50, kd for damping ratio 0.9) | tracking lag 3x smaller, stalls 2-4x fewer, **but the ripple stayed the same size** |
| Ripple vs joint angle | a sawtooth repeating every **2.86 deg** (RS06: base, shoulder, elbow) and **2.59 deg** (RS00 wrist pitch), identical on every pass |
| Slow sweep at 3 deg/s, both directions | same pattern at the same angles in both directions (correlation 0.89-0.97 after the 0.3 deg tracking lag) |

A torque that repeats every 2.86 deg of joint angle (= 40 deg rotor turn through the 9:1 gearbox / 14 detents),
identical in both directions, is the motors' **cogging torque** (magnets pulling the rotor to detent positions).
About 1 Nm peak-to-peak (elbow ~1.9 Nm). It is inside the motor, so controller gains could not remove it.

**Fix: cogging compensation.** `tools/cogging_fit.py` fits each joint's cogging torque from slow calibration sweeps as a
4-harmonic periodic function of the joint angle (R^2 0.87-0.98) into `cogging.yaml`; the controller adds the opposite
torque every cycle (`cogging_comp`, gain 1.0; 0.8 was tested first). The stiff inner loop is kept: the softness you feel when pushing comes
from the admittance loop, the motor loop itself should be stiff.

![cogging fit](media/cogging_fit.png)

| Joint | ripple RMS, stiff gains | + cogging cancel (80 %) | peak-to-peak |
|---|---|---|---|
| base | 0.216 deg | **0.077 deg** (-64 %) | 0.73 -> 0.32 deg |
| shoulder | 0.108 deg | **0.044 deg** (-59 %) | 0.41 -> 0.22 deg |
| elbow | 0.127 deg | **0.055 deg** (-56 %) | 0.47 -> 0.26 deg |
| wrist pitch | 0.208 deg | **0.113 deg** (-46 %) | 0.74 -> 0.48 deg |

Recalibrate (`--stage hold` with the sweep keys `w <joint> <deg> <deg/s>`, then `tools/cogging_fit.py`) after a motor is
replaced or re-zeroed: the table is tied to each motor's rotor angle.

Gain 1.0 (slow-move test): ripple RMS base 0.051, shoulder 0.035, elbow 0.037, wrist pitch 0.098 deg
(-76 / -68 / -71 / -53 % against no cancellation).

**Full mission with everything** (speed 0.5, 2 cycles, 6 pushes, all followed / returned / resumed, pick and place
within 0.4 deg on every joint):

| Joint | stalled while commanded to move | position ripple RMS | mean tracking lag |
|---|---|---|---|
| | soft gains -> kd fix -> **stiff + cogging cancel** | | |
| base | 6.0 -> 2.4 -> **0.2 %** | 0.196 -> 0.176 -> **0.046 deg** | 0.30 -> 0.31 -> **0.10 deg** |
| shoulder | 2.2 -> 0.7 -> **0.1 %** | 0.191 -> 0.093 -> **0.047 deg** | 0.62 -> 0.62 -> **0.22 deg** |
| elbow | 2.3 -> 0.4 -> **0.2 %** | 0.206 -> 0.110 -> **0.042 deg** | 0.92 -> 0.61 -> **0.23 deg** |
| wrist pitch | 5.3 -> 5.7 -> **0.4 %** | 0.264 -> 0.195 -> **0.079 deg** | 0.63 -> 0.61 -> **0.19 deg** |

### Summary: why it was jerky and what fixed it

| Cause | Fix | Effect |
|---|---|---|
| Stop at every waypoint (9 separate moves) | continuous quintic paths, stop only at pick / place / home | 10 -> 3 stops per cycle |
| Joints asked to crawl at 1-6 deg/s (stick-slip) | smooth trapezoid profile, re-timed paths, speed 0.5 | stalls 25 % -> 4 % |
| Soft motor loop (kp 3x below Seeed defaults) + weak damping | kp 120/150/150/50, kd for damping ratio 0.9 | lag 3x smaller, stalls ~0 |
| **Motor cogging torque** (2.86 deg period, ~1 Nm) | cogging compensation from a calibration sweep | ripple -70 % |
| Jolt when touched | S-curve ease-out of path and return (0.5 s), follow ramp 0.6 s, accel limit 1.8 rad/s^2 | mean 252 -> 133, max 313 -> 170 deg/s^2 |
| Jump when resuming the path | ease-in over 0.6 s after a return | 533 -> <= 63 deg/s^2 |
| Sharp turns at pass-through poses | path timing with speed AND acceleration limits (forward/backward pass) | 507 -> 92 deg/s^2 (sim) |
| Stop at release while still moving | the hand's last velocity fades out (0.15 s) into the return | 213-219 -> 50-88 deg/s^2 |

---

## 11. Final results (2026-12-10)

Final recorded run: 2 pick-and-place missions at `--speed 0.5`, a hand pushed the arm 11 times during the moves
(it was following a hand 29 % of the time), log `logs/auto_motorbridge_20261210_011502.npy`.

![final smooth mission](media/final_highlight.gif)

| Joint | stalled while commanded to move | position ripple RMS | mean tracking lag | max temperature |
|---|---|---|---|---|
| base | 0.0 % | 0.053 deg | 0.08 deg | 34 C |
| shoulder | 0.1 % | 0.043 deg | 0.20 deg | 39 C |
| elbow | 0.1 % | 0.043 deg | 0.27 deg | 53 C |
| wrist pitch | 0.3 % | 0.082 deg | 0.20 deg | 41 C |

- Stops per mission cycle: 3 (pick, place, home); all three reached within 0.4 deg on every joint.
- Every push: followed, released, returned to the exact point where it left the path, resumed (12 events in the log
  output; 11 detected as separate touch onsets).
- No faults, no E-stop, no settle timeouts, 0 late control cycles.

**Overall before -> after** (same arm, same taught poses):

| | first version (2026-12-09) | final |
|---|---|---|
| stops per cycle | ~10 (every pose + settle) | 3 |
| joints stuck while they should move | up to 25 % (elbow) | <= 0.3 % |
| position ripple while moving | ~0.2 deg RMS (stick-slip + cogging) | 0.04-0.08 deg RMS |
| tracking lag | 0.3-0.9 deg | 0.08-0.27 deg |
| accuracy at pick / place | 19 mm short at pick, then <= 1 deg | <= 0.4 deg |
| mission time per cycle | ~115 s at 25 % speed | ~37 s at 50 % speed |
| push direction vs hand motion | 30-51 deg off | 9-14 deg off (shaped following) |

| | |
|---|---|
| ![pick](media/final_01_pick_grip.jpg) | ![push](media/final_02_hand_push_following.jpg) |
| At `pick`: gripper CLOSE | A hand pushes: following |
| ![return](media/final_03_returning_to_path.jpg) | ![place](media/final_04_place_release.jpg) |
| Released: returning to the path | At `place`: gripper OPEN |

Videos: [`media/final_mission_h264.mp4`](media/final_mission_h264.mp4) (100 s) and
[`media/final_highlight_2x.mp4`](media/final_highlight_2x.mp4) (18 s).

**Still open / limits**

- **Touch, release and resume jerks: fixed (2026-12-10, final push-response run below).** First round: In the final run touches during a *return* froze the return
  motion instantly (243-313 deg/s^2) and the ease-out on the path overlapped with the hand-follow start. Now every
  motion (path or return) eases out with a 0.5 s S-curve, and the follow ramps in over 0.6 s with a 1.8 rad/s^2 limit.
  Real arm, 16 pushes (many during returns): mean **242 -> 133 deg/s^2**, worst **313 -> 170**, peaks 0.2-0.5 s after the
  touch instead of at the touch. The remaining ~170 deg/s^2 happen when the shoulder is moving at ~23 deg/s; a longer
  ease-out would lower them but lets the arm keep moving further after a touch (0.5 s ~ 6 deg, 0.8 s ~ 9 deg), so the
  stopping distance was kept short on purpose.
- **Elbow heat**: it carries ~7 Nm all the time (the forearm is 1.5x heavier than the URDF); 53 C after back-to-back
  tests. Keep the motors off between sessions; the controller parks at 65 C and refuses to start above 50 C.
- **Cogging table is per motor**: recalibrate (`w` sweeps + `tools/cogging_fit.py`) after replacing or re-zeroing a motor.
- **Wrist pitch** has the largest remaining ripple (0.08 deg); its cogging fit is the weakest (R^2 0.87).
- Not a certified safety system (see README section 13).

### Final push-response run (2026-12-10 01:40)

After the touch fix, a closer look at the remaining commanded-acceleration spikes found three more causes, all fixed:

1. **Resume jump** (6 of 8 big spikes, up to 533 deg/s^2): after a return the mission path continued at the speed it had
   when it was paused (0 -> 23 deg/s in 0.1 s). Now the path eases back in over 0.6 s.
2. **Sharp turns at pass-through poses** (507 deg/s^2 in simulation): the path was re-timed by joint *speed* limits only,
   which turned gentle curves into sharp turns at full speed. Now the path is timed with speed **and acceleration**
   limits (forward/backward pass over the path, curvature limit, smoothed for jerk).
3. **Stop at release while still moving** (213-219 deg/s^2 when let go at 8-11 deg/s): the return started from rest.
   Now the hand's last velocity fades out (0.15 s) into the return.

Recorded run, 2 missions, 9 pushes (log `logs/auto_motorbridge_20261210_013946.npy`):

| | value |
|---|---|
| mission (incl. resume) commanded acceleration | max **63** deg/s^2, 99 % below 52 (was 533) |
| release | mean 49, max 88 deg/s^2 (was up to 219) |
| touch onset | mean 153 deg/s^2; the largest (309) is the arm following a firm 3.4 Nm hand push, not a controller jerk |
| following a hand | 98 % of the time below 150 deg/s^2 (the hand sets the pace) |
| stalled while moving | base 0.0 %, shoulder 0.0 %, elbow 0.0 %, wrist pitch 0.2 % |
| position ripple RMS | 0.046 / 0.031 / 0.037 / 0.070 deg |
| pick / place / home | within 0.3 deg |
| elbow temperature | max 52 C |

![final push response](media/final_push_highlight.gif)

Videos: [`media/final_push_response_h264.mp4`](media/final_push_response_h264.mp4) (87 s),
[`media/final_push_highlight_2x.mp4`](media/final_push_highlight_2x.mp4) (15 s).
