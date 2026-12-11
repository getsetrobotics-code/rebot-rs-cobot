# reBot B601-RS: admittance + impedance on the real arm, step by step

Folder: `~/admittance_cobot` on the robot computer (git). The original files from `~/Downloads/admittance and impedance`
are kept unchanged in `original/`. Python: `P=~/rebot-holoscan/.venv-holoscan/bin/python` (has motorbridge + pinocchio).

```
cd ~/admittance_cobot; P=~/rebot-holoscan/.venv-holoscan/bin/python
```

Rules for every step: start with the arm **folded on its rest**, hand near the power switch,
clear area. `q` + Enter (or Ctrl-C) = slow park back to the start pose, then disable.
`x` = exit at once with the motors still ON and holding. Never pull power with the arm out:
RobStride motors have no brake, so the arm falls.

## Step 0: bus check (done 2026-12-08)
PCAN-USB `can0` 1 Mbit/s, all 6 RobStride motors answer (ids 1-6, host 0xFD). Folded rest reads
q = [0.8, 0, 0, 0.3, 5.3, -0.5] deg. Motor-side torque limits are the factory maximums (36 / 14 Nm).

## Step 1: read-only probe (motors stay OFF)
```
$P main.py --backend motorbridge --stage probe
```
Move one joint at a time by hand, from the rest pose, and check the reading goes UP when moved like this:

| joint | + direction (from rest)                          | TCP change for +10 deg |
|-------|--------------------------------------------------|------------------------|
| 1     | base turns clockwise seen from above (gripper to the right) | y -5 cm |
| 2     | shoulder tips forward, gripper drops             | z -5 cm |
| 3     | forearm lifts, gripper rises                     | z +9 cm |
| 4     | wrist pitches, gripper rises                     | z +5 cm |
| 5     | gripper swings left                              | y +3.5 cm |
| 6     | wrist roll                                       | -       |

A joint that reads the opposite way -> set its `hardware.sign` to -1 in config.yaml.
A joint that is not ~0 on its rest/zero mark -> set `hardware.offset` (rad). Do NOT re-zero the motors.

## Step 2a: hold with NO gravity feed-forward (pure PD)
```
$P main.py --backend motorbridge --stage hold --gravity 0
```
Enables joint 6 -> 1 at the measured pose (aborts + disables if anything moves > 3 deg). Nothing should move.
At rest the stops carry the arm, so tau_meas ~ 0 there: compare only after lifting. Type, one at a time,
waiting until it settles:
1. `m 3 15`, then `m 3 15` again: elbow target +30 deg. Without gravity support the forearm sags about
   13 deg below the target (`q_err` j3 ~10-15): expected.
2. `m 2 15`: shoulder forward (gripper stays above the rest height because the elbow is up).
3. Read the printed `tau_meas` vs `g_model` for joints 2, 3, 4: **same sign and within ~20 %** = model OK.
   `|tau_ext|` shows the difference directly (should be small).
4. `m 2 -15`, `m 3 -15`, `m 3 -15`, then `q` (parks back onto the rest pose and disables).
With --gravity 0 the external-torque E-stop is OFF (stops read as external torque); the tracking check stays on.
If anything trips, the arm HOLDS where it is: type `q` to park. Copy the `!!` line for me.

## Step 2b: hold WITH gravity feed-forward
```
$P main.py --backend motorbridge --stage hold
```
Same nudges. Now `q_err` should be ~0-1 deg and `|tau_ext|` small with nobody touching.
(Back to normal here: the E-stop is on again with --gravity 1.)
Note the largest `|tau_ext|` per joint at rest: that is the noise floor. `admittance.deadband` should be
about 1.5x it. Push the arm gently: it resists like a spring and `tau_ext` shows the push with the right sign.

## Step 3: hand-guiding (admittance)
```
$P main.py --backend motorbridge --stage guide
```
Push the arm: it follows (max 0.6 rad/s) and stays where you leave it (1.5 s after release).
Too heavy -> lower `admittance.D`. Too twitchy or drifting alone -> raise `deadband`.
Teach the poses (type while holding still): `s rest`, `s home`, `s above_pick`, `s pick`,
`s above_place`, `s place`. They are written to `taught_poses.yaml` and override config.yaml.

## Step 4: auto pick & place, slow
```
$P main.py --backend motorbridge --stage auto --speed 0.25
```
Holds until you type `g`. Touch the arm during a move: it goes compliant, then continues from where you
left it. A hard push (> `supervisor.estop_tau_nm`) -> FLOAT (gravity comp only, latched): `r` resumes.
Raise `--speed` step by step only after clean runs. The gripper is not driven yet (motor 7 stays off).

## Logs
`logs/<stage>_<backend>_<time>.npy`, columns t, state, mode, q(6), q_des(6), qd(6), tau_meas(6), tau_ext(6), g(6).

## Sim (no arm)
```
$P main.py --backend sim --stage guide --demo-touch --keys "10:q" --duration 20
$P main.py --backend sim --stage auto --demo-touch --keys "1:g" --duration 40
```
