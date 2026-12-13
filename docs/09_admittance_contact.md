# Step 9 — Contact handling: admittance on the robot

**Status (lab, 2026-12-01):** a second-order admittance on the FR3 keeps a contact with a
rigid bin steady at about 12 N (no oscillation, no reflex), lets the operator push the robot
by hand (about 400 N/m, it springs back), and stops smoothly when the clutch is released.

## Problem

With the plain position loop (`v = position_gain (target − x)`), a stylus held below a rigid
object keeps pushing the robot into it. Measured on 2026-11-24 and 2026-11-30: contact forces
of 15–36 N, collision reflexes at about 30 N, and on/off oscillation with the contact force
limit (10–22 N, lag9).

## Approaches tried and removed

| Approach (date, bag) | Result (measured) | Why removed |
|---|---|---|
| franky `ExponentialImpedanceMotion`, target updated at 50 Hz (2026-11-30, imp1) | hold OK (hand push 1.7 cm → 6.6 N); in free motion `controller_torque_discontinuity` reflex after 1.8 s | each new motion restarts the spring: torque jumps |
| Velocity loop + libfranka internal Cartesian impedance 500 N/m (imp2, imp4, imp5) | contact 15–36 N, collision protection at 33–36 N | stiffness setting had no visible effect |
| Same, 200 N/m (imp6) | hand push 17–18 N for 1.4 mm (≈ 12000 N/m); operator: "very rigid" | as above |
| Pose motions (`CartesianMotion`) + internal impedance (imp3) | "Motion finished commanded, but the robot is still moving" | incompatible with a compliant controller |
| First-order admittance `v += (|f| − db)/D` (adm1, adm2) | adm1: contact steady 10 N; adm2 (D 50): `joint_velocity_discontinuity` reflex while braking | velocity jumps with force spikes; replaced by the second-order version |

The code of these approaches was removed after this step (see the CHANGELOG); it is still in
the git history.

## Control law

As in Pagliara et al. (CASE 2024, arXiv 2404.07672), a reference `x_r` follows

```
M a + D(f) v + K (x_r − x_target) = f_env
```

- `M` = `admittance_mass` 3 kg, `K` = `admittance_stiffness` 400 N/m.
- Variable damping: `D` = 50 N·s/m in free motion, rising to 300 N·s/m
  (`admittance_contact_damping`) as the force beyond the dead band reaches 3 N
  (`admittance_contact_force`). High damping in contact without capping the free speed.
- Implicit (backward Euler) integration at 50 Hz, then jerk (100 m/s³), acceleration
  (2 m/s²) and speed (0.15 m/s) limits on `x_r`, as Omarali et al. (TAROS 2019) limit the
  Panda commands.
- The robot is sent `v = v_r + 2 (x_r − x)` (Cartesian velocity interface).
- The target is kept within `impedance_max_offset` 2 cm of `x_r`, so the steady contact force
  is at most `K × 0.02 + deadband` ≈ 13 N.

### Environment force

`f_env` = −(`O_F_ext_hat_K` − value at enable), then:

1. **Velocity compensation:** in free motion the estimate grows along the motion. Measured
   (adm4c, adm4d at 5 cm/s): B ≈ [75, 35, 50] N·s/m, correlation 0.7–0.8; at about 9 cm/s
   the error stops growing at ~3 N (adm5). The admittance uses `f − clip(B v, ±3 N)`.
   Hypothesis: unmodelled joint friction.
2. Low-pass filter, τ = 0.03 s.
3. Dead band 5 N.

Without the compensation (adm4d) the admittance read the error as a resisting force: the
robot was slow, the contact damping switched on in free motion and accelerations reached
3 m/s² ("scratching" felt by the operator).

### Clutch release

Releasing the clutch while moving used to step the velocity to zero:
`joint_velocity_discontinuity` reflex at 0.04 m/s (adm5_1551). Now `x_r` keeps running with
damping only (no spring) until it is at rest. With a spring to the release point it overshot
and came back by 3–6 mm (adm7_1607).

## Touch side

Position-position coupling with damping, as the master force of Pagliara et al. 2025
(arXiv 2503.21288): `F = K_h e + D_h ė` outside a dead band, `e` = robot − stylus target,
`ė` low-pass filtered, saturated at `max_force` 1.0 N. Defaults since 2026-12-07 (bil3):
`rate` 100 Hz, `pp_stiffness` 100 N/m, `pp_deadband` 3 mm, `pp_damping` 1.5 N·s/m,
`pp_rate_filter_tau` 0.02 s. On 2026-12-01 the lab values were 60–80 N/m, 5–10 mm, 1.0 N·s/m
at 50 Hz with τ 0.05 s.

## Lab results (2026-12-01, FR3, box off)

Config: as above, `dynamics_factor` 0.15, `rate` 50 Hz, `contact_force_limit` 15 N.

| Bag | Test | Result (measured) |
|---|---|---|
| adm6_1557 | free motion | up to 0.13 m/s, acceleration p95 0.30 m/s²; compensated force p50 1.9 N, > 5 N for 0.5 % of the time |
| adm6_1557 | bin contact ×2 | steady 12.2–12.6 N (±1 N), max 14.7 N (predicted 13 N); stylus force up to 1.0 N |
| adm6_1557 | hand push ×2 | 12.8 N at 19 mm, 15 N at 31 mm (≈ 400 N/m beyond the dead band); springs back |
| adm7_1607 | 20 clutch releases | above 0.08 m/s: 4–6 mm overshoot, 3–6 mm back |
| adm8_1625 | 20 clutch releases, up to 0.125 m/s | glide 4–9.5 mm, 0 mm back; no reflex in 92 s |

Comparison with the earlier approaches on the same bin: 15–36 N with reflexes (internal
impedance), 10–22 N oscillating (contact limit only).

## Bilateral test: robot pushed by hand (2026-12-07, FR3, box off)

Robot side as in adm6. Clutch engaged from a terminal (`/touch_to_franka/clutch` true), stylus
left free in the air, robot pushed by hand. Since then a double click on stylus button 1 latches the
clutch in the same way (next press releases).

| Bag | Touch settings | Result (measured) |
|---|---|---|
| bil1_1115 | 50 Hz, 80 N/m, 5 mm, D 1.0, τ 0.05 s | stylus target follows 82–97 % of the push; robot springs back 6–41 mm on release |
| bil2_1120 | 50 Hz, 150 N/m, 3 mm, D 1.5, τ 0.05 s | stylus jerky and trembling: force step p95 0.138 N per update, stylus speed 3–8 Hz rms 17 mm/s (peak ≈ 5 Hz) |
| bil3_1130 | 100 Hz, 100 N/m, 3 mm, D 1.5, τ 0.02 s | force step p95 0.056 N, stylus speed 3–8 Hz rms 5 mm/s; stylus follows 92–97 %; robot springs back 2–9 mm in 4 of 6 pushes |

The spring-back is the admittance pulling the robot to the stylus target: the stylus is the
master, so the remaining robot–stylus gap closes from the robot side. Hypothesis for the bil2
tremble (not measured directly): the free stylus on the stiffer spring is underdamped, and the
damping term, computed from 50 Hz samples and filtered with τ 0.05 s, comes too late at 5 Hz.

**Open points:**

- In fast free motion the stylus force reaches 0.7–1.0 N (p95): the robot is 13–17 mm behind
  the stylus.
- One `cartesian_motion_generator_joint_velocity_discontinuity` reflex at about 16:12 on
  2026-12-01 was not recorded; its cause is unknown.

## Lab command (terminal 3)

```bash
python -m franka_teleop.franka_teleop_node --ros-args --params-file ~/franka_ws/install/franka_teleop/share/franka_teleop/config/franka_teleop.yaml -p robot_ip:=172.16.0.2 -p "workspace_half_size:=[0.0, 0.0, 0.0]" -p dynamics_factor:=0.15 -p rate:=50.0 -p state_rate:=100.0 -p max_speed:=0.15 -p max_accel:=2.0 -p impedance_max_offset:=0.02 -p contact_force_limit:=15.0 -p gripper_enabled:=true -p admittance_mass:=3.0 -p admittance_damping:=50.0 -p admittance_contact_damping:=300.0 -p admittance_stiffness:=400.0 -p admittance_deadband:=5.0 -p admittance_contact_force:=3.0 -p "admittance_velocity_comp:=[75.0, 35.0, 50.0]"
```

The rosbags (2026-11-30 and 2026-12-01) are kept outside the repository. The final
configuration (contact damping 2000, velocity feed-forward) is in [docs/10](10_final_system.md).
