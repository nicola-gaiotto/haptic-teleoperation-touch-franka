# Changelog

All notable milestones of the project. The newest entry is at the top.
Format: `## [version] - date` followed by what was added, changed or fixed.

## [1.1.0] - 2026-12-18 - Time-delay study, lab start script, report
### Added
- report/: project report and user manual in LaTeX (Part I report, Part II user manual,
  appendices with the parameters, the work log and the USB protocol). The GitHub Actions
  workflow *Build report PDF* compiles it at every push that changes report/ (artifact
  `report-pdf`).
- README: demo clips (pick and place of a cloth, robot pushed by hand with the stylus
  following), photos of the setup and of the Touch with its buttons, screenshot of RViz and the
  control panel. Faces and passers-by are pixelated.
- touch_to_franka: injected time delays for the delay study (professor, 2026-12-14):
  `delay_forward` (target to the robot) and `delay_backward` (robot position used by the
  position-position coupling), in seconds, default 0, live with `ros2 param set`. The undelayed
  target is published on `/touch_to_franka/target_local`; the clutch release is never delayed.
- docs/10, "Time delay": delay study up to 500 ms each way (labs 2026-12-15 and 2026-12-17).
  In normal use, stylus held, no oscillation at any delay; robot lag = forward delay + 40–50 ms;
  tracking error 5 → 35 mm RMS; contact peaks with the bin 9–17 N at every delay. Delay in one direction only at 100, 250
  and 500 ms (lab 2026-12-18): the forward delay sets the robot lag, the backward delay the drag.
  Video clip (GIF and MP4) of the teleoperation with 250 ms each way and figure delay_R3_video
  (video frames with the stylus and robot positions; tools/analysis/delay_video_figure.py). Figures R1
  (lag, error and drag against the delay), R2 (tracking at 0, 100, 250 and 500 ms) and R6
  (free stylus after a release) from `tools/analysis/delay_figures.py`.
- tools/lab/start_session.sh: opens the five lab terminals with the right environment
  (asks before the robot moves; never enables the robot).
- GitHub Actions workflow *Unit tests*: runs the pytest suites of franka_teleop and
  touch_raw_driver on Python 3.10 and 3.12 at every push.
### Changed
- docs/10: release test (free stylus, clutch latched) described as the trade-off between
  stability and transparency of the coupling: the delay the free stylus tolerates depends on
  the stiffness and on how sharply it is released (50 N/m stable at 50 ms). "Limitations and
  future work" became "Future work"; reflex recovery moved to "Running it".
- docs/10: contact numbers recomputed with the force estimate minus its value at enable, as in
  the report: bin (speed2_1632, 3 contacts) steady 10–11 N, peak 18 N; cube (cube1_1205)
  10–13 N; recording name tforce2_1152 (was written tforce2_1150).
- touch_teleop: the light blue workspace box is no longer drawn in RViz by default (new
  parameter `show_workspace`, default false). The keyboard target limit itself is unchanged.
- docs/10 and README: Touch force 1.5 N commanded, about 1.3 N measured with the kitchen scale
  (2026-12-15).
### Fixed
- Stylus buttons: comments and docs said that button 1 is the one near the tip. Button 1, the
  clutch, is the dark button nearer the gimbal; button 2 (gripper) is the light grey one
  (driver, touch_to_franka, docs/08, docs/10, docs/usb_protocol.md, tools/usb/button_sniffer.py).
  No change in behaviour.
- docs/calibration.md: `gravity_gain` is 0.85 (was written ≈ 0.7).

## [1.0.2] - 2026-12-14 - Dead band while holding an object
### Added
- franka_teleop: `admittance_deadband_holding` [N] (default 0 = same as
  `admittance_deadband`): dead band used after a successful grasp, back to the normal one
  when the gripper opens. `teleop_final.yaml`: 9 N. Lab 2026-12-14 (pasta9_1153, 0.5 kg bag
  of pasta): the weight reads as an external force (|F| 6.5 N median while carrying), so with
  5 N the robot was in "contact" mode, slow and jerky; with 9 N set by hand it tracked as in
  free motion (3.8 mm median error). docs/10 section "Heavier objects".

## [1.0.1] - 2026-12-14 - No workspace limit by default
### Changed
- franka_teleop: no workspace limit by default (lab 2026-12-14, a cloth is picked from the
  table): `workspace_half_size` [0, 0, 0] and `min_height` -1 (off) in the node and in
  `franka_teleop.yaml`; `teleop_final.yaml` also turns `contact_force_limit` off. The admittance
  still bounds the contact force (about 13 N) and the FR3 collision reflex stays active.
- `teleop_final.yaml`: `gripper_force` 20 -> 60 N, for a firmer grasp of a cloth (lab 2026-12-14).

## [1.0.0] - 2026-12-13 - Bilateral teleoperation of the FR3, final configuration
### Added
- `ros2/franka_teleop/config/teleop_final.yaml`: final configuration of `franka_teleop`,
  `touch_to_franka` and `touch_raw_driver` (lab 2026-12-07, used for the demo video), loaded
  as an overlay after each node's own parameter file.
- docs/10: final system, how to run it, measured results (video_1709: delay 60 ms, 5.2 mm
  RMS at up to 0.2 m/s; speed2_1632: 70 ms, 9.0 mm at up to 0.27 m/s), the speed versus
  smoothness trade-off (speed1-speed6) and limitations.
- `tools/analysis/final_tracking_figures.py`: free-motion tracking figures and numbers from a
  rosbag, without ROS.
### Changed
- README rewritten for the final system (FR3, architecture, results, status of every step);
  `ros2/franka_teleop/README.md` and docs/references.md updated (control papers, franky).
- touch_to_franka and franka_teleop changes from the lab of 2026-12-07:
  - franka_teleop: `admittance_velocity_ff` (0-1, default 0): velocity feed-forward in the
    admittance, the free-motion damping acts on (v - v_target). Removes the D/K lag (0.125 s)
    and the K x max_offset / D speed cap (0.16 m/s). Offline sim (1 Hz, 5 cm sinusoid):
    delay 240 -> 80 ms with max_speed 0.5 and dynamics_factor 0.25; raising only the speed
    limits changes nothing without it.
  - touch_to_franka: releases the clutch when franka_teleop reports an error or goes from
    enabled to disabled (lab 2026-12-07, cube1_1205: after a Cartesian reflex the latched
    clutch kept the free stylus on its spring to a stopped robot and it oscillated at ~2.5 Hz).
  - franka_teleop: enabling with a lost robot connection logs an error instead of crashing
    the node (lab 2026-12-07: `RuntimeError: Net Exception` in `_on_enable`).
  - touch_raw_driver: HARD_MAX_DELTA 1000 -> 1600 so the Touch can render more than 1 N in
    contact (latch1_1144: motors 2/3 saturated at 1000 for ~30 % of the contact time). Defaults
    unchanged (max_delta 600, max_force 1.0); rms_limit still caps the average command.
  - touch_to_franka: double click on stylus button 1 latches the clutch (`clutch_double_click`
    0.3 s, 0 = off): the robot stays coupled with the stylus left free, so pushing the robot by
    hand moves the stylus without any terminal command. The next press releases. Only a short
    first click (<= 0.3 s) counts, so a quick re-grab after a long hold never latches.
  - touch_to_franka: new defaults from the bilateral test of 2026-12-07 (robot pushed by hand,
    stylus follows): `rate` 100 Hz (Touch force updated at the /franka/pose rate),
    `pp_stiffness` 100 N/m, `pp_deadband` 3 mm, `pp_damping` 1.5 N s/m, `pp_rate_filter_tau`
    0.02 s. Stylus tremble at 3-8 Hz 3x lower than with 150 N/m at 50 Hz (docs/09).
### Removed
- `docs/repository_workflow.md` (personal git notes) and `docs/media/README.md` (list of
  media that were never added).

## [0.4.0] - 2026-12-01 - Touch -> FR3 teleoperation, force feedback, compliant contact
### Changed
- Removed approaches that did not work in the lab (still in the git history; results in
  docs/09): `control_mode` position and impedance (franky pose and impedance motions),
  `cartesian_impedance` (libfranka internal Cartesian impedance), the first-order admittance,
  `/franka/desired`. `admittance_mass` > 0 now selects the admittance, otherwise the plain
  position loop; `admittance_damping` default 50 N s/m.
- docs/09: contact handling with the second-order admittance, lab results.
- franka_teleop: on clutch release the second-order admittance stops without its spring
  (stiffness 0), so the robot glides to rest instead of overshooting the release point and
  coming back (lab 2026-12-01, adm7_1607: 3-6 mm bounce on releases above 0.08 m/s).
### Added
- Second-order admittance and pp damping (2026-12-01, tested in the lab in adm4-adm8), after the
  literature check (Omarali et al. TAROS 2019, Touch -> Panda velocity interface with a
  damping term and jerk limits; Pagliara et al. CASE 2024 / 2025, admittance M-D-K and a
  stiffness + damping force on the Touch). `franka_teleop` `admittance_mass` > 0:
  `M a + D v + K (x_r - target) = f_env` (implicit integration, acceleration and jerk limited),
  damping raised from `admittance_damping` to `admittance_contact_damping` in contact.
  `touch_to_franka` `pp_damping`: Touch force `K e + D de/dt`. Offline simulation with the
  bin stiffness fitted on adm1 (~3000 N/m): steady 11 N, no oscillation up to 6000 N/m;
  impact peaks grow with approach speed (sim 16 N at 5 cm/s, 30 N at 15 cm/s).
- Admittance in velocity mode (2026-11-30, `admittance_damping` > 0, untested): the robot
  yields along the measured contact force; virtual stiffness = damping x position_gain, force
  bounded via `impedance_max_offset`. Reason: lab 2026-11-30 (imp6a) the libfranka internal
  Cartesian impedance left the robot rigid (about 12000 N/m measured with K = 200);
  `/franka/desired` (O_T_EE_d) published for that diagnosis.
- Stylus buttons (2026-11-30): found in the USB report with `tools/usb/button_sniffer.py`
  (bit 0 of bytes 23 and 25); `touch_raw_driver` publishes `/touch/buttons` (sensor_msgs/Joy).
  `touch_to_franka` (`buttons_enabled`): hold button 1 = clutch, press button 2 = toggle the
  gripper on `/franka/gripper`; `franka_teleop` (`gripper_enabled`) drives the Franka Hand with
  franky (grasp with `gripper_force`, open). Lab 2026-11-30: 4 pick and place cycles
  succeeded. See [docs/08_pick_and_place.md](docs/08_pick_and_place.md).
- Lower teleoperation lag (lab 2026-11-24): `franka_teleop` gain 15, 0.5 m/s, dynamics 0.15,
  50 Hz, new `max_accel` ramp: lag 0.33 s -> 0.07 s. Optional workspace axes, `min_height`,
  optional `control_mode: position`; `touch_to_franka` position-position coupling
  (`pp_enabled`). See [docs/07_low_latency.md](docs/07_low_latency.md).
- `franka_teleop`: contact force limit (`contact_force_limit`, 10 N): no motion further into a
  contact above the limit. Lab 2026-11-20: a rigid contact reached 30 N in 0.5 s (collision
  reflex); with the limit, 3 contacts on a covered cube stayed at about 10 N, no reflex.
- `franka_teleop`: back-off above the contact force limit (`contact_backoff_gain`
  0.5 mm/s per N) and hysteresis (`contact_release_margin` 3 N). Lab 2026-11-20, stylus held
  2–3 cm below the contact: without them the force rose to 14.7 N; with back-off only, 1 Hz
  stop/go with 16 N peaks; with both, 9–10.6 N steady (max 12.1 N at impact), no reflex.
- Force-mode calibration with a kitchen scale (`tools/calibration/force_calibration.py`,
  up/down force sequence to cancel the joint friction): `force_gain` 6780 command/N m
  (was 2000, estimated); maximum force about 0.7 N. Defaults of walls and force feedback
  converted to real newtons. See [docs/calibration.md](docs/calibration.md).
- Package `franka_teleop`: keyboard velocity teleoperation of the Franka Research 3 through
  franky (short Cartesian velocity motions, starts disabled, 2 cm/s limit, ±10 cm workspace
  box, command timeout, `/franka/recover` service, keys in the operator frame via
  `operator_yaw_deg`, optional `go_home` to the Franka ready pose). Tested in franky-sim with
  ROS 2 Jazzy and on the real FR3 in the lab (ROS 2 Humble, franky 1.1.1);
  see [docs/04_franka_teleoperation.md](docs/04_franka_teleoperation.md).
- `franka_teleop`: node `touch_to_franka` (Touch stylus position -> Franka target, scale,
  clutch) and position input `/franka/target` in `franka_teleop` (proportional loop, target
  clipped to the workspace box); launch file `touch_to_franka.launch.py`. Tested on the real
  FR3 in the lab (2026-11-17): the robot follows the stylus, lag ~0.33 s and mean error
  8 mm at 5 cm/s; see [docs/05_touch_to_franka.md](docs/05_touch_to_franka.md).
- Touch driver and keyboard teleoperation running on the lab PC (ROS 2 Humble, pyusb with
  `pip --user`, udev rule by the tutor); `/touch/pose` at 100 Hz.
- Force feedback Franka -> Touch (lab, 2026-11-17 and 2026-11-19); see
  [docs/06_force_feedback.md](docs/06_force_feedback.md):
  - `touch_raw_driver`: `force` mode, Cartesian force from `/touch/force` rendered with the
    Jacobian transpose (`force.py`), with force limit, timeout, slew limit and damping;
    `/touch/force_rendered`. Directions verified on the device.
  - `franka_teleop`: `/franka/wrench_ext` (O_F_ext_hat_K, 100 Hz) and `/franka/workspace_centre`.
  - `touch_to_franka`: virtual walls at the workspace box (`walls_enabled`, `fake_franka` for
    Touch-only tests) and FR3 external force on the Touch (`force_feedback_enabled`: bias at
    engage, sign, low-pass, dead zone, gain).
- `tools/analysis/touch_franka_bag_report.py`: lag, error and speed from a Touch -> Franka
  rosbag (reads the sqlite3 bag without ROS), optional plot.
### Found
- Starting far from the base (0.63 m) the FR3 rejected commands near the box corner
  ("cannot start at singular pose"); starting from the ready pose avoids it.
- Lab PC booted with the generic kernel: franky refuses to run ("Running kernel does not have
  realtime capabilities"); boot the `6.8.0-rt8` kernel.
- With max_speed 2 cm/s the robot speed saturates during Touch teleoperation (lag ~1.2-1.5 s);
  5 cm/s works better.
- O_F_ext_hat_K is the force the robot applies to the environment (pushing down gives +Fz) and
  changes by several newtons with the pose and during motion, without contact: a 2 N dead zone
  was needed. Pushing the robot by hand above 30 N triggers the collision reflex.
- A force-feedback episode oscillated (about 1 Hz) without Touch damping; with 3 N s/m damping
  and the 2 N dead zone no sustained oscillation was seen.

## [0.3.0] - 2026-10-28 - Keyboard teleoperation and GUI (validated by the tutor)
### Added
- Package `touch_teleop`: node `twist_to_target` that turns velocity commands
  (`geometry_msgs/Twist`, e.g. from `teleop_twist_keyboard`) into a continuously moving
  Cartesian target, with workspace box, lead limit and command timeout.
- Launch file with driver, velocity bridge, `world → touch_base` transform, dashboard
  and optional RViz; RViz configuration (stylus position, teleop target, workspace box).
- `touch_dashboard`: control panel (position read-out, motors/mode buttons, speed) with
  arrow-key teleoperation that stops exactly on key release.
- 3D view in RViz: model of the Touch (omni_description URDF) driven in real time through
  `touch_model_bridge` and `robot_state_publisher`, operator viewpoint, target and workspace.
- `touch_raw_driver`: gimbal angles (stylus orientation sensors) in `/touch/joint_states`.
### Changed
- `touch_raw_driver`: log messages for incoming targets are throttled (continuous targets).
- `touch_raw_driver`: velocity feedforward and direction-dependent friction compensation;
  tuned defaults (lag from up to 1.2 s down to ~0.1 s).
- Teleoperation workspace top lowered to z = 5 cm (higher up the motors cannot hold the arm).
- Tools: `tools/analysis/teleop_tracking_report.py` (lag, errors, saturation, plot) and
  `tools/calibration/friction_identification.py` (breakaway friction per joint).
### Fixed
- `twist_to_target`: downward drift when moving left/right (lead limit now per commanded
  axis; resync by distance instead of after every pause).
- `touch_raw_driver`: crash when publishing the gimbal angles in `/touch/joint_states`.
- 3D model in RViz: missing TF prefix, and black meshes (normals recomputed at launch).
### Removed
- Files that were never used to obtain results: `tools/usb/raw_state_monitor.py`,
  `tools/calibration/Makefile`, unit test stub, `docs/repository_workflow.md`,
  `docs/media/README.md`, and the legacy gravity-model format in the driver.

## [0.2.0] - 2026-10 - Deliverable 2: commanding the Touch from ROS 2
### Added
- `touch_raw_driver`: ROS 2 driver that commands the Touch motors directly over USB
  (reverse-engineered HID protocol), bypassing OpenHaptics.
- Joint-space PID control with speed-limited reference, saturation and safe shutdown.
- Kinematic model identified against OpenHaptics (read-only): `/touch/pose` in metres
  and Cartesian targets on `/touch/target` (analytic inverse kinematics).
- Physical gravity-compensation model, `float` mode, thermal protection with
  hysteresis and integral anti-windup.
- Tools: USB motor tests, motor/encoder characterisation, kinematic and gravity
  calibration.
### Found
- On Ubuntu 24.04 the 3D Systems Linux library always sends zero motor current
  (verified with usbmon), with both driver versions 2024.09.19 and 2025.12.10.

## [0.1.0] - 2026-09 - Deliverable 1: reading the Touch pose in ROS 2
### Added
- Setup of TouchDriver + OpenHaptics 3.4 on Ubuntu 24.04 / ROS 2 Jazzy.
- Geomagic_Touch_ROS2 driver (third party) with a fix of the publishing timer
  (from ~18 kHz to the intended 1 kHz).
- Verification of units and axes of `/phantom/pose`.
