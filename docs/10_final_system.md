# Step 10 — Final system and results

**Status (lab, 2026-12-07):** bilateral teleoperation of the FR3 with the Touch works end to
end: the robot follows the stylus with about 60–70 ms of delay, contacts with a bin and a
rigid cube are stable, the operator feels the contact on the stylus (1.5 N commanded, about 1.3 N measured), the
stylus buttons work as clutch and gripper toggle, and pushing the robot by hand moves the
stylus. The demo video was recorded with this configuration (255 s, no robot fault).

## How it works

```
Touch --/touch/pose--> touch_to_franka --/franka/target--> franka_teleop --franky--> FR3
  ^                          |   ^                              |
  +-------/touch/force-------+   +-----------/franka/pose-------+
```

- **Robot side (`franka_teleop`, 50 Hz).** A second-order admittance gives a reference
  `x_r` that follows `M a + D v + K (x_r − x_target) = f_ext`, where `f_ext` is the external
  force estimated by the FR3 from its joint torque sensors (no wrist F/T sensor). The robot
  tracks `x_r` with franky Cartesian velocity motions. In free motion the stylus velocity is
  fed forward (`D v_target`), so the robot does not lag by `D/K`. When a contact force is
  detected the damping rises from 50 to 2000 N s/m, which keeps contact with rigid objects
  stable. Details and the approaches that did not work: [docs/09](09_admittance_contact.md).
- **Touch side (`touch_to_franka`, 100 Hz).** The force on the stylus is a spring-damper on
  the robot–stylus position error, `F = K e + D de/dt` (K 100 N/m, D 1.5 N s/m, 3 mm dead
  band, at most 1.5 N). In contact the robot stops while the stylus moves on, so the operator
  feels the object; when the robot is pushed by hand the stylus is pulled along.
- **Buttons.** Button 1 (the dark one, nearer the gimbal) held = clutch: the robot moves only
  while it is held, so the stylus can be repositioned. A quick double click latches the clutch
  with the stylus free (hand-push demo); the next press releases it. Button 2 (light grey)
  opens and closes the gripper. The clutch is also released automatically when the robot
  reports an error.

The scheme follows Pagliara et al. (admittance on the robot, impedance on the position error
for the master device), with the joint-torque force estimate in place of their wrist F/T
sensor; see [references](references.md).

## Final configuration

All values are in [`teleop_final.yaml`](../ros2/franka_teleop/config/teleop_final.yaml), an
overlay loaded after each node's own parameter file. The main ones:

| Node | Parameter | Value | Why (recording) |
|---|---|---|---|
| franka_teleop | `admittance_mass`, `admittance_stiffness`, `admittance_damping` | 3 kg, 400 N/m, 50 N s/m | free-motion feel and contact bound (adm6, 2026-12-01) |
| franka_teleop | `admittance_contact_damping` | 2000 N s/m | 300 bounced on the rigid cube with peaks of about 30 N and triggered a reflex (tforce2_1152); 2000: steady 10–13 N (cube1_1205) |
| franka_teleop | `admittance_velocity_ff` | 1.0 | delay 100–150 → 70 ms (speed2) |
| franka_teleop | `admittance_velocity_comp` | [75, 35, 50] N s/m | velocity error of the force estimate (adm4d) |
| franka_teleop | `dynamics_factor`, `rate`, `max_speed`, `max_accel` | 0.15, 50 Hz, 0.5 m/s, 2 m/s² | faster settings caused reflexes (see trade-off below) |
| franka_teleop | `admittance_deadband`, `admittance_deadband_holding` | 5 N, 9 N while an object is held | the weight of a held object reads as an external force (pasta9, below) |
| franka_teleop | `gripper_force` | 60 N | firmer grasp of a cloth (default 20 N; lab 2026-12-14) |
| franka_teleop | `workspace_half_size`, `min_height`, `contact_force_limit` | off | no workspace limit (tutor 2026-11-24; lab 2026-12-14: a cloth is picked from the table) |
| touch_to_franka | `pp_stiffness`, `pp_damping`, `pp_deadband`, `rate` | 100 N/m, 1.5 N s/m, 3 mm, 100 Hz | no stylus tremble (bil3) |
| touch_to_franka / driver | `max_force`, `max_delta`, `rms_limit` | 1.5 N, 1600, 750 | more force in contact (tforce2: 1.5 N commanded; kitchen scale 2026-12-15: about 1.3 N real) |

For the hand-push (bilateral) demo use `admittance_velocity_ff:=0.0` and
`admittance_contact_damping:=300.0`: with 2000 the robot yields only about 1 cm/s to a push,
the force reaches 30 N and the FR3 stops with a Cartesian reflex (cube1).

## Running it (lab PC)

Lab PC: Ubuntu with the PREEMPT_RT kernel, ROS 2 Humble, franky 1.1.1 in the conda
environment `franky_env`, workspace `~/franka_ws` (setup in [docs/05](05_touch_to_franka.md)).
The Touch nodes run with the system Python, `franka_teleop` with the conda Python.
Keep the emergency stop at hand.

Shortcut: `~/franka_ws/src/haptic-teleoperation-touch-franka/tools/lab/start_session.sh` opens
the five terminals below with their titles (add `--record NAME` for a sixth one recording a
bag). Terminal 3 asks before the robot moves to the ready pose; the robot is enabled only by
hand in terminal 5 (the command is in its history: press Up).

```bash
# Terminal 1: Touch driver
conda deactivate
source /opt/ros/humble/setup.bash && source ~/franka_ws/install/setup.bash
CFG=~/franka_ws/install/franka_teleop/share/franka_teleop/config
ros2 run touch_raw_driver touch_raw_driver --ros-args \
  --params-file ~/franka_ws/install/touch_raw_driver/share/touch_raw_driver/config/touch_raw_driver.yaml \
  --params-file $CFG/teleop_final.yaml
```

```bash
# Terminal 2: Touch motors on, force mode
conda deactivate
source /opt/ros/humble/setup.bash && source ~/franka_ws/install/setup.bash
ros2 topic pub --once -w 1 /touch/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /touch/mode std_msgs/msg/String "{data: force}"
```

```bash
# Terminal 3: robot node (goes to the ready pose, then waits disabled)
source /opt/ros/humble/setup.bash
conda activate franky_env && source ~/franka_ws/install/setup.bash
CFG=~/franka_ws/install/franka_teleop/share/franka_teleop/config
python -m franka_teleop.franka_teleop_node --ros-args \
  --params-file $CFG/franka_teleop.yaml --params-file $CFG/teleop_final.yaml \
  -p robot_ip:=172.16.0.2 -p go_home:=true
```

```bash
# Terminal 4: Touch -> robot mapping and Touch force
conda deactivate
source /opt/ros/humble/setup.bash && source ~/franka_ws/install/setup.bash
CFG=~/franka_ws/install/franka_teleop/share/franka_teleop/config
ros2 run franka_teleop touch_to_franka --ros-args \
  --params-file $CFG/touch_to_franka.yaml --params-file $CFG/teleop_final.yaml
```

```bash
# Terminal 5: enable the robot (then hold button 1 to move); disable at the end
conda deactivate
source /opt/ros/humble/setup.bash && source ~/franka_ws/install/setup.bash
ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: false}"
```

Optional recording, for `tools/analysis/final_tracking_figures.py`:

```bash
ros2 bag record -o run_$(date +%H%M) /touch/pose /touch/buttons /franka/target /franka/pose \
  /franka/reference /franka/wrench_ext /touch/force /touch/force_rendered /touch/motor_cmd \
  /touch_to_franka/target_local
```

`/touch_to_franka/target_local` is the target before any injected delay, used by
`tools/analysis/delay_figures.py`.

If `ros2` commands hang after crashes, stop every ROS process and remove the stale Fast DDS
locks: `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`.

If the robot stops with a reflex (`/franka/status` shows `ERROR`, for example
`joint_velocity_discontinuity`), the node has disabled itself and the clutch is released. Call
`ros2 service call /franka/recover std_srvs/srv/Trigger` and enable again; if the robot is far
from the ready pose, restart terminal 3 with `go_home:=true`.

## Results

### Free-motion tracking (video_1709, final configuration)

Free motion only (button held, |F_ext| < 5 N), 33 s in 17 segments, stylus up to 0.20 m/s.
Figures made with
`python3 tools/analysis/final_tracking_figures.py video_1709 docs/media/`.

| Quantity | Value |
|---|---|
| Delay robot vs stylus (x / y / z) | 60 / 60 / 60 ms |
| RMS error (x / y / z) | 2.8 / 3.2 / 3.0 mm |
| 3D error: RMS / 95th percentile / max | 5.2 / 9.6 / 14.3 mm |
| Error vs stylus speed | 43 ms × speed + 1.0 mm |

The same configuration with faster motion (speed2_1632, up to 0.27 m/s, 16.5 s): delay
70 ms, 3D RMS 9.0 mm, 95th percentile 15.6 mm. The error grows with speed, so most of it
comes from the delay.

![Tracking](media/final_A_tracking_timeseries.png)

![Delay and error vs speed](media/final_B_delay_error_vs_speed.png)

![Error distribution](media/final_C_error_hist.png)

### Other measurements (2026-12-07)

Contact forces are the robot's estimate minus its value at enable (no external force sensor).

| Recording | Test | Result (measured) |
|---|---|---|
| speed2_1632 | 36 clutch releases while moving | robot glides 3–8 mm and stops, no reflex |
| speed2_1632 | 3 contacts on a bin | steady 10–11 N, peak 18 N at impact |
| cube1_1205 | 6 contacts on a rigid cube, contact damping 2000 | steady 10–13 N, no bounce |
| tforce2_1152 | same cube, contact damping 300 | bounces at about 3.5 Hz with peaks of about 30 N, collision reflex |
| tforce2_1152 | Touch force in contact | 1.5 N commanded (robot 11–15 N), stable |
| latch1_1144 | double click, 8 hand pushes (13–22 N) | stylus follows 91–99 % of the robot motion |
| bil3_1130 | hand pushes, stylus free | stylus follows 92–97 %, no tremble |
| pasta5_1135 / pasta9_1153 (2026-12-14) | pick and place of a 0.5 kg bag of pasta | see "Heavier objects" below |
| video_1709 | 255 s demo: tracking, 22 clutch presses, pick and place | no robot fault; 4 gripper commands; external force at most 7.9 N |

## Speed versus smoothness

After speed2, more reactive settings were tried to reduce the error further (2026-12-07).
Free-motion numbers, measured as above:

| Recording | Change from the final configuration | Delay | 3D RMS | Robot behaviour |
|---|---|---|---|---|
| speed2_1632 | (final) | 70 ms | 9.0 mm | smooth, no reflex |
| speed1_1601 | `dynamics_factor` 0.25, `max_accel` 3 | 60–80 ms | – | `joint_velocity_discontinuity` reflex 0.1 s after a press from rest |
| speed3_1647 | `rate` 100 Hz, mass 1.5, tracking gain 5, ff filter 0.01 s | 40 ms | 4.8 mm | no reflex in 141 s, but audibly noisier, mostly left–right |
| speed4_1652 | as speed3, tracking gain 3 | – | – | jerky; reflex 0.1 s after a release while moving up at 0.13 m/s |
| speed5_1658 | as speed3 at 50 Hz | – | – | still jerky along x (little motion recorded) |
| speed6_1703 | mass 2.5, tracking gain 4, ff filter 0.015 s | 50–60 ms | 6.7 mm | more vibration above 25 Hz; reflex at 0.14 m/s mid-motion |

Every setting that made the reference react faster also passed more of the stylus and
force-estimate noise to the robot, and three of them ended with a
`cartesian_motion_generator_joint_velocity_discontinuity` reflex. The final configuration
keeps the version that never stopped.

**Hypothesis (not measured directly):** the limit comes from the command interface: a new
franky Cartesian velocity motion is sent from Python every 20 ms, and the larger the change
between two commands, the more likely the FR3 motion generator sees a discontinuity.

### Heavier objects (2026-12-14)

The force estimate has no model of the held object, so its weight appears as an external
force. With a 0.5 kg bag of pasta (pasta9_1153), |F| while carrying was 6.5 N median and
9.5 N at the 95th percentile, above the 5 N dead band 71 % of the time. With the 5 N dead
band the admittance treated this as a contact: contact damping on, the robot slow and jerky
and the stylus pulled back (the operator found it hard to move down). The test was run with
the dead band set to 9 N by hand: above it only 14 % of the time while carrying; tracking error 3.8 mm
median, 7.3 mm p95; Touch force below 0.5 N (p95); placing the bag peaked at 17 N. With an
empty gripper |F| stayed below 5 N 91–96 % of the time, so 5 N remains the default.
`admittance_deadband_holding` (9 N in `teleop_final.yaml`) applies the higher value only
after a successful grasp and returns to 5 N when the gripper opens. The cost while holding:
contact bound about 17 N instead of 13 N. Objects heavier than about 0.7 kg need a higher
value (weight in N plus about 3 N).

## Time delay (2026-12-15 to 2026-12-18)

Requested by the professor (2026-12-14): delays injected in both directions with
`touch_to_franka` `delay_forward` (target to the robot) and `delay_backward` (robot position
used by the stylus force), on top of the delay of the system itself, up to 500 ms each way.
Recordings `dly_FFF_BBB` (forward/backward in ms; up to 200 ms on 2026-12-15, 250–500 ms on
2026-12-17) and `rel_*`. Normal use: stylus held in the hand, free motion with button 1 held
and slow contacts with the bin.

Same delay each way (free motion, 20–40 s per recording):

| Injected each way [ms] | 0 | 25 | 50 | 100 | 150 | 200 | 250 | 350 | 500 |
|---|---|---|---|---|---|---|---|---|---|
| Robot lag behind the stylus [ms] | 40 | 70 | 90 | 140 | 200 | 250 | 300 | 390 | 550 |
| Tracking error, RMS [mm] | 5.0 | 5.9 | 5.4 | 6.0 | 9.6 | 15.1 | 16.3 | 21.7 | 34.8 |
| Drag felt on the stylus, median [N] | 0.22 | 0.53 | 0.52 | 0.70 | 1.25 | 1.5 (limit) | 1.5 | 1.5 | 1.5 |

- The robot lag is the injected forward delay plus 40–50 ms. Here the lag is the time shift
  that best aligns the robot position with the stylus target over the free-motion segments;
  without added delay it gives 40 ms, against the 60 ms of the velocity cross-correlation in
  "Free-motion tracking" above (another recording and another method), so only its growth
  with the delay is compared. The operator feels the delay as a drag on the stylus, which
  depends on the round-trip delay: 100 ms only forward or only backward gives about the same
  drag as 50 ms each way. From 200 ms each way the drag stays
  at the force limit, so the stylus force no longer tells the operator much about the robot.
- Contacts with the bin peak at 9–16 N for every delay (one 22 N peak at 500 ms): the contact
  is handled by the admittance on the robot, which is local and not delayed.
- No oscillation of the stylus or of the robot in normal use at any delay, up to 500 ms each
  way (1 s round trip).

Delay in one direction only (2026-12-15 and 2026-12-18, same protocol):

| Injected forward / backward [ms] | 100 / 0 | 0 / 100 | 250 / 0 | 0 / 250 | 500 / 0 | 0 / 500 |
|---|---|---|---|---|---|---|
| Robot lag behind the stylus [ms] | 140 | 40 | 290 | 40 | 540 | 50 |
| Tracking error, RMS [mm] | 11.2 | 3.0 | 17.3 | 2.8 | 31.1 | 4.0 |
| Drag felt on the stylus, median [N] | 0.77 | 0.60 | 1.30 | 1.10 | 1.5 (limit) | 1.5 (limit) |

- The forward delay (Touch to robot) sets the robot lag and the tracking error; with the
  delay only backward (robot to Touch) the robot follows the stylus as without delay.
- The drag on the stylus grows with either delay, because the stylus force uses the
  difference between the stylus and the (delayed) robot position.
- Contact peaks with the bin were 13–17 N and nothing oscillated in any of these recordings.

![Effect of the delay](media/delay_R1_effect.png)

![Tracking at four delays](media/delay_R2_tracking_example.png)

Video of the teleoperation (2026-12-18, recording `video_dly250`): first without added
delay, then with 250 ms each way; the robot follows the hand about 0.3 s later
([MP4](media/delay_demo_250ms.mp4)).

![Teleoperation with 250 ms delay each way](media/delay_demo_250ms.gif)

![Video frames and positions](media/delay_R3_video.png)

Release test with the free stylus: clutch latched, stylus pushed 5–7 cm by hand and let go,
so that nobody holds it. In normal use the clutch is released before the stylus is let go, so
this does not happen. How much delay the free stylus tolerates depends on the stiffness of the
coupling and on how sharply it is released (delay added robot → Touch only):

| Coupling | Release | Added delay | Result |
|---|---|---|---|
| 100 N/m | gentle (2026-12-15) | 0 ms | 9 releases, all stable |
| 100 N/m | gentle | 25 ms | 2 oscillations (2.6 Hz, 13 cm peak to peak, stylus force saturated), the second followed by a robot reflex |
| 100 N/m | gentle | 50 ms | the same (2.3 Hz, 14 cm peak to peak) |
| 100 N/m, `pp_damping` 3 (instead of 1.5) | gentle | 50 ms | 8 stable, then an oscillation and a reflex |
| 50 N/m | gentle | 50 ms | 15 releases, all stable |
| 100 N/m | sharp, stylus up to 1.8 m/s (2026-12-17) | 0 ms | 4 of 4 oscillate (about 2 Hz) |
| 50 N/m | sharp | 50 ms | stable |
| 50 N/m | sharp | 75 ms and more | oscillations (at 150 ms short bursts that die out by themselves) |

A softer spring lets the free stylus tolerate more delay but halves the force felt for the
same position error: the trade-off between stability and transparency of a position-position
coupling under delay (Lawrence 1993; Hokayem and Spong 2006). More damping helped little. The
robot reflexes in these tests followed the stylus oscillation, which moved the robot back and
forth. The hand holding the stylus adds mass and damping, which is consistent with no
oscillation in normal use (hypothesis, not measured).

Free stylus and robot, 6 s around a gentle release for each delay (same scale): stable without
delay (3 cm peak to peak), 13 cm at 2.6 Hz with 25 ms, 14 cm at 2.3 Hz with 50 ms, 19 cm at
2.1 Hz with 100 ms (from `dly_000_100`, after a hand push on the robot instead of a release),
and stable again (4 cm) with 50 ms and a 50 N/m spring. With more delay the oscillation grows
and slows down.

![Oscillation against the delay](media/delay_R6_oscillation_vs_delay.png)

Figures and numbers: `tools/analysis/delay_figures.py <dir with the dly_* and rel_* bags of the three lab days> <out_dir>`;
video figure: `tools/analysis/delay_video_figure.py <video.mp4> <video_dly250 bag> <out_dir>`.

## Future work

- **Faster tracking.** The robot is commanded from Python at 50 Hz through franky. More
  reactive settings lowered the tracking error to 4.8 mm RMS, but the motion became jerkier and
  some runs ended with a motion-generator reflex (see "Speed versus smoothness"). A controller
  running in C++ at 1 kHz on libfranka (for example through panda-py or the CRISP controllers)
  would allow a true Cartesian impedance and faster tracking. It needs software that is not
  installed on the lab PC, and the project stays on franky as agreed with the tutor.
- **Force sensing.** The contact force is the robot's estimate from its joint torque sensors,
  which drifts by a few newtons with the pose and the velocity (compensated, 5 N dead band). A
  wrist F/T sensor would give an independent measurement and allow a smaller dead band, so
  lower contact forces. Entering a held object as a load in the robot model would remove its
  weight from the estimate; at present the dead band rises to 9 N while the gripper holds an
  object, enough for about 0.5–0.7 kg.
- **Stylus force.** The stylus renders up to about 1.3 N (kitchen scale, 2026-12-15, stylus
  flat on the scale, increasing steps only: 0.7 N → 0.65 N, 1.0 N → 1.05 N, 1.5 N → 1.32 N; at
  0.4 N the joint friction, about 0.15 N, dominates: 0.26 N), against 3.3 N peak in the
  datasheet. The command limit (1600) and the thermal protection were set without a model of
  the motor temperature; such a model would show how much more force is safe. Only the
  vertical direction was calibrated.
- **Orientation.** The gimbal of the stylus is read but not used. Orientation teleoperation
  would use it, with the force feedback still limited to the three arm motors.
- **Delay.** A passivity-based coupling, such as wave variables or time-domain passivity
  (Hokayem and Spong 2006), is the usual way to keep the coupling stable under delay without
  lowering its stiffness.
