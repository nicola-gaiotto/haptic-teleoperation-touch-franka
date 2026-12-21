# Step 8 — Stylus buttons: clutch and gripper (pick and place)

**Status (lab, 2026-11-30):** the two stylus buttons work as clutch and gripper; four pick
and place cycles succeeded (objects grasped and moved), confirmed by the operator.

## Buttons in the USB report

The Touch reports its buttons in the 0x0B state packet, which the driver did not decode.
`tools/usb/button_sniffer.py` sends zero current, records the reports and prints every byte
that was constant during a 5 s baseline and changes later. On the lab Touch (3 presses each):

| Button | Byte | Bit |
|---|---|---|
| 1 (dark, nearer the gimbal) | 23 | 0 |
| 2 (light grey, nearer the tip) | 25 | 0 |

No other byte outside the encoders changed. `touch_raw_driver` now publishes
`/touch/buttons` (sensor_msgs/Joy, `buttons = [button 1, button 2]`).

## Mapping

- **Button 1 = clutch, hold to move.** Pressing engages the clutch (same as
  `/touch_to_franka/clutch` true); releasing stops the robot. The robot therefore stops as
  soon as the operator lets go of the stylus (dead-man behaviour).
- **Button 2 = gripper toggle.** Each press publishes `/franka/gripper` (true = close,
  false = open). `franka_teleop` grasps with `franky.Gripper.grasp_async` (target width 0,
  outer tolerance 0.1 m, so any object narrower than the opening is accepted, force
  `gripper_force` 20 N) or opens with `open_async`.

Two buttons cannot give clutch, open and close separately; a toggle keeps the clutch. The
Touch→Franka papers read for the literature comparison do not describe their button mapping.

Parameters: `touch_to_franka` `buttons_enabled`, `clutch_button`, `gripper_button`;
`franka_teleop` `gripper_enabled`, `gripper_speed`, `gripper_force`, `gripper_epsilon_outer`.
All off by default.

## Results (bag pick1_1642, 2026-11-30)

Settings: gain 8 1/s, 0.2 m/s, dynamics 0.15, rate 50 Hz, box ±15/20/15 cm, contact limit
10 N, position-position coupling 30 N/m with 1 cm dead zone, `rms_limit` 750.

- 685 s recording, `/franka/pose` without gaps.
- 42 clutch holds (1–17 s each); 10 gripper commands, alternating close/open, one per press:
  one test without object and 4 pick and place cycles (210–247 s, 277–300 s, 505–549 s,
  583–614 s).
- Tracking error while engaged: mean 2–17 mm per hold, speed up to 0.21 m/s.
- Largest change of the external force estimate: 13 N, while pressing an object onto the
  table just before opening the gripper (contact limit 10 N).
- Between 75 and 195 s the robot repeatedly reached z = 0.337 m, the floor of the box
  (centre 0.487 m − 0.15 m).
