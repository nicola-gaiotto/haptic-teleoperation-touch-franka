# Haptic Teleoperation: 3D Systems Touch ↔ ROS 2 ↔ Franka Research 3

![ROS 2 Humble | Jazzy](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)
![Status](https://img.shields.io/badge/status-working%20in%20the%20lab-brightgreen)

Bilateral haptic teleoperation between a **3D Systems Touch** haptic device and a
**Franka Research 3** (FR3) robot arm with gripper, built on **ROS 2**. The operator moves the
stylus, the robot follows; when the robot touches an object, the operator feels it on the
stylus. The stylus buttons work as clutch and gripper toggle, so a pick-and-place task can be
done with the Touch alone.

Special assignment (10 ECTS) at **Aalto University**, supervised by Prof. Shankar Deka.

| Pick and place by teleoperation | Robot pushed by hand, the stylus follows |
|---|---|
| ![Pick and place of a cloth with the Touch](docs/media/demo_pick_and_place.gif) | ![The robot is pushed by hand and the free stylus follows it](docs/media/demo_hand_push.gif) |
| Button 1 held: the robot follows the stylus. Button 2: the gripper closes, then opens. | Clutch latched with a double click: the coupling pulls the free stylus along with the robot. |

<sub>Both clips at 2× speed.</sub>

<!-- VIDEO: on github.com, edit this README and drag a full-length video onto this line.
     GitHub uploads it and inserts a link that plays inline. -->

> **Highlight.** On Ubuntu 24.04 the vendor's Linux library reads the device correctly
> but always sends **zero current** to the motors. By capturing the USB traffic I located
> the problem, decoded the device's USB protocol and wrote a **ROS 2 driver that commands
> the motors directly over USB**, with its own kinematic model, gravity compensation and
> safety layer. See [Deliverable 2](docs/02_deliverable2_motor_control.md).

## Hardware

<p>
  <img src="docs/media/setup_lab.jpg" alt="The FR3 with the Franka Hand and the Touch on the same table" width="38%">
  <img src="docs/media/touch_labelled.jpg" alt="The Touch and the two stylus buttons" width="60%">
</p>

The FR3 with the Franka Hand and, on the same table, the Touch. Button 1 (the dark one) is
the clutch, button 2 opens and closes the gripper.

## Results (lab, December 2026)

| | |
|---|---|
| Delay robot vs stylus | 60–70 ms on all three axes |
| Tracking error in free motion | 5.2 mm RMS at up to 0.20 m/s (9.0 mm at up to 0.27 m/s) |
| Contact with a bin / a rigid cube | steady at 10–13 N, no oscillation |
| Force felt on the stylus | up to about 1.3 N (1.5 N commanded) |
| Demo run | 255 s with tracking, clutch and pick and place, no robot fault |
| Pick and place | a cloth from the table and a 0.5 kg bag |
| Added delay, 0–500 ms each way | stable in normal use; robot lag = added delay + 40–50 ms ([details](docs/10_final_system.md#time-delay-2026-12-15-to-2026-12-18)) |

![Tracking of the stylus by the FR3](docs/media/final_A_tracking_timeseries.png)

Details, configuration and the speed–smoothness trade-off:
[docs/10_final_system.md](docs/10_final_system.md).

## Architecture

```mermaid
flowchart LR
    subgraph Touch["3D Systems Touch"]
        ST["stylus<br/>6 encoders, 3 motors, 2 buttons"]
    end
    TD["touch_raw_driver<br/>USB driver, 100 Hz"]
    TF["touch_to_franka<br/>clutch, mapping,<br/>Touch force K e + D de/dt"]
    FT["franka_teleop<br/>second-order admittance,<br/>50 Hz"]
    FR["Franka Research 3<br/>+ Franka Hand"]

    ST <-- "USB HID" --> TD
    TD -- "/touch/pose, /touch/buttons" --> TF
    TF -- "/touch/force" --> TD
    TF -- "/franka/target, /franka/gripper" --> FT
    FT -- "/franka/pose, /franka/status" --> TF
    FT <-- "franky (FCI)" --> FR
```

- **Robot side:** a reference follows `M a + D v + K (x_r − x_target) = f_ext` (Pagliara et
  al. 2024), with `f_ext` estimated by the FR3 from its joint torques; the damping rises in
  contact, so rigid objects are touched without bouncing.
- **Touch side:** the force on the stylus is a spring-damper on the robot–stylus position
  error (position-position coupling, Hokayem and Spong 2006).

## Project status

| Step | Description | Status |
|---|---|---|
| [1](docs/01_deliverable1_pose_reading.md) | Read the Touch pose in ROS 2 (third-party driver, timer fix) | ✅ Done |
| [2](docs/02_deliverable2_motor_control.md) | Own USB driver: motors, kinematics, gravity compensation | ✅ Done |
| [3](docs/03_keyboard_teleoperation.md) | Keyboard teleoperation of the Touch, control panel, RViz view | ✅ Done |
| [4](docs/04_franka_teleoperation.md) | Keyboard teleoperation of the FR3 through franky | ✅ Done (lab) |
| [5](docs/05_touch_to_franka.md) | Touch → FR3 position teleoperation with clutch | ✅ Done (lab) |
| [6](docs/06_force_feedback.md) | Force feedback FR3 → Touch, force calibration | ✅ Done (lab) |
| [7](docs/07_low_latency.md) | Lag from 1.5 s to 0.07 s, position-position coupling | ✅ Done (lab) |
| [8](docs/08_pick_and_place.md) | Stylus buttons: clutch and gripper, pick and place | ✅ Done (lab) |
| [9](docs/09_admittance_contact.md) | Stable rigid contact with an admittance on the robot | ✅ Done (lab) |
| [10](docs/10_final_system.md) | Final configuration, measurements, demo | ✅ Done (lab) |
| – | Stylus orientation → 6-DOF teleoperation | not planned in this project |

Docs 01–09 are the development log, in the order the work was done: each one records the
tests, the measured results and the decisions of that step. Detailed history:
[CHANGELOG.md](CHANGELOG.md).

## Repository structure

```
haptic-teleoperation-touch-franka/
├── README.md
├── CHANGELOG.md
├── docs/                     ← one page per step (00 setup, 01–10), protocol, calibration, safety
│   └── media/                ← figures used in the docs
├── ros2/
│   ├── touch_raw_driver/     ← Touch driver over USB (pose, buttons, force mode)
│   ├── touch_teleop/         ← keyboard teleoperation of the Touch, control panel, RViz
│   └── franka_teleop/        ← FR3 node (franky, admittance) and touch_to_franka
│       └── config/teleop_final.yaml   ← final configuration of all three nodes
├── tools/
│   ├── usb/                  ← direct USB tests of the motors, button sniffer
│   ├── calibration/          ← kinematic, gravity, friction and force calibration
│   ├── analysis/             ← tracking reports and figures from rosbags
│   ├── monitoring/           ← pose monitor used in Deliverable 1
│   └── lab/                  ← start_session.sh: opens the five terminals on the lab PC
├── report/                   ← project report and user manual (LaTeX; PDF built by GitHub Actions)
├── calibration/              ← calibration results of my device (JSON)
├── data/                     ← USB captures of the zero-current problem, kinematics log
└── third_party/              ← patch for the Deliverable 1 driver (not copied)
```

## Running it

**Full system (lab PC with the FR3):** five terminals, all parameters from
[`teleop_final.yaml`](ros2/franka_teleop/config/teleop_final.yaml). Commands and lab PC
setup: [docs/10_final_system.md](docs/10_final_system.md#running-it-lab-pc).

**Touch only (any Ubuntu PC with ROS 2):**

```bash
# Dependencies
sudo apt install python3-usb python3-numpy python3-tk ros-$ROS_DISTRO-teleop-twist-keyboard ros-$ROS_DISTRO-xacro

# Clone into a ROS 2 workspace and build
mkdir -p ~/geomagic_ws/src && cd ~/geomagic_ws/src
git clone https://github.com/nicola-gaiotto/haptic-teleoperation-touch-franka.git
cd ~/geomagic_ws
colcon build --symlink-install --packages-select touch_raw_driver touch_teleop
source install/setup.bash

# Calibration files (device specific, see docs/calibration.md)
mkdir -p ~/.touch_raw_driver
cp src/haptic-teleoperation-touch-franka/calibration/*.json ~/.touch_raw_driver/

# Driver (stylus in the inkwell, nothing else using the Touch)
ros2 launch touch_raw_driver touch_raw_driver.launch.py
```

In a second terminal:

```bash
source ~/geomagic_ws/install/setup.bash
ros2 topic echo /touch/pose --field pose.position          # stylus position [m]
ros2 topic pub --once -w 1 /touch/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /touch/target geometry_msgs/msg/Point "{x: 0.05, y: 0.0, z: 0.0}"
ros2 topic pub --once -w 1 /touch/enable std_msgs/msg/Bool "{data: false}"   # hold the stylus: it drops
```

**Unit tests (no ROS, no hardware):** `cd ros2/franka_teleop && python3 -m pytest -q test`, and
the same in `ros2/touch_raw_driver`. GitHub runs them on every push (workflow *Unit tests*).

Keyboard teleoperation of the Touch: `ros2 launch touch_teleop teleop.launch.py`
([details](docs/03_keyboard_teleoperation.md)). It opens RViz with a model of the Touch and a
small control panel:

![RViz model of the Touch and the control panel](docs/media/touch_gui.jpg)

Development PC setup (Ubuntu 24.04, ROS 2 Jazzy, OpenHaptics):
[docs/00_setup.md](docs/00_setup.md).

## ROS 2 interface

`touch_raw_driver`, frame `touch_base` (x right, y away from the operator, z up, metres):

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/touch/pose` | `geometry_msgs/PoseStamped` | out | stylus attachment point [m] (position only) |
| `/touch/buttons` | `sensor_msgs/Joy` | out | stylus buttons 1 and 2 |
| `/touch/joint_states` | `sensor_msgs/JointState` | out | arm joint angles [rad] |
| `/touch/encoders`, `/touch/joint_counts` | `std_msgs/Int32MultiArray` | out | raw encoder counts |
| `/touch/motor_cmd` | `std_msgs/Int32MultiArray` | out | command sent to the 3 motors |
| `/touch/force_rendered` | `geometry_msgs/Vector3Stamped` | out | force actually rendered (after limits) |
| `/touch/enable` | `std_msgs/Bool` | in | motors on / off (starts **off**) |
| `/touch/mode` | `std_msgs/String` | in | `position`, `float` (gravity compensation only) or `force` |
| `/touch/target` | `geometry_msgs/Point` | in | Cartesian target [m], `position` mode |
| `/touch/force` | `geometry_msgs/Vector3Stamped` | in | force [N] at the stylus, `force` mode |

`franka_teleop` and `touch_to_franka`: see [ros2/franka_teleop/README.md](ros2/franka_teleop/README.md).

## Documentation

| Document | Content |
|---|---|
| [Report](report/) | Project report and user manual: PDF attached to the [latest release](https://github.com/nicola-gaiotto/haptic-teleoperation-touch-franka/releases/latest), LaTeX source in report/ (also built by the *Build report PDF* workflow) |
| [Final system](docs/10_final_system.md) | How it works, final configuration, how to run it, results, future work |
| [Setup](docs/00_setup.md) | Development PC: Ubuntu 24.04, ROS 2 Jazzy, 3D Systems software, udev |
| Steps [01](docs/01_deliverable1_pose_reading.md)–[09](docs/09_admittance_contact.md) | Development log (see the status table) |
| [USB protocol](docs/usb_protocol.md) | Reports, endpoints, encoders, motor commands, buttons |
| [Calibration](docs/calibration.md) | Kinematic, gravity, friction and force (command ↔ newton) calibration |
| [Safety](docs/safety.md) | Limits, emergency stop, thermal protection |
| [References](docs/references.md) | Papers, third-party code and libraries |

## Credits and disclaimer

- The robot is driven with [franky](https://github.com/TimSchneider42/franky); Deliverable 1
  uses [tstoyanov/Geomagic_Touch_ROS2](https://github.com/tstoyanov/Geomagic_Touch_ROS2)
  (only my patch is included). Full list: [docs/references.md](docs/references.md).
- 3D Systems OpenHaptics and the Touch Device Driver are proprietary and **not included**.
- The USB protocol was decoded on my own device for interoperability, by observing the
  traffic of the official software. It is **not official documentation**, may not apply
  to other devices or firmware versions, and is used at your own risk. This project is
  not affiliated with 3D Systems.

## Author

**Nicola Gaiotto**, M.Sc. Autonomous Systems and Intelligent Robots (EIT Digital,
University of Bologna → Aalto University).
GitHub: [nicola-gaiotto](https://github.com/nicola-gaiotto)
