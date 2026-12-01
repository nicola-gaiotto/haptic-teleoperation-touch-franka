# Haptic Teleoperation: 3D Systems Touch ↔ ROS 2 ↔ Franka Panda

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)
![Status](https://img.shields.io/badge/status-in%20progress-orange)

Bilateral haptic teleoperation between a **3D Systems Touch** haptic device and a
**Franka Emika Panda** robot, with **ROS 2** at the centre of the architecture.
The final goal is a teleoperated pick-and-place task with haptic feedback.

Special assignment (10 ECTS) at **Aalto University**, supervised by Prof. Shankar Deka.

> **Highlight.** On Ubuntu 24.04 the vendor's Linux library reads the device correctly
> but always sends **zero current** to the motors. By capturing the USB traffic I located
> the problem, decoded the device's USB protocol and wrote a **ROS 2 driver that commands
> the motors directly over USB**, with its own kinematic model, gravity compensation and
> safety layer. See [Deliverable 2](docs/02_deliverable2_motor_control.md).

## Demo

Keyboard teleoperation of the Touch from the control panel, with the RViz 3D view of the
device (validated by the tutor, October 2026).

<!-- VIDEO: on github.com, edit this README and drag the video file onto this line.
     GitHub uploads it and inserts a link that plays inline. -->

---

## Project status

| Milestone | Description | Status |
|---|---|---|
| Deliverable 1 | Read the Touch pose in ROS 2 | ✅ Done |
| Deliverable 2 | Command the Touch from ROS 2 (move the stylus to a published target) | ✅ Done |
| Gravity compensation | Arm holds itself up (partial, motor thermal limits) | 🔄 In progress |
| Keyboard teleoperation and GUI | Move the Touch continuously with the keyboard (`teleop_twist_keyboard` or arrow keys), control panel and RViz 3D view; ~0.1 s lag | ✅ Done |
| Stylus orientation | Full 6-DOF pose from the gimbal encoders | ⏳ Planned |
| Franka keyboard teleoperation | ROS 2 node driving the FR3 through franky (`franka_teleop`) | ✅ Done (lab, Nov 2026) |
| Touch → Franka | Stylus position drives the FR3 (clutch, scale 1, up to 5 cm/s) | ✅ Done (lab, Nov 2026) |
| Force feedback | Franka → Touch (virtual walls, then contact forces) | ⏳ Planned |
| Pick and place | Teleoperated task with haptic feedback | ⏳ Planned |

Detailed history: [CHANGELOG.md](CHANGELOG.md).

---

## Architecture

```mermaid
flowchart LR
    subgraph Touch["3D Systems Touch (USB HID)"]
        ENC["6 encoders<br/>(3 arm + 3 gimbal)"]
        MOT["3 motors<br/>(arm joints)"]
    end

    subgraph Driver["touch_raw_driver (ROS 2 node)"]
        USB["USB layer<br/>report 10 / report 11"]
        CTRL["Joint control<br/>PID + gravity + safety"]
        KIN["Kinematics<br/>encoders ↔ angles ↔ xyz"]
        IF["ROS 2 interface"]
    end

    ENC -- "report 11" --> USB
    USB -- "report 10" --> MOT
    USB <--> CTRL
    CTRL <--> KIN
    KIN <--> IF

    IF -- "/touch/pose<br/>/touch/joint_states" --> OUT(("ROS 2"))
    OUT -- "/touch/target<br/>/touch/enable<br/>/touch/mode" --> IF
    OUT <-. "future: bridge node" .-> FR["Franka Panda"]
```

The Touch measures 6 degrees of freedom but actuates only 3: the motors push the point
where the stylus is attached (x, y, z); the stylus orientation is only measured.

---

## Repository structure

```
haptic-teleoperation-touch-franka/
├── README.md                    ← this page
├── CHANGELOG.md                 ← milestones, updated as the project advances
├── LICENSE
├── docs/                        ← documentation
│   ├── 00_setup.md              ← system setup (Ubuntu, ROS 2, 3D Systems software)
│   ├── 01_deliverable1_pose_reading.md
│   ├── 02_deliverable2_motor_control.md
│   ├── 03_keyboard_teleoperation.md
│   ├── 04_franka_teleoperation.md
│   ├── 05_touch_to_franka.md
│   ├── 06_force_feedback.md
│   ├── usb_protocol.md          ← decoded USB protocol of the Touch
│   ├── calibration.md           ← kinematic, gravity and friction calibration
│   ├── safety.md
│   └── references.md            ← third-party code, papers, credits
├── ros2/
│   ├── touch_raw_driver/        ← ROS 2 package (ament_python): the driver
│   ├── touch_teleop/            ← keyboard teleoperation, control panel, 3D view (RViz)
│   └── franka_teleop/           ← keyboard teleoperation of the Franka FR3 (franky)
├── third_party/
│   └── geomagic_touch_ros2/     ← how to get the Deliverable 1 driver + my patch
├── tools/
│   ├── usb/                     ← direct USB tests of the motors
│   ├── calibration/             ← kinematic, gravity and friction calibration
│   ├── analysis/                ← tracking measurement of the teleoperation
│   └── monitoring/              ← pose monitor used in Deliverable 1
├── calibration/                 ← calibration results of my device (JSON)
└── data/                        ← recorded data (USB captures, logs)
```

---

## Quick start

Tested on Ubuntu 24.04 with ROS 2 Jazzy. Full instructions: [docs/00_setup.md](docs/00_setup.md).

```bash
# 1. Dependencies
sudo apt install python3-usb python3-numpy python3-tk ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro

# 2. Clone into a ROS 2 workspace and build
mkdir -p ~/geomagic_ws/src && cd ~/geomagic_ws/src
git clone https://github.com/nicola-gaiotto/haptic-teleoperation-touch-franka.git
cd ~/geomagic_ws
colcon build --symlink-install --packages-select touch_raw_driver touch_teleop
source install/setup.bash

# 3. Calibration files (device specific, see docs/calibration.md)
mkdir -p ~/.touch_raw_driver
cp src/haptic-teleoperation-touch-franka/calibration/*.json ~/.touch_raw_driver/

# 4. Run the driver (stylus in the inkwell, nothing else using the Touch)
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

Keyboard teleoperation ([details](docs/03_keyboard_teleoperation.md)):

```bash
ros2 launch touch_teleop teleop.launch.py      # driver + bridge + control panel + 3D view
# in the control panel: "Motors ON", then arrow keys and W/S; or, in another terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/touch/cmd_vel
```

---

## ROS 2 interface of `touch_raw_driver`

Frame `touch_base`: x to the right, y forward (away from the operator), z up, metres,
origin near the centre of the workspace (same frame as `/phantom/pose` of Deliverable 1).

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/touch/pose` | `geometry_msgs/PoseStamped` | out | stylus attachment point [m]; orientation not yet computed |
| `/touch/joint_states` | `sensor_msgs/JointState` | out | arm joint angles [rad] |
| `/touch/joint_counts` | `std_msgs/Int32MultiArray` | out | raw encoder counts, arm joints |
| `/touch/encoders` | `std_msgs/Int32MultiArray` | out | all 6 raw encoders |
| `/touch/motor_cmd` | `std_msgs/Int32MultiArray` | out | command sent to the 3 motors |
| `/touch/target` | `geometry_msgs/Point` | in | Cartesian target [m] |
| `/touch/joint_target` | `std_msgs/Int32MultiArray` | in | joint target [encoder counts] |
| `/touch/enable` | `std_msgs/Bool` | in | motors on / off (starts **off**) |
| `/touch/mode` | `std_msgs/String` | in | `position` (default), `float` (gravity compensation only) or `force` (float + `/touch/force`) |
| `/touch/force` | `geometry_msgs/Vector3Stamped` | in | force [N] at the stylus tip, `force` mode ([details](docs/06_force_feedback.md)) |
| `/touch/force_rendered` | `geometry_msgs/Vector3Stamped` | out | force actually rendered (after limits) |

Parameters: [ros2/touch_raw_driver/config/touch_raw_driver.yaml](ros2/touch_raw_driver/config/touch_raw_driver.yaml).

---

## Documentation

| Document | Content |
|---|---|
| [Setup](docs/00_setup.md) | Ubuntu 24.04, ROS 2 Jazzy, 3D Systems driver and OpenHaptics, udev, locale |
| [Deliverable 1](docs/01_deliverable1_pose_reading.md) | Reading the pose with the third-party driver; timer fix; frame verification |
| [Deliverable 2](docs/02_deliverable2_motor_control.md) | Diagnosis of the zero-force problem and the direct-USB driver |
| [Keyboard teleoperation](docs/03_keyboard_teleoperation.md) | Continuous teleoperation with the keyboard, control panel, RViz 3D view, tuning results |
| [Franka teleoperation](docs/04_franka_teleoperation.md) | Keyboard teleoperation of the FR3 through franky, safety layer, simulation results |
| [Touch → Franka](docs/05_touch_to_franka.md) | Position teleoperation of the FR3 with the Touch (clutch), lab PC setup, tracking results |
| [Force feedback](docs/06_force_feedback.md) | Force mode of the Touch, virtual walls, FR3 external force on the Touch, lab results |
| [Low latency](docs/07_low_latency.md) | Teleoperation lag from 1.5 s to 0.07 s, position-position coupling, Touch force limits |
| [Pick and place](docs/08_pick_and_place.md) | Stylus buttons as clutch and gripper toggle, pick and place results |
| [Admittance](docs/09_admittance_contact.md) | Stable rigid contact with a second-order admittance, approaches tried, lab results |
| [USB protocol](docs/usb_protocol.md) | Reports, endpoints, encoders and motor commands |
| [Calibration](docs/calibration.md) | Kinematic, gravity, friction and force (command ↔ newton) calibration |
| [Safety](docs/safety.md) | Limits, emergency stop, thermal protection |
| [References](docs/references.md) | Third-party code, papers and credits |

---

## Roadmap

1. ~~Bridge node Touch → Franka (workspace scaling, frames, clutch)~~: done in the lab,
   see [docs/05_touch_to_franka.md](docs/05_touch_to_franka.md).
2. Stylus orientation from the gimbal encoders → full 6-DOF pose.
3. ~~Force feedback: render the Franka contact forces~~: working in the lab (virtual walls and
   FR3 external force), see [docs/06_force_feedback.md](docs/06_force_feedback.md).
   Motor command ↔ newton calibrated with a kitchen scale (max ≈ 0.7 N).
4. Teleoperated pick-and-place with haptic feedback.

---

## Credits and disclaimer

- Deliverable 1 uses the third-party driver
  [tstoyanov/Geomagic_Touch_ROS2](https://github.com/tstoyanov/Geomagic_Touch_ROS2);
  only my patch is included here. Full list of references: [docs/references.md](docs/references.md).
- 3D Systems OpenHaptics and the Touch Device Driver are proprietary and **not included**.
- The USB protocol was decoded on my own device for interoperability, by observing the
  traffic of the official software. It is **not official documentation**, may not apply
  to other devices or firmware versions, and is used at your own risk. This project is
  not affiliated with 3D Systems.

## Author

**Nicola Gaiotto** — M.Sc. Autonomous Systems and Intelligent Robots (EIT Digital,
University of Bologna → Aalto University).
GitHub: [nicola-gaiotto](https://github.com/nicola-gaiotto)
<!-- LinkedIn: add your profile link here -->
