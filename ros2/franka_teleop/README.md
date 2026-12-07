# franka_teleop

Keyboard and Touch teleoperation of the Franka Research 3 through [franky](https://github.com/TimSchneider42/franky).
The keyboard (`teleop_twist_keyboard`) publishes `geometry_msgs/Twist` on `/franka/cmd_vel`;
the node turns each command into a short Cartesian velocity motion (linear only, orientation fixed).

## Safety behaviour
- Starts **disabled**: nothing moves until `true` is published on `/franka/enable`.
- Speed limited to `max_speed` (default 2 cm/s); franky dynamics factor 5 %.
- Workspace box of ±10 cm around the pose at enable time (outward motion blocked).
- Each command is a 150 ms motion: if commands stop, the robot stops by itself.
- Any robot error disables the node; recovery only through `/franka/recover`.

## Install
franky is installed with pip in a virtual environment that also sees the ROS 2 packages:
```bash
python3 -m venv --system-site-packages ~/franky_venv
source ~/franky_venv/bin/activate
pip install franky-control franky-sim      # franky-sim only for simulation
```
On the robot PC franky also needs a real-time kernel and the `realtime` group
(see the franky installation guide) and the wheel matching the robot server version.

Build **with the venv activated and through its Python**, so that the node's script runs
with the venv interpreter (otherwise: `ModuleNotFoundError: No module named 'franky'`):
```bash
source ~/franky_venv/bin/activate
cd ~/geomagic_ws && python3 -m colcon build --symlink-install --packages-select franka_teleop
head -1 install/franka_teleop/lib/franka_teleop/franka_teleop   # -> #!.../franky_venv/bin/python3
```

## Run
Terminal 1 (node):
```bash
source ~/franky_venv/bin/activate
source /opt/ros/jazzy/setup.bash && source ~/geomagic_ws/install/setup.bash
ros2 launch franka_teleop franka_teleop.launch.py simulate:=true        # franky-sim
ros2 launch franka_teleop franka_teleop.launch.py robot_ip:=<FCI IP>    # real robot
```
Terminal 2 (enable, keyboard):
```bash
source ~/geomagic_ws/install/setup.bash
ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: true}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/franka/cmd_vel
```
Keys (operator's view, rotated into the base frame by `operator_yaw_deg`, 90° in the lab):
`i`/`,` away/towards, `j`/`l` left/right, `t`/`b` up/down, `k` stop.

| Topic / service | Type | Content |
|---|---|---|
| `/franka/cmd_vel` | `geometry_msgs/Twist` (in) | velocity command, operator frame |
| `/franka/target` | `geometry_msgs/Point` (in) | position target, base frame (from `touch_to_franka`) |
| `/franka/enable` | `std_msgs/Bool` (in) | allow motion (starts disabled) |
| `/franka/pose` | `geometry_msgs/PoseStamped` (out) | end-effector pose in `fr3_link0` |
| `/franka/status` | `std_msgs/String` (out) | `disabled`, `enabled` or `ERROR: ...` |
| `/franka/recover` | `std_srvs/Trigger` | clear robot errors (node must be disabled) |

Parameters: [config/franka_teleop.yaml](config/franka_teleop.yaml).

## Touch -> Franka (position, node `touch_to_franka`)
Status: working on the real FR3 in the lab (2026-11-17), up to 5 cm/s; lab commands and
results in [docs/05_touch_to_franka.md](../../docs/05_touch_to_franka.md).

```
touch_raw_driver --/touch/pose--> touch_to_franka --/franka/target--> franka_teleop --> FR3
p_target = p_franka0 + scale * (p_touch - p_touch0)
```
- `franka_teleop` turns the target into a velocity, `v = position_gain * (target - position)`,
  with the same speed limit, workspace box (the target is clipped to it) and timeout.
- Clutch on `/touch_to_franka/clutch` (`std_msgs/Bool`): `true` stores the two origins (no jump),
  `false` stops the robot at once so that the stylus can be repositioned. The clutch is released
  automatically if `/touch/pose` stops.
- `touch_base` and the FR3 base have the same orientation in the lab (x right, y away, z up),
  so `yaw_deg = 0`. Parameters: [config/touch_to_franka.yaml](config/touch_to_franka.yaml).

Simulation at home (each block in its own terminal, after sourcing ROS 2 and the workspace):
```bash
# T1: Touch driver
ros2 launch touch_raw_driver touch_raw_driver.launch.py
# T2: franky-sim + franka_teleop + touch_to_franka (venv active)
source ~/franky_venv/bin/activate
ros2 launch franka_teleop touch_to_franka.launch.py simulate:=true go_home:=true
# T3: Touch in float mode, then enable the robot and engage the clutch
ros2 topic pub --once -w 1 /touch/mode std_msgs/msg/String "{data: float}"
ros2 topic pub --once -w 1 /touch/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /franka/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /touch_to_franka/clutch std_msgs/msg/Bool "{data: true}"
# release the clutch:
ros2 topic pub --once -w 1 /touch_to_franka/clutch std_msgs/msg/Bool "{data: false}"
```

## Cartesian impedance (node `franka_impedance`, panda-py) — untested

Alternative to `franka_teleop`: the FR3 runs panda-py's `CartesianImpedance` controller (C++,
1 kHz, torque level); this node only streams the reference at `rate` (default 100 Hz), shaped
with bounded speed and acceleration (`limits.TargetShaper`) and kept within `max_offset` of the
robot, so the spring force is at most `stiffness x max_offset`. No force estimate is used for
control. Same topics as `franka_teleop`, so `touch_to_franka` runs unchanged.

Install panda-py in a separate environment (do not change the franky one). Pick the archive of
the panda-py v1.1.1 release that matches the robot's system version (Desk > Settings > System),
e.g. FR3 system >= 5.7.2 -> `panda_py_1.1.1_libfranka_0.17.0.zip`, and install the cp310 wheel:

```bash
conda create -n pandapy_env python=3.10 && conda activate pandapy_env
pip install panda_python-*cp310*.whl
python -m franka_teleop.franka_impedance_node --ros-args -p robot_ip:=172.16.0.2
```

Only one program can control the robot: stop `franka_teleop` first.
