# franka_teleop

Keyboard and Touch teleoperation of the Franka Research 3 through [franky](https://github.com/TimSchneider42/franky).
The keyboard (`teleop_twist_keyboard`) publishes `geometry_msgs/Twist` on `/franka/cmd_vel`;
the node turns each command into a short Cartesian velocity motion (linear only, orientation fixed).

Final configuration of the Touch teleoperation (admittance, Touch force, buttons):
[config/teleop_final.yaml](config/teleop_final.yaml), described with the lab commands and
results in [docs/10_final_system.md](../../docs/10_final_system.md).

## Safety behaviour
- Starts **disabled**: nothing moves until `true` is published on `/franka/enable`.
- Speed limited to `max_speed` and franky `dynamics_factor` (defaults 2 cm/s and 5 %, for
  first tests; final configuration 0.5 m/s and 15 %).
- No workspace limit by default: an optional box around the pose at enable time
  (`workspace_half_size`) and an optional floor (`min_height`) are both off.
- Each command is a 150 ms motion: if commands stop, the robot stops by itself.
- Contact: second-order admittance on the FR3 external force estimate (`admittance_*`);
  optional hard `contact_force_limit` (off in the final configuration). The FR3 collision
  reflex stays active.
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
| `/franka/gripper` | `std_msgs/Bool` (in) | `true` close (grasp), `false` open (`gripper_enabled`) |
| `/franka/enable` | `std_msgs/Bool` (in) | allow motion (starts disabled) |
| `/franka/pose` | `geometry_msgs/PoseStamped` (out) | end-effector pose in `fr3_link0` |
| `/franka/status` | `std_msgs/String` (out) | `disabled`, `enabled` or `ERROR: ...` |
| `/franka/wrench_ext` | `geometry_msgs/WrenchStamped` (out) | external force estimate (O_F_ext_hat_K) |
| `/franka/reference` | `geometry_msgs/Point` (out) | position commanded by franky (O_T_EE_c) |
| `/franka/recover` | `std_srvs/Trigger` | clear robot errors (node must be disabled) |

Parameters: [config/franka_teleop.yaml](config/franka_teleop.yaml).

## Touch -> Franka (node `touch_to_franka`)

```
touch_raw_driver --/touch/pose, /touch/buttons--> touch_to_franka --/franka/target--> franka_teleop --> FR3
                 <--/touch/force-----------------                  <--/franka/pose---
p_target = p_franka0 + scale * (p_touch - p_touch0)
```
- Clutch: stylus button 1 held (`buttons_enabled`), or `/touch_to_franka/clutch`
  (`std_msgs/Bool`). Engaging stores both origins, so the robot never jumps; releasing stops
  the robot. A double click latches the clutch until the next press. The clutch is released
  automatically if `/touch/pose` stops or the robot reports an error.
- Button 2 toggles the gripper (`/franka/gripper`).
- Touch force (`pp_enabled`): `F = K e + D de/dt` on the robot–stylus position error.
- Delay study: `delay_forward` / `delay_backward` [s] inject a delay in each direction.
  `tank_enabled` adds an energy tank on the stylus (`tank_energy_max` J, `tank_refill_power` W):
  the coupling cannot give the stylus more energy than the tank holds, against the free-stylus
  oscillation with delay. Tank state on `/touch_to_franka/energy` (x energy, y power, z force
  scale).
- `touch_base` and the FR3 base have the same orientation in the lab (x right, y away,
  z up), so `yaw_deg = 0`. Parameters: [config/touch_to_franka.yaml](config/touch_to_franka.yaml).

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
