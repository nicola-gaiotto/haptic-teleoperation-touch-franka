#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
franka_teleop - velocity teleoperation of the Franka Research 3 through franky.

    teleop_twist_keyboard --/franka/cmd_vel (Twist)--> franka_teleop --franky / FCI--> FR3
    touch_to_franka ------/franka/target (Point)---->      |
                                                           '--> /franka/pose, /franka/status

Two inputs, the most recent fresh one is used:
  - velocity: Twist in the operator frame (keyboard);
  - position: Point in the robot base frame; a proportional loop turns it into a velocity,
    v = position_gain * (target - position), clipped to the workspace box. The loop runs
    here, at `rate`, with the robot pose read at the same tick.

Impedance mode (control_mode: impedance, 2026-11-30): instead of the velocity loop, the
target is sent to franky as an ExponentialImpedanceMotion: the robot is pulled to it by a
virtual spring (impedance_stiffness) computed from joint torques. In contact the force is
about stiffness x (target - position), bounded by keeping the target within
impedance_max_offset of the robot; contact_force_limit, max_speed and max_accel are not used.

Admittance (admittance_damping > 0, velocity mode, 2026-11-30): the robot also moves along
the measured environment force, v += (|f| - admittance_deadband) / admittance_damping, with
f low-pass filtered (admittance_filter_tau). In steady contact the force is about
admittance_damping x position_gain x (target - position), and the target is kept within
impedance_max_offset of the robot, so the force is bounded. With the robot enabled and the
stylus still, a hand push moves the robot, which springs back when released.
With admittance_mass > 0 the admittance is second order instead (limits.Admittance, as in
Pagliara et al. 2024): M a + D v + K (x_r - target) = f_env for a reference x_r, with
M = admittance_mass, D = admittance_damping, K = admittance_stiffness, acceleration and jerk
limited (max_accel, admittance_max_jerk); the robot is sent v_r + admittance_tracking_gain *
(x_r - position). Steady contact force = K x (target - x_r), bounded by K x
impedance_max_offset + deadband.

Safety behaviour:
  - starts DISABLED: the robot moves only after `/franka/enable` receives true;
  - linear velocity only (orientation fixed), norm limited to max_speed;
  - workspace box of +- workspace_half_size around the pose at enable time: velocity
    components pointing further out are set to zero;
  - commands older than cmd_timeout are ignored; every command is a short velocity motion
    (motion_duration_ms) so the robot stops by itself if commands stop arriving;
  - global franky dynamics factor (default 5 %) and collision thresholds;
  - contact force limit: above contact_force_limit [N] (environment force on the end effector,
    O_F_ext_hat_K minus its value at enable), no motion further into the contact, and a
    small motion back proportional to the excess (contact_backoff_gain);
  - optional go_home: at start-up, a slow joint motion to home_joints (Franka "ready" pose),
    so that the +- workspace box starts far from singularities. Lab, 2026-11-02: starting
    at (0.63, -0.06, 0.27) m, moving +10 cm right and +9 cm up ended with
    "cannot start at singular pose";
  - on any robot error the node disables itself; it recovers only through the
    `/franka/recover` service (std_srvs/Trigger), never automatically.

Topics and services:
  subscribes  <cmd_topic> (default /franka/cmd_vel)  geometry_msgs/Twist
  subscribes  <target_topic> (default /franka/target) geometry_msgs/Point (frame base_frame)
  subscribes  /franka/enable                        std_msgs/Bool
  publishes   /franka/pose                          geometry_msgs/PoseStamped (frame base_frame)
  publishes   /franka/status                        std_msgs/String
  publishes   /franka/reference                     geometry_msgs/Point, commanded pose O_T_EE_c
                                                    (reference of the internal controller)
  publishes   /franka/desired                       geometry_msgs/Point, desired pose O_T_EE_d
  publishes   /franka/workspace_centre              geometry_msgs/Point (box centre, when enabled)
  publishes   /franka/wrench_ext                    geometry_msgs/WrenchStamped, estimated external
                                                    wrench O_F_ext_hat_K (base frame), at wrench_rate
  subscribes  /franka/gripper                       std_msgs/Bool, true = close (grasp), false =
                                                    open; only with gripper_enabled
  service     /franka/recover                       std_srvs/Trigger

Parameters: see config/franka_teleop.yaml.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist, WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from franka_teleop.franky_arm import FrankyArm, FrankyGripper
from franka_teleop.limits import (apply_workspace, clamp_speed, clip_to_box, is_zero,
                                  apply_floor, limit_contact, limit_target_into_contact,
                                  limit_offset, position_to_velocity, ramp_velocity,
                                  admittance_velocity, Admittance, deadband_force,
                                  twist_to_velocity)


class FrankaTeleop(Node):

    def __init__(self):
        super().__init__('franka_teleop')
        self.declare_parameter('robot_ip', '')
        self.declare_parameter('simulate', False)
        self.declare_parameter('visualize', True)
        self.declare_parameter('base_frame', 'fr3_link0')
        self.declare_parameter('cmd_topic', '/franka/cmd_vel')
        self.declare_parameter('target_topic', '/franka/target')
        self.declare_parameter('position_gain', 3.0)      # [1/s] position loop
        self.declare_parameter('position_deadband', 0.001)  # [m] hold still this close
        self.declare_parameter('state_rate', 10.0)        # [Hz] /franka/pose and /status
        self.declare_parameter('wrench_rate', 100.0)      # [Hz] /franka/wrench_ext (0 = off)
        # Contact force limit [N] (0 = off): above it, motion further into the contact is
        # blocked. Lab 2026-11-20: a contact went from 1 to 30 N in 0.5 s (collision reflex);
        # tested at 10 N.
        self.declare_parameter('contact_force_limit', 10.0)
        # Above the limit, move back at contact_backoff_gain [m/s per N of excess], at most
        # contact_max_backoff [m/s] (0 = only stop). Lab 2026-11-20 (bag contact5_1629):
        # without it the force stayed above the limit, up to 14.7 N.
        self.declare_parameter('contact_backoff_gain', 0.0005)
        self.declare_parameter('contact_max_backoff', 0.005)
        # Hysteresis [N]: once limited, motion into the contact stays blocked until the force
        # drops below contact_force_limit - contact_release_margin. Lab 2026-11-20 (bag
        # contact6_1637): without it, 1 Hz stop/go around the limit with peaks of 16 N.
        self.declare_parameter('contact_release_margin', 3.0)
        self.declare_parameter('linear_scale', 0.02)
        self.declare_parameter('lateral_from_angular', True)
        self.declare_parameter('angular_scale', 0.02)
        self.declare_parameter('operator_yaw_deg', 90.0)
        self.declare_parameter('max_speed', 0.02)
        # Box around the pose at enable time; an axis <= 0 is not limited
        # ([0, 0, 0] = no box; tutor 2026-11-24: remove the workspace limitation).
        self.declare_parameter('workspace_half_size', [0.10, 0.10, 0.10])
        # Absolute floor [m] in the base frame (table safety): no motion down below it.
        # Negative = off. Measure the table / object height in the lab before lowering it.
        self.declare_parameter('min_height', 0.10)
        self.declare_parameter('rate', 20.0)
        # 'velocity': proportional position loop -> short velocity motions (default).
        # 'position': the target pose is sent to franky (CartesianMotion), which plans a
        # jerk-limited trajectory and replaces it at every new target (lab 2026-11-24: the
        # velocity mode with dynamics_factor 0.3 triggered 'joint_velocity_discontinuity').
        # In position mode max_speed/position_gain/max_accel are not used: the speed is set
        # by dynamics_factor. Only /franka/target is accepted.
        self.declare_parameter('control_mode', 'velocity')
        self.declare_parameter('pose_resend_threshold', 0.0005)   # [m] position mode
        # Impedance mode (control_mode: impedance): the robot is pulled to the target by a
        # virtual spring; in contact the force is about stiffness x (target - position), and
        # the target is kept within impedance_max_offset of the robot (force bound).
        self.declare_parameter('impedance_stiffness', 300.0)        # [N/m]
        self.declare_parameter('impedance_rot_stiffness', 30.0)     # [N m/rad]
        self.declare_parameter('impedance_decay', 0.01)             # target filter per 1 ms
        self.declare_parameter('impedance_max_offset', 0.03)        # [m]
        # libfranka internal Cartesian impedance (empty = default joint impedance controller):
        # [Kx, Ky, Kz N/m, Krx, Kry, Krz N m/rad], e.g. [300, 300, 300, 30, 30, 30]. Used with
        # control_mode velocity or position: smooth motion generator, compliant robot.
        self.declare_parameter('cartesian_impedance', [0.0])
        # Admittance in velocity mode [N s/m] (0 = off): see the module docstring. Virtual
        # stiffness = admittance_damping x position_gain; force bound = that x
        # impedance_max_offset (+ deadband).
        self.declare_parameter('admittance_damping', 0.0)
        self.declare_parameter('admittance_deadband', 2.0)      # [N]
        self.declare_parameter('admittance_filter_tau', 0.03)   # [s] force low-pass
        # Second-order admittance (2026-12-01): mass > 0 turns it on (see module docstring).
        self.declare_parameter('admittance_mass', 0.0)          # [kg] (0 = first order)
        self.declare_parameter('admittance_stiffness', 400.0)   # [N/m]
        self.declare_parameter('admittance_max_jerk', 100.0)    # [m/s^3]
        self.declare_parameter('admittance_tracking_gain', 2.0) # [1/s] robot -> x_r
        # Variable damping: D rises from admittance_damping (free motion, fast) to
        # admittance_contact_damping (0 = same) as the force beyond the dead band grows to
        # admittance_contact_force [N]. High damping in contact, as Pagliara et al. 2025 on the
        # contact normal; a constant high D would cap the free speed at K x max_offset / D.
        self.declare_parameter('admittance_contact_damping', 0.0)   # [N s/m]
        self.declare_parameter('admittance_contact_force', 2.0)     # [N]
        # Velocity error of the force estimate [N s/m per axis], subtracted before the
        # admittance: O_F_ext_hat_K - B * v. Lab 2026-12-01 (adm4c, adm4d, free motion at
        # 5 cm/s): the estimate grows along the motion, B about [75, 35, 50] (r 0.7-0.8),
        # likely unmodelled joint friction; the admittance read it as a resisting force, so
        # the robot was slow and the contact damping switched on in free motion.
        self.declare_parameter('admittance_velocity_comp', [0.0, 0.0, 0.0])
        # The error saturates (friction-like): adm5_1551 at ~0.09 m/s still showed only
        # 2.4-3.4 N along x, so B * v is capped per axis at this value [N].
        self.declare_parameter('admittance_velocity_comp_max', 3.0)
        self.declare_parameter('gripper_enabled', False)   # Franka Hand on /franka/gripper
        self.declare_parameter('gripper_speed', 0.05)      # [m/s] finger speed
        self.declare_parameter('gripper_force', 20.0)      # [N] grasp force
        self.declare_parameter('gripper_epsilon_outer', 0.1)   # [m] grasp: any width accepted
        # Max change of the commanded velocity [m/s^2] (0 = off). Lab 2026-11-24 (bags
        # lag1/lag2, dynamics_factor 0.3, rate 50): velocity steps were audible and a jump
        # from rest to 0.2 m/s triggered the 'joint_velocity_discontinuity' reflex.
        self.declare_parameter('max_accel', 2.0)
        self.declare_parameter('cmd_timeout', 0.55)
        self.declare_parameter('motion_duration_ms', 150)
        self.declare_parameter('dynamics_factor', 0.05)
        self.declare_parameter('torque_thresholds', [20.0] * 7)
        self.declare_parameter('force_thresholds', [30.0] * 6)
        self.declare_parameter('go_home', False)
        # Franka "ready" pose: arm well bent, far from singularities.
        self.declare_parameter('home_joints',
                               [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])

        simulate = bool(self.get_parameter('simulate').value)
        robot_ip = str(self.get_parameter('robot_ip').value)
        if not simulate and not robot_ip:
            raise RuntimeError("Set the parameter 'robot_ip' (or simulate:=true).")

        where = 'franky-sim' if simulate else robot_ip
        self.get_logger().info(f'Connecting to the robot ({where}) ...')
        self._arm = FrankyArm(
            robot_ip, simulate=simulate,
            visualize=bool(self.get_parameter('visualize').value),
            dynamics_factor=float(self.get_parameter('dynamics_factor').value),
            torque_thresholds=[float(v) for v in self.get_parameter('torque_thresholds').value],
            force_thresholds=[float(v) for v in self.get_parameter('force_thresholds').value],
            motion_duration_ms=int(self.get_parameter('motion_duration_ms').value),
            cartesian_impedance=self._cartesian_impedance())

        self._compliant = self._cartesian_impedance() is not None

        if bool(self.get_parameter('go_home').value):
            home = [float(v) for v in self.get_parameter('home_joints').value]
            self.get_logger().warn(
                'go_home: moving to the home joint pose ' + str(home) + ' (slow joint motion)')
            self._arm.move_joints(home)
            t, _ = self._arm.pose()
            self.get_logger().info(
                'Home reached. End effector at (' + ', '.join(f'{v:.3f}' for v in t) + ') m')

        self._gripper = None
        if bool(self.get_parameter('gripper_enabled').value) and not simulate:
            self._gripper = FrankyGripper(robot_ip)
            self.get_logger().info('Gripper connected: publish true/false on /franka/gripper '
                                   'to close/open.')

        self._enabled = False
        self._error = ''
        self._centre = None          # workspace centre = position at enable time
        self._vel_cmd = [0.0, 0.0, 0.0]
        self._last_cmd = None        # monotonic time of the last Twist
        self._target = None          # position target [m], base frame
        self._last_target = None     # monotonic time of the last target
        self._moving = False         # True while velocity motions are being sent
        self._wrench_bias = None     # O_F_ext_hat_K force at enable time
        self._contact_latched = False
        self._f_filt = None
        self._adm = Admittance()
        self._adm_hold = None
        self._adm_hold_t = 0.0
        self._vel_sent = [0.0, 0.0, 0.0]   # last velocity sent (for max_accel)
        self._quat = None
        self._pose_sent = None

        cmd_topic = str(self.get_parameter('cmd_topic').value)
        self.create_subscription(Twist, cmd_topic, self._on_twist, 10)
        target_topic = str(self.get_parameter('target_topic').value)
        self.create_subscription(Point, target_topic, self._on_target, 10)
        self.create_subscription(Bool, '/franka/enable', self._on_enable, 10)
        self._pub_pose = self.create_publisher(PoseStamped, '/franka/pose', 10)
        self._pub_status = self.create_publisher(String, '/franka/status', 10)
        self._pub_centre = self.create_publisher(Point, '/franka/workspace_centre', 10)
        self._pub_ref = self.create_publisher(Point, '/franka/reference', 10)
        self._pub_des = self.create_publisher(Point, '/franka/desired', 10)
        self._pub_wrench = self.create_publisher(WrenchStamped, '/franka/wrench_ext', 10)
        self._wrench_warned = False
        self.create_service(Trigger, '/franka/recover', self._on_recover)
        if self._gripper is not None:
            self.create_subscription(Bool, '/franka/gripper', self._on_gripper, 10)
            self.create_timer(0.1, self._check_gripper)

        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._on_timer)
        self.create_timer(1.0 / float(self.get_parameter('state_rate').value),
                          self._publish_state)
        wrench_rate = float(self.get_parameter('wrench_rate').value)
        if wrench_rate > 0.0:
            self.create_timer(1.0 / wrench_rate, self._publish_wrench)

        self.get_logger().info(
            f'Connected. Listening to {cmd_topic} and {target_topic}. Robot DISABLED: publish true on '
            '/franka/enable to allow motion.')

    # ------------------------------------------------------------------ callbacks
    def _on_twist(self, msg):
        self._vel_cmd = twist_to_velocity(
            [msg.linear.x, msg.linear.y, msg.linear.z], msg.angular.z,
            float(self.get_parameter('linear_scale').value),
            bool(self.get_parameter('lateral_from_angular').value),
            float(self.get_parameter('angular_scale').value),
            float(self.get_parameter('operator_yaw_deg').value))
        self._last_cmd = time.monotonic()

    def _on_target(self, msg):
        self._target = [msg.x, msg.y, msg.z]
        self._last_target = time.monotonic()

    def _adm_soft_stop(self, position, fresh_vel):
        """True while the second-order admittance should keep running after a clutch release
        (no non-zero keyboard command, x_r still moving faster than 2 mm/s, at most 10 s)."""
        # touch_to_franka sends one zero Twist on release: that does not stop the soft stop.
        if fresh_vel and not is_zero(self._vel_cmd):
            return False
        if (self._adm.x is None or self._wrench_bias is None
                or float(self.get_parameter('admittance_mass').value) <= 0.0):
            return False
        now = time.monotonic()
        if self._adm_hold is None:
            self._adm_hold = list(self._adm.x)
            self._adm_hold_t = now
        moving = math.sqrt(sum(v * v for v in self._adm.v)) > 0.002
        return moving and now - self._adm_hold_t < 10.0

    def _admittance2_step(self, target, position, mass, damping, stiffness=None):
        """Second-order admittance (limits.Admittance) -> velocity command [m/s].
        stiffness None: admittance_stiffness."""
        if self._adm.x is None:
            self._adm.reset(position)
            self._f_filt = None
        target = limit_offset(
            target, self._adm.x, float(self.get_parameter('impedance_max_offset').value))
        f = deadband_force(self._filtered_env_force(),
                           float(self.get_parameter('admittance_deadband').value))
        d_contact = float(self.get_parameter('admittance_contact_damping').value)
        if d_contact > 0.0:
            n = math.sqrt(sum(v * v for v in f))
            f_ramp = max(float(self.get_parameter('admittance_contact_force').value), 1e-6)
            damping = damping + (d_contact - damping) * min(1.0, n / f_ramp)
        if stiffness is None:
            stiffness = float(self.get_parameter('admittance_stiffness').value)
        x_r, v_r = self._adm.step(
            target, f, mass, damping, stiffness,
            1.0 / float(self.get_parameter('rate').value),
            float(self.get_parameter('max_speed').value),
            float(self.get_parameter('max_accel').value),
            float(self.get_parameter('admittance_max_jerk').value))
        kc = float(self.get_parameter('admittance_tracking_gain').value)
        return [v + kc * (x - p) for v, x, p in zip(v_r, x_r, position)]

    def _filtered_env_force(self):
        """Environment force on the end effector [N], -(O_F_ext_hat_K - bias), first-order
        low-pass with time constant admittance_filter_tau at the loop rate."""
        w = self._arm.external_wrench()[:3]
        comp = [float(v) for v in self.get_parameter('admittance_velocity_comp').value]
        if len(comp) == 3 and any(c != 0.0 for c in comp):
            try:
                vel = self._arm.velocity()
                cap = float(self.get_parameter('admittance_velocity_comp_max').value)
                w = [a - max(-cap, min(cap, c * v)) for a, c, v in zip(w, comp, vel)]
            except Exception:    # noqa: BLE001 - no velocity: uncompensated estimate
                pass
        f = [-(a - b) for a, b in zip(w, self._wrench_bias)]
        tau = float(self.get_parameter('admittance_filter_tau').value)
        dt = 1.0 / float(self.get_parameter('rate').value)
        if self._f_filt is None or tau <= 0.0:
            self._f_filt = f
        else:
            a = dt / (tau + dt)
            self._f_filt = [p + a * (c - p) for p, c in zip(self._f_filt, f)]
        return self._f_filt

    def _on_enable(self, msg):
        if msg.data and not self._enabled:
            if self._error:
                self.get_logger().error(
                    f'Cannot enable, robot error: {self._error}. Call /franka/recover first.')
                return
            self._centre, self._quat = self._arm.pose()
            self._pose_sent = None
            self._wrench_bias = None
            self._contact_latched = False
            self._f_filt = None
            self._adm.x = None
            try:
                self._wrench_bias = self._arm.external_wrench()[:3]
            except Exception as exc:  # noqa: BLE001 - contact limit off without the wrench
                self.get_logger().warn(f'No external wrench ({exc}): contact limit OFF.')
            self._last_cmd = None    # ignore commands sent before enabling
            self._last_target = None
            self._enabled = True
            self._vel_sent = [0.0, 0.0, 0.0]
            c = ', '.join(f'{v:.3f}' for v in self._centre)
            self.get_logger().info(f'ENABLED. Workspace centre = ({c}) m')
        elif not msg.data and self._enabled:
            self._disable('disabled by /franka/enable')

    def _on_gripper(self, msg):
        # Works also while the arm is disabled: the gripper is a separate device.
        if self._gripper.busy():
            self.get_logger().warn('Gripper busy: command ignored.')
            return
        try:
            if msg.data:
                self._gripper.close(float(self.get_parameter('gripper_speed').value),
                                    float(self.get_parameter('gripper_force').value),
                                    float(self.get_parameter('gripper_epsilon_outer').value))
                self.get_logger().info('Gripper: closing.')
            else:
                self._gripper.open(float(self.get_parameter('gripper_speed').value))
                self.get_logger().info('Gripper: opening.')
        except Exception as exc:     # noqa: BLE001 - report any franky error
            self.get_logger().error(f'Gripper command failed: {exc}')

    def _check_gripper(self):
        try:
            ok = self._gripper.result()
        except Exception as exc:     # noqa: BLE001
            self.get_logger().error(f'Gripper error: {exc}')
            return
        if ok is None:
            return
        w = self._gripper.width()
        if ok:
            self.get_logger().info(f'Gripper done, width {w * 1000:.1f} mm.')
        else:
            self.get_logger().warn(f'Gripper: no object grasped (width {w * 1000:.1f} mm).')

    def _on_recover(self, request, response):
        if self._enabled:
            response.success, response.message = False, 'Disable the robot first.'
            return response
        try:
            self._arm.wait()
        except Exception:            # the stored error of the failed motion
            pass
        try:
            self._arm.recover()
            self._error = ''
            response.success, response.message = True, 'Errors cleared. Robot still disabled.'
        except Exception as exc:     # noqa: BLE001 - report any franky error
            response.success, response.message = False, f'Recovery failed: {exc}'
        self.get_logger().info(response.message)
        return response

    def _on_timer(self):
        if not self._enabled:
            return
        now = time.monotonic()
        timeout = float(self.get_parameter('cmd_timeout').value)
        fresh_vel = self._last_cmd is not None and now - self._last_cmd < timeout
        fresh_target = self._last_target is not None and now - self._last_target < timeout
        if fresh_target and fresh_vel:   # both inputs active: the most recent one wins
            fresh_target = self._last_target > self._last_cmd
        try:
            position, _ = self._arm.pose()
            half = [float(v) for v in self.get_parameter('workspace_half_size').value]
            mode = str(self.get_parameter('control_mode').value)
            if mode == 'position':
                self._position_step(position, half, fresh_target)
                return
            if mode == 'impedance':
                self._impedance_step(position, half, fresh_target)
                return
            if fresh_target:
                target = clip_to_box(self._target, self._centre, half)
                ref = position
                if self._compliant:
                    # Compliant robot (cartesian_impedance): close the loop on the commanded
                    # reference, not on the measured position, and keep the target within
                    # impedance_max_offset of the robot. Blocked by an object, the reference
                    # then stops at most that far inside it: force <= stiffness x offset
                    # (lab 2026-11-30, imp2: a loop on the measured position kept moving the
                    # reference into a rigid bin, 15-35 N).
                    target = limit_offset(
                        target, position, float(self.get_parameter('impedance_max_offset').value))
                    ref = self._arm.commanded_position()
                damping = float(self.get_parameter('admittance_damping').value)
                mass = float(self.get_parameter('admittance_mass').value)
                if mass > 0.0 and self._wrench_bias is not None:
                    self._adm_hold = None
                    vel = self._admittance2_step(target, position, mass, damping)
                else:
                    if damping > 0.0:
                        target = limit_offset(
                            target, position,
                            float(self.get_parameter('impedance_max_offset').value))
                    vel = position_to_velocity(
                        target, ref, float(self.get_parameter('position_gain').value),
                        float(self.get_parameter('position_deadband').value))
                    if damping > 0.0 and self._wrench_bias is not None:
                        vel = [v + a for v, a in zip(vel, admittance_velocity(
                            self._filtered_env_force(), damping,
                            float(self.get_parameter('admittance_deadband').value)))]
            elif self._adm_soft_stop(position, fresh_vel):
                # Clutch released while x_r was moving: let the admittance bring it to rest
                # (damped, acceleration and jerk limited) instead of a velocity step to zero.
                # Lab 2026-12-01 (adm5_1551): releasing the clutch at 0.04 m/s gave
                # 'joint_velocity_discontinuity' (velocity to ~0 in 0.04 s). No spring
                # (stiffness 0): with the spring to the release point x_r overshot it and
                # came back, a 3-6 mm bounce above 0.08 m/s (adm7_1607).
                vel = self._admittance2_step(
                    self._adm_hold, position,
                    float(self.get_parameter('admittance_mass').value),
                    float(self.get_parameter('admittance_damping').value), stiffness=0.0)
            else:
                self._adm.x = None   # clutch released: restart x_r from the robot next time
                self._adm_hold = None
                vel = self._vel_cmd if fresh_vel else [0.0, 0.0, 0.0]
            vel = clamp_speed(vel, float(self.get_parameter('max_speed').value))
            vel = apply_workspace(vel, position, self._centre, half)
            min_z = float(self.get_parameter('min_height').value)
            vel = apply_floor(vel, position, min_z if min_z >= 0.0 else None)
            limit = float(self.get_parameter('contact_force_limit').value)
            if limit > 0.0 and self._wrench_bias is not None and not is_zero(vel):
                w = self._arm.external_wrench()[:3]
                f_env = [-(a - b) for a, b in zip(w, self._wrench_bias)]
                vel, limited = limit_contact(
                    vel, f_env, limit,
                    float(self.get_parameter('contact_backoff_gain').value),
                    float(self.get_parameter('contact_max_backoff').value),
                    float(self.get_parameter('contact_release_margin').value),
                    self._contact_latched)
                self._contact_latched = limited
                if limited:
                    self.get_logger().warn(
                        'Contact force above the limit ('
                        + ', '.join(f'{v:+.1f}' for v in f_env) + ' N): not pushing further.',
                        throttle_duration_sec=1.0)
            # Ramp last, so that the safety reductions above (workspace, floor, contact limit)
            # do not create velocity steps either (lab 2026-11-24, lag5: a contact-limit
            # warning was followed by the 'joint_velocity_discontinuity' reflex twice).
            vel = ramp_velocity(self._vel_sent, vel, float(self.get_parameter('max_accel').value),
                                1.0 / float(self.get_parameter('rate').value))
            if not is_zero(vel):
                self._arm.send_velocity(vel)
                self._moving = True
                self._vel_sent = list(vel)
            elif self._moving:
                self._arm.stop()     # one explicit zero-velocity motion, then nothing
                self._moving = False
                self._vel_sent = [0.0, 0.0, 0.0]
        except Exception as exc:     # noqa: BLE001 - any franky error stops teleoperation
            self._error = str(exc)
            self._disable(f'robot error: {exc}')

    def _position_step(self, position, half, fresh_target):
        """Position mode: send the (limited) target pose to franky."""
        if not fresh_target:
            if self._moving:       # hold the current pose (same motion type, no switch)
                self._arm.send_pose(position, self._quat)
                self._moving = False
                self._pose_sent = None
            return
        target = clip_to_box(self._target, self._centre, half)
        min_z = float(self.get_parameter('min_height').value)
        if min_z >= 0.0 and target[2] < min_z:
            target[2] = min_z
        # Keep the target close to the robot: with a compliant controller (cartesian_impedance)
        # the contact force is then at most stiffness x impedance_max_offset (lab 2026-11-30,
        # imp2: a velocity reference kept moving into the contact and the force reached 30 N).
        target = limit_offset(target, position,
                              float(self.get_parameter('impedance_max_offset').value))
        limit = float(self.get_parameter('contact_force_limit').value)
        if limit > 0.0 and self._wrench_bias is not None:
            w = self._arm.external_wrench()[:3]
            f_env = [-(a - b) for a, b in zip(w, self._wrench_bias)]
            target, limited = limit_target_into_contact(target, position, f_env, limit)
            if limited:
                self.get_logger().warn(
                    'Contact force above the limit ('
                    + ', '.join(f'{v:+.1f}' for v in f_env) + ' N): not pushing further.',
                    throttle_duration_sec=1.0)
        thr = float(self.get_parameter('pose_resend_threshold').value)
        if self._pose_sent is not None and math.dist(target, self._pose_sent) < thr:
            return
        self._arm.send_pose(target, self._quat)
        self._pose_sent = list(target)
        self._moving = True

    def _cartesian_impedance(self):
        k = [float(v) for v in self.get_parameter('cartesian_impedance').value]
        if len(k) != 6 or min(k) <= 0.0:
            return None
        self.get_logger().warn('Internal Cartesian impedance controller, stiffness '
                               + str(k))
        return k

    def _send_impedance(self, target):
        self._arm.send_impedance(
            target, self._quat,
            float(self.get_parameter('impedance_stiffness').value),
            float(self.get_parameter('impedance_rot_stiffness').value),
            float(self.get_parameter('impedance_decay').value))

    def _impedance_step(self, position, half, fresh_target):
        """Impedance mode: send the (limited) target as the spring anchor. The contact force
        is bounded by stiffness x impedance_max_offset; contact_force_limit is not used."""
        if not fresh_target:
            if self._moving or self._pose_sent is None:   # hold where the robot is
                self._send_impedance(position)
                self._moving = False
                self._pose_sent = list(position)
            return
        target = clip_to_box(self._target, self._centre, half)
        min_z = float(self.get_parameter('min_height').value)
        if min_z >= 0.0 and target[2] < min_z:
            target[2] = min_z
        target = limit_offset(target, position,
                              float(self.get_parameter('impedance_max_offset').value))
        thr = float(self.get_parameter('pose_resend_threshold').value)
        if self._pose_sent is not None and math.dist(target, self._pose_sent) < thr:
            return
        self._send_impedance(target)
        self._pose_sent = list(target)
        self._moving = True

    # ------------------------------------------------------------------ helpers
    def _disable(self, reason):
        self._enabled = False
        self._moving = False
        self._vel_sent = [0.0, 0.0, 0.0]
        self._vel_cmd = [0.0, 0.0, 0.0]
        self._target = None
        self._last_target = None
        if not self._error:
            try:
                mode = str(self.get_parameter('control_mode').value)
                if mode == 'position' and self._quat is not None:
                    self._arm.send_pose(self._arm.pose()[0], self._quat)   # hold, same type
                elif mode == 'impedance' and self._quat is not None:
                    self._send_impedance(self._arm.pose()[0])             # hold, same type
                else:
                    self._arm.stop()
            except Exception as exc:  # noqa: BLE001
                self._error = str(exc)
        self.get_logger().warn(f'DISABLED ({reason}).')

    def _publish_state(self):
        try:
            t, q = self._arm.pose()
        except Exception:            # noqa: BLE001 - state not available
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('base_frame').value)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = t
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        self._pub_pose.publish(msg)
        try:
            r = self._arm.commanded_position()
            self._pub_ref.publish(Point(x=r[0], y=r[1], z=r[2]))
            d = self._arm.desired_position()
            self._pub_des.publish(Point(x=d[0], y=d[1], z=d[2]))
        except Exception:            # noqa: BLE001 - not available (e.g. sim)
            pass
        state = 'ERROR: ' + self._error if self._error else (
            'enabled' if self._enabled else 'disabled')
        self._pub_status.publish(String(data=state))
        if self._enabled and self._centre is not None:
            c = self._centre
            self._pub_centre.publish(Point(x=float(c[0]), y=float(c[1]), z=float(c[2])))

    def _publish_wrench(self):
        try:
            w = self._arm.external_wrench()
        except Exception as exc:     # noqa: BLE001 - not available (e.g. old franky, sim)
            if not self._wrench_warned:
                self.get_logger().warn(f'External wrench not available: {exc}')
                self._wrench_warned = True
            return
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('base_frame').value)
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = w[:3]
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = w[3:]
        self._pub_wrench.publish(msg)

    def shutdown(self):
        if self._enabled:
            self._disable('node shutting down')
        self._arm.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FrankaTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
