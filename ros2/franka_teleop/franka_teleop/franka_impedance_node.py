#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
franka_impedance - Cartesian impedance teleoperation of the FR3 through panda-py.

    touch_to_franka --/franka/target (Point)--> franka_impedance --panda-py / FCI--> FR3
                                                     '--> /franka/pose, /franka/wrench_ext

Alternative to franka_teleop (franky, admittance over Cartesian velocity). Here the robot runs
panda-py's CartesianImpedance controller, a C++ torque controller at 1 kHz:

    tau = J^T (K (x_r - x) - D x_dot) + nullspace term + coriolis

The node (Python, `rate` Hz) only streams the reference x_r. The robot is compliant by
construction: blocked by an object, it pushes with K x (x_r - x); pushed by hand, it yields.
No force measurement is in the loop (the admittance needed the joint-torque force estimate,
whose velocity-dependent error moved the robot, lab 2026-12-01 adm4d). O_F_ext_hat_K is only
published, for the logs and the contact-force check.

Reference shaping (limits.TargetShaper): the target is followed with bounded speed and
acceleration, so that the reference never jumps (each jump would be a torque step; with
franky's replaced impedance motions this gave 'controller_torque_discontinuity', lab
2026-11-30 imp1). The reference is also kept within max_offset of the measured position, so
the spring force is at most stiffness x max_offset (in free motion and in contact).

Safety: starts DISABLED; min_height floor on the reference; contact_force_limit stops the
reference from moving further into a contact; any robot error disables the node, recovery
only through /franka/recover. Orientation is held at its value at enable.

Topics and services (same names as franka_teleop, so touch_to_franka works unchanged):
  subscribes  /franka/target     geometry_msgs/Point (base frame)
  subscribes  /franka/enable     std_msgs/Bool
  subscribes  /franka/gripper    std_msgs/Bool (gripper_enabled)
  publishes   /franka/pose       geometry_msgs/PoseStamped
  publishes   /franka/reference  geometry_msgs/Point, impedance reference x_r
  publishes   /franka/wrench_ext geometry_msgs/WrenchStamped, O_F_ext_hat_K
  publishes   /franka/status     std_msgs/String
  service     /franka/recover    std_srvs/Trigger

Requires panda-py built for the robot's system version (FR3: see the package README). Run it
in its own Python environment, not in the franky one. Untested on the robot.
"""
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from franka_teleop.limits import TargetShaper, limit_offset


class FrankaImpedance(Node):

    def __init__(self):
        super().__init__('franka_impedance')
        self.declare_parameter('robot_ip', '')
        self.declare_parameter('base_frame', 'fr3_link0')
        self.declare_parameter('rate', 100.0)                 # [Hz] reference update
        self.declare_parameter('state_rate', 100.0)           # [Hz] pose / wrench publishing
        self.declare_parameter('cmd_timeout', 0.3)            # [s] target older -> hold
        # Impedance: translational K [N/m] (x, y, z), rotational K [N m/rad], damping ratio.
        self.declare_parameter('stiffness', [400.0, 400.0, 400.0])
        self.declare_parameter('rot_stiffness', 30.0)
        self.declare_parameter('damping_ratio', 1.0)
        self.declare_parameter('nullspace_stiffness', 0.5)
        # panda-py TP1 input filter (1.0 = off, smaller = smoother, per 1 ms step).
        self.declare_parameter('filter_coeff', 1.0)
        # Reference shaping and force bound.
        self.declare_parameter('target_gain', 15.0)            # [1/s]
        self.declare_parameter('max_speed', 0.15)              # [m/s] of the reference
        self.declare_parameter('max_accel', 2.0)               # [m/s^2] of the reference
        self.declare_parameter('max_offset', 0.03)             # [m] |x_r - x| (force bound)
        self.declare_parameter('min_height', 0.10)             # [m] floor (negative = off)
        self.declare_parameter('contact_force_limit', 15.0)    # [N] 0 = off
        self.declare_parameter('gripper_enabled', False)
        self.declare_parameter('gripper_speed', 0.05)
        self.declare_parameter('gripper_force', 20.0)
        self.declare_parameter('go_home', False)
        self.declare_parameter('home_joints', [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785])

        import panda_py                      # imported here: only this node needs it
        from panda_py import controllers, libfranka
        self._controllers = controllers
        ip = str(self.get_parameter('robot_ip').value)
        if not ip:
            raise RuntimeError("Set the parameter 'robot_ip'.")
        self.get_logger().info(f'Connecting to the robot ({ip}) with panda-py ...')
        self._panda = panda_py.Panda(ip, realtime_config=libfranka.RealtimeConfig.kEnforce)
        self._lock = threading.Lock()
        if bool(self.get_parameter('go_home').value):
            q = np.array([float(v) for v in self.get_parameter('home_joints').value])
            self.get_logger().warn('go_home: moving to the home joint pose (slow).')
            self._panda.move_to_joint_position(q, speed_factor=0.1)
        self._gripper = None
        if bool(self.get_parameter('gripper_enabled').value):
            self._gripper = libfranka.Gripper(ip)
            self._gripper_busy = False

        self._enabled = False
        self._error = ''
        self._ctrl = None
        self._quat = None
        self._target = None
        self._last_target = None
        self._shaper = TargetShaper()
        self._ref = None
        self._bias = None

        self.create_subscription(Point, '/franka/target', self._on_target, 10)
        self.create_subscription(Bool, '/franka/enable', self._on_enable, 10)
        if self._gripper is not None:
            self.create_subscription(Bool, '/franka/gripper', self._on_gripper, 10)
        self._pub_pose = self.create_publisher(PoseStamped, '/franka/pose', 10)
        self._pub_ref = self.create_publisher(Point, '/franka/reference', 10)
        self._pub_wrench = self.create_publisher(WrenchStamped, '/franka/wrench_ext', 10)
        self._pub_status = self.create_publisher(String, '/franka/status', 10)
        self.create_service(Trigger, '/franka/recover', self._on_recover)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._on_timer)
        self.create_timer(1.0 / float(self.get_parameter('state_rate').value), self._publish)
        self.get_logger().info('Connected. Robot DISABLED: publish true on /franka/enable.')

    # ------------------------------------------------------------------ helpers
    def _impedance_matrix(self):
        k = [float(v) for v in self.get_parameter('stiffness').value]
        kr = float(self.get_parameter('rot_stiffness').value)
        return np.diag(k + [kr, kr, kr])

    def _env_force(self, state):
        w = list(state.O_F_ext_hat_K)[:3]
        if self._bias is None:
            return None
        return [-(a - b) for a, b in zip(w, self._bias)]

    # ------------------------------------------------------------------ callbacks
    def _on_target(self, msg):
        self._target = [msg.x, msg.y, msg.z]
        self._last_target = time.monotonic()

    def _on_enable(self, msg):
        if msg.data and not self._enabled:
            if self._error:
                self.get_logger().error(f'Robot error: {self._error}. Call /franka/recover.')
                return
            with self._lock:
                pos = [float(v) for v in self._panda.get_position()]
                self._quat = np.array(self._panda.get_orientation(), dtype=float)
                self._bias = list(self._panda.get_state().O_F_ext_hat_K)[:3]
                self._shaper.reset(pos)
                self._ref = list(pos)
                self._ctrl = self._controllers.CartesianImpedance(
                    impedance=self._impedance_matrix(),
                    damping_ratio=float(self.get_parameter('damping_ratio').value),
                    nullspace_stiffness=float(self.get_parameter('nullspace_stiffness').value),
                    filter_coeff=float(self.get_parameter('filter_coeff').value))
                self._panda.start_controller(self._ctrl)
                self._ctrl.set_control(np.array(pos), self._quat)
            self._last_target = None
            self._enabled = True
            self.get_logger().info('ENABLED (Cartesian impedance, holding the current pose).')
        elif not msg.data and self._enabled:
            self._disable('disabled by /franka/enable')

    def _disable(self, reason):
        self._enabled = False
        try:
            with self._lock:
                self._panda.stop_controller()
        except Exception as exc:     # noqa: BLE001
            self._error = self._error or str(exc)
        self.get_logger().warn(f'DISABLED ({reason}).')

    def _on_recover(self, request, response):
        if self._enabled:
            response.success, response.message = False, 'Disable the robot first.'
            return response
        try:
            with self._lock:
                self._panda.recover()
            self._error = ''
            response.success, response.message = True, 'Errors cleared. Robot still disabled.'
        except Exception as exc:     # noqa: BLE001
            response.success, response.message = False, f'Recovery failed: {exc}'
        self.get_logger().info(response.message)
        return response

    def _on_gripper(self, msg):
        if self._gripper_busy:
            self.get_logger().warn('Gripper busy: command ignored.')
            return

        def run(close):
            self._gripper_busy = True
            try:
                if close:
                    ok = self._gripper.grasp(0.0, float(self.get_parameter('gripper_speed').value),
                                             float(self.get_parameter('gripper_force').value),
                                             0.005, 0.1)
                else:
                    ok = self._gripper.move(0.08, float(self.get_parameter('gripper_speed').value))
                self.get_logger().info(f'Gripper {"close" if close else "open"}: {ok}')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'Gripper command failed: {exc}')
            finally:
                self._gripper_busy = False
        threading.Thread(target=run, args=(bool(msg.data),), daemon=True).start()

    def _on_timer(self):
        if not self._enabled:
            return
        try:
            with self._lock:
                self._panda.raise_error()
                pos = [float(v) for v in self._panda.get_position()]
                state = self._panda.get_state()
            dt = 1.0 / float(self.get_parameter('rate').value)
            fresh = (self._last_target is not None and
                     time.monotonic() - self._last_target < float(self.get_parameter('cmd_timeout').value))
            # Clutch released: the reference glides to rest where it is (the shaper keeps
            # its acceleration limit), it does not jump back to the robot.
            goal = self._target if fresh else self._shaper.r
            min_z = float(self.get_parameter('min_height').value)
            if min_z >= 0.0:
                goal = [goal[0], goal[1], max(goal[2], min_z)]
            limit = float(self.get_parameter('contact_force_limit').value)
            f = self._env_force(state)
            if limit > 0.0 and f is not None:
                n = math.sqrt(sum(v * v for v in f))
                if n > limit:
                    # Do not push the reference further along -f (into the contact).
                    u = [-v / n for v in f]
                    d = [g - r for g, r in zip(goal, self._shaper.r)]
                    into = sum(a * b for a, b in zip(d, u))
                    if into > 0.0:
                        goal = [g - into * c for g, c in zip(goal, u)]
                    self.get_logger().warn(f'Contact force {n:.1f} N above the limit.',
                                           throttle_duration_sec=1.0)
            ref = self._shaper.step(goal, float(self.get_parameter('target_gain').value),
                                    float(self.get_parameter('max_speed').value),
                                    float(self.get_parameter('max_accel').value), dt)
            # Force bound: the spring never pulls with more than K x max_offset.
            ref = limit_offset(ref, pos, float(self.get_parameter('max_offset').value))
            self._shaper.r = list(ref)   # no wind-up deep inside an object
            self._ref = ref
            with self._lock:
                self._ctrl.set_control(np.array(ref), self._quat)
        except Exception as exc:     # noqa: BLE001 - any robot error stops teleoperation
            self._error = str(exc)
            self._disable(f'robot error: {exc}')

    def _publish(self):
        try:
            with self._lock:
                p = [float(v) for v in self._panda.get_position()]
                q = [float(v) for v in self._panda.get_orientation()]
                w = list(self._panda.get_state().O_F_ext_hat_K)
        except Exception:            # noqa: BLE001
            return
        stamp = self.get_clock().now().to_msg()
        frame = str(self.get_parameter('base_frame').value)
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        self._pub_pose.publish(msg)
        wm = WrenchStamped()
        wm.header.stamp, wm.header.frame_id = stamp, frame
        wm.wrench.force.x, wm.wrench.force.y, wm.wrench.force.z = w[:3]
        wm.wrench.torque.x, wm.wrench.torque.y, wm.wrench.torque.z = w[3:]
        self._pub_wrench.publish(wm)
        if self._ref is not None:
            self._pub_ref.publish(Point(x=self._ref[0], y=self._ref[1], z=self._ref[2]))
        state = 'ERROR: ' + self._error if self._error else (
            'enabled' if self._enabled else 'disabled')
        self._pub_status.publish(String(data=state))

    def shutdown(self):
        if self._enabled:
            self._disable('node shutting down')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FrankaImpedance()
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
