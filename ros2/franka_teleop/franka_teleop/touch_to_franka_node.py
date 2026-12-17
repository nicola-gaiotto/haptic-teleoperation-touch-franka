#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
touch_to_franka - position teleoperation: the Touch stylus moves the Franka end effector.

    touch_raw_driver --/touch/pose--> touch_to_franka --/franka/target (Point)--> franka_teleop
    franka_teleop ---/franka/pose---^

    p_target = p_franka0 + scale * (p_touch - p_touch0)      (position only, orientation fixed)

Clutch (std_msgs/Bool on clutch_topic):
  - true  = ENGAGE: p_touch0 and p_franka0 are stored, so the robot never jumps;
  - false = RELEASE: one zero Twist is sent on /franka/cmd_vel, the robot stops at once and
    the stylus can be repositioned.
The clutch is released automatically if /touch/pose stops arriving (touch_timeout); it must
then be engaged again by hand. Speed limit, workspace box, timeout and enable stay in
franka_teleop: this node only computes the target.

Topics:
  subscribes  /touch/pose        geometry_msgs/PoseStamped (touch_base: x right, y forward, z up)
  subscribes  /franka/pose       geometry_msgs/PoseStamped (robot base frame)
  subscribes  <clutch_topic>     std_msgs/Bool   (default /touch_to_franka/clutch)
  subscribes  /touch/buttons     sensor_msgs/Joy (if buttons_enabled): hold clutch_button =
                                 clutch engaged; each press of gripper_button toggles the gripper
  publishes   <gripper_topic>    std_msgs/Bool (default /franka/gripper), true = close
  publishes   <target_topic>     geometry_msgs/Point (default /franka/target), at `rate`
  publishes   /franka/cmd_vel    geometry_msgs/Twist (zero, once, on release)
  publishes   /touch_to_franka/status  std_msgs/String  'released' or 'engaged'
  subscribes  /franka/workspace_centre  geometry_msgs/Point (centre of the franka_teleop box)
  subscribes  /franka/status     std_msgs/String: robot ERROR, or enabled -> disabled, releases
                                 the clutch (also a latched one)
  publishes   /touch/force       geometry_msgs/Vector3Stamped, virtual walls (if walls_enabled)

Virtual walls (walls_enabled): while engaged, if the target leaves the franka_teleop box
(centre from /franka/workspace_centre, half size wall_half_size), a spring force
-wall_stiffness * excess is sent to the Touch (touch_raw_driver in 'force' mode), limited to
wall_max_force.
Force feedback (force_feedback_enabled): the FR3 external force (/franka/wrench_ext) minus its
value at engage time, with the sign of the force the environment applies to the robot, low-pass
filtered, with a dead zone and scaled by ff_gain (mapping.ForceFeedback), is added to the wall
force. Position-position coupling (pp_enabled): the stylus is pulled towards the robot's
actual position, F = pp_stiffness * (robot - target) mapped to the stylus, with a dead zone
pp_deadband (mapping.coupling_force); needs /franka/pose at a high rate (franka_teleop
state_rate 100). The total is limited to max_force. fake_franka: no robot needed; the Franka position is wall_centre (for tests
of the walls with the Touch only; nothing listens to /franka/target).

Injected time delay (delay study, professor 2026-12-14): delay_forward [s] delays the target
sent to the robot (Touch -> robot), delay_backward [s] delays the robot position used by the
position-position coupling (robot -> Touch). Both 0 by default, at most 1 s, and can be changed
live with `ros2 param set`. The undelayed target is always published on
/touch_to_franka/target_local, so the effect of the delay can be measured from a bag. The clutch
release and the stop on /franka/cmd_vel are never delayed.

Energy tank (tank_enabled, default off): the force sent to the Touch may give the stylus at
most the energy in a small tank (tank_energy_max [J], refilled at tank_refill_power [W] and by
the energy the operator puts into the coupling), so a delayed coupling cannot pump the free
stylus into an oscillation (mapping.EnergyTank). Tank state on /touch_to_franka/energy.

Parameters: see config/touch_to_franka.yaml.
"""
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist, Vector3Stamped, WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from franka_teleop.mapping import (ClutchMapping, DelayLine, EnergyTank, ForceFeedback,
                                   StylusButtons, coupling_force, limit_norm, wall_force)


class TouchToFranka(Node):

    def __init__(self):
        super().__init__('touch_to_franka')
        self.declare_parameter('scale', 1.0)
        self.declare_parameter('yaw_deg', 0.0)
        self.declare_parameter('rate', 100.0)
        self.declare_parameter('touch_timeout', 0.1)
        self.declare_parameter('franka_timeout', 0.5)
        self.declare_parameter('clutch_topic', '/touch_to_franka/clutch')
        self.declare_parameter('target_topic', '/franka/target')
        self.declare_parameter('walls_enabled', False)
        self.declare_parameter('wall_stiffness', 100.0)        # [N/m]
        self.declare_parameter('wall_max_force', 0.5)          # [N]
        self.declare_parameter('wall_half_size', [0.10, 0.10, 0.10])   # [m], as franka_teleop
        self.declare_parameter('fake_franka', False)
        self.declare_parameter('wall_centre', [0.307, 0.0, 0.487])     # [m], ready pose
        self.declare_parameter('force_feedback_enabled', False)
        self.declare_parameter('ff_gain', 0.03)               # Touch N per robot N
        self.declare_parameter('ff_deadband', 0.5)            # [N] robot side
        self.declare_parameter('ff_filter_alpha', 0.2)        # low-pass, per wrench sample
        self.declare_parameter('max_force', 1.0)              # [N] total on the Touch (= driver max_force)
        self.declare_parameter('wrench_timeout', 0.1)         # [s]
        # Position-position coupling (tutor 2026-11-24): F = k * (robot - target) at the stylus
        self.declare_parameter('pp_enabled', False)
        self.declare_parameter('pp_stiffness', 100.0)         # [N/m] at the stylus
        self.declare_parameter('pp_deadband', 0.003)          # [m] tracking error, robot side
        self.declare_parameter('pp_timeout', 0.05)            # [s] max age of /franka/pose
        # Damping on the tracking-error rate [N s/m at the stylus] (0 = off), 2026-12-01:
        # F = pp_stiffness * e + pp_damping * de/dt (Pagliara et al. 2024/2025).
        self.declare_parameter('pp_damping', 1.5)
        self.declare_parameter('pp_rate_filter_tau', 0.02)    # [s] low-pass of de/dt
        # Low-pass on the target from the stylus [s] (0 = off), 2026-12-01: Omarali et al.
        # (TAROS 2019) filter the Touch position, Pagliara et al. 2025 use a 2 Hz tremor
        # filter. Each 0.01 s of time constant adds about 0.01 s of lag.
        self.declare_parameter('target_filter_tau', 0.0)
        # Stylus buttons (/touch/buttons from touch_raw_driver): hold one as clutch, press the
        # other to toggle the gripper (published on gripper_topic for franka_teleop).
        self.declare_parameter('buttons_enabled', False)
        self.declare_parameter('clutch_button', 0)            # 0 = button 1, near the tip
        self.declare_parameter('gripper_button', 1)
        # Double click on the clutch button latches the clutch until the next press [s]
        # (0 = off). For the bilateral demo: stylus left free, robot pushed by hand.
        self.declare_parameter('clutch_double_click', 0.3)
        self.declare_parameter('gripper_topic', '/franka/gripper')
        # Injected time delays [s] (0 = off, max 1 s): see the module docstring.
        self.declare_parameter('delay_forward', 0.0)
        self.declare_parameter('delay_backward', 0.0)
        # Energy tank on the stylus port (mapping.EnergyTank): limits the energy the coupling
        # can give to the stylus, against the free-stylus oscillation with delay. Off by default.
        self.declare_parameter('tank_enabled', False)
        self.declare_parameter('tank_energy_max', 0.02)        # [J]
        self.declare_parameter('tank_refill_power', 0.05)      # [W]

        self._map = ClutchMapping(float(self.get_parameter('scale').value),
                                  float(self.get_parameter('yaw_deg').value))
        self._touch = None           # (position, monotonic time)
        self._franka = None
        self._centre = None          # (position, monotonic time) from franka_teleop
        self._wall_active = False
        self._wrench = None          # (force [N], monotonic time)
        self._ff = ForceFeedback(
            float(self.get_parameter('ff_gain').value),
            float(self.get_parameter('ff_deadband').value),
            float(self.get_parameter('ff_filter_alpha').value),
            float(self.get_parameter('max_force').value),
            self._map.yaw_deg)
        self._ff_force = [0.0, 0.0, 0.0]
        self._err_prev = None
        self._err_rate = [0.0, 0.0, 0.0]
        self._target_filt = None
        self._fwd = DelayLine()      # local target -> robot
        self._bwd = DelayLine()      # robot pose -> coupling force
        self._tank = EnergyTank(float(self.get_parameter('tank_energy_max').value),
                                float(self.get_parameter('tank_refill_power').value))
        self._stylus_prev = None     # (position [m], time [s]) for the stylus velocity
        self._stylus_vel = [0.0, 0.0, 0.0]
        self._last_tick = None

        self.create_subscription(PoseStamped, '/touch/pose', self._on_touch, 10)
        self.create_subscription(PoseStamped, '/franka/pose', self._on_franka, 10)
        self.create_subscription(Bool, str(self.get_parameter('clutch_topic').value),
                                 self._on_clutch, 10)
        self._pub_target = self.create_publisher(
            Point, str(self.get_parameter('target_topic').value), 10)
        self._pub_stop = self.create_publisher(Twist, '/franka/cmd_vel', 10)
        self._pub_status = self.create_publisher(String, '/touch_to_franka/status', 10)
        self._pub_local = self.create_publisher(Point, '/touch_to_franka/target_local', 10)
        # x = tank energy [J], y = power to the stylus before the tank [W], z = force scale
        self._pub_energy = self.create_publisher(Vector3Stamped, '/touch_to_franka/energy', 10)
        self.create_subscription(Point, '/franka/workspace_centre', self._on_centre, 10)
        self._pub_force = self.create_publisher(Vector3Stamped, '/touch/force', 10)
        self.create_subscription(WrenchStamped, '/franka/wrench_ext', self._on_wrench, 10)
        # Robot stopped (reflex) or disabled while engaged -> release, so a latched clutch
        # does not keep pulling the stylus towards a robot that no longer moves.
        self._franka_status = None
        self.create_subscription(String, '/franka/status', self._on_franka_status, 10)
        self._buttons = None
        if bool(self.get_parameter('buttons_enabled').value):
            self._buttons = StylusButtons(
                int(self.get_parameter('clutch_button').value),
                int(self.get_parameter('gripper_button').value),
                float(self.get_parameter('clutch_double_click').value))
            self._pub_gripper = self.create_publisher(
                Bool, str(self.get_parameter('gripper_topic').value), 10)
            self.create_subscription(Joy, '/touch/buttons', self._on_buttons, 10)
            self.get_logger().info(
                f'Stylus buttons: hold button {self._buttons.clutch_index + 1} to move the robot, '
                f'double-click it to keep the clutch engaged until the next press, '
                f'press button {self._buttons.gripper_index + 1} to close/open the gripper.')
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._on_timer)
        self.create_timer(0.2, self._publish_status)
        self.get_logger().info(
            f'Scale {self._map.scale}. Clutch RELEASED: publish true on '
            f"{self.get_parameter('clutch_topic').value} to engage.")

    @staticmethod
    def _position(msg):
        p = msg.pose.position
        return [p.x, p.y, p.z]

    def _on_touch(self, msg):
        self._touch = (self._position(msg), time.monotonic())
        # Stylus velocity [m/s] in touch_base, from the driver time stamps, low-pass 10 ms.
        st = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        t = st if st > 0.0 else self._touch[1]
        prev, self._stylus_prev = self._stylus_prev, (self._touch[0], t)
        if prev is None or not 0.0 < t - prev[1] < 0.1:
            self._stylus_vel = [0.0, 0.0, 0.0]
            return
        dt = t - prev[1]
        k = dt / (0.01 + dt)
        self._stylus_vel = [v + k * ((a - b) / dt - v)
                            for v, a, b in zip(self._stylus_vel, self._touch[0], prev[0])]

    def _on_franka(self, msg):
        self._franka = (self._position(msg), time.monotonic())
        if self._delay('delay_backward') > 0.0:
            self._bwd.push(self._franka[1], self._franka[0])
        else:
            self._bwd.clear()

    def _delay(self, name):
        return min(1.0, max(0.0, float(self.get_parameter(name).value)))

    def _on_centre(self, msg):
        self._centre = ([msg.x, msg.y, msg.z], time.monotonic())

    def _on_wrench(self, msg):
        f = msg.wrench.force
        self._wrench = ([f.x, f.y, f.z], time.monotonic())
        # Gain, dead zone and filter can be changed at runtime with `ros2 param set`.
        self._ff.gain = float(self.get_parameter('ff_gain').value)
        self._ff.deadband = float(self.get_parameter('ff_deadband').value)
        self._ff.alpha = float(self.get_parameter('ff_filter_alpha').value)
        self._ff.max_force = float(self.get_parameter('max_force').value)
        if self._map.engaged:
            self._ff_force = self._ff.update(self._wrench[0])

    def _filtered_target(self, target):
        """First-order low-pass of the target (target_filter_tau), restarted at each engage."""
        tau = float(self.get_parameter('target_filter_tau').value)
        if tau <= 0.0 or self._target_filt is None:
            self._target_filt = list(target)
        else:
            dt = 1.0 / float(self.get_parameter('rate').value)
            k = dt / (tau + dt)
            self._target_filt = [p + k * (t - p) for p, t in zip(self._target_filt, target)]
        return self._target_filt

    def _error_rate(self, target, robot):
        """Low-pass filtered d(robot - target)/dt [m/s] for the pp damping term."""
        now = time.monotonic()
        e = [r - t for r, t in zip(robot, target)]
        prev = self._err_prev
        self._err_prev = (e, now)
        if prev is None or now - prev[1] <= 0.0 or now - prev[1] > 0.2:
            self._err_rate = [0.0, 0.0, 0.0]
            return self._err_rate
        dt = now - prev[1]
        raw = [(a - b) / dt for a, b in zip(e, prev[0])]
        tau = float(self.get_parameter('pp_rate_filter_tau').value)
        k = dt / (tau + dt) if tau > 0.0 else 1.0
        self._err_rate = [p + k * (r - p) for p, r in zip(self._err_rate, raw)]
        return self._err_rate

    def _franka_sample(self):
        if bool(self.get_parameter('fake_franka').value):
            c = [float(v) for v in self.get_parameter('wall_centre').value]
            return (c, time.monotonic())
        return self._franka

    def _wall_centre(self):
        if bool(self.get_parameter('fake_franka').value):
            return [float(v) for v in self.get_parameter('wall_centre').value]
        if self._centre is not None and time.monotonic() - self._centre[1] < 1.0:
            return self._centre[0]
        return None

    def _publish_force(self, f):
        m = Vector3Stamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'touch_base'
        m.vector.x, m.vector.y, m.vector.z = (float(v) for v in f)
        self._pub_force.publish(m)

    def _fresh(self, sample, timeout_param):
        return (sample is not None and
                time.monotonic() - sample[1] < float(self.get_parameter(timeout_param).value))

    def _on_clutch(self, msg):
        if msg.data and not self._map.engaged:
            if not self._fresh(self._touch, 'touch_timeout'):
                self.get_logger().error('Cannot engage: no recent /touch/pose.')
                return
            franka = self._franka_sample()
            if not self._fresh(franka, 'franka_timeout'):
                self.get_logger().error('Cannot engage: no recent /franka/pose.')
                return
            self._map.engage(self._touch[0], franka[0])
            self._target_filt = None
            self._fwd.clear()
            self._tank.reset()
            if bool(self.get_parameter('force_feedback_enabled').value):
                if not self._fresh(self._wrench, 'wrench_timeout'):
                    self._map.release()
                    self.get_logger().error('Cannot engage: force feedback on but no recent '
                                            '/franka/wrench_ext.')
                    return
                self._ff.set_bias(self._wrench[0])
                b = ', '.join(f'{v:+.2f}' for v in self._wrench[0])
                self.get_logger().info(f'Force bias ({b}) N')
            t = ', '.join(f'{v:.3f}' for v in self._touch[0])
            f = ', '.join(f'{v:.3f}' for v in franka[0])
            self.get_logger().info(f'ENGAGED. Touch origin ({t}) m, Franka origin ({f}) m')
        elif not msg.data and self._map.engaged:
            self._release('clutch released')

    def _on_franka_status(self, msg):
        prev, self._franka_status = self._franka_status, msg.data
        if not self._map.engaged:
            return
        if msg.data.startswith('ERROR'):
            self._release('robot error: ' + msg.data[len('ERROR: '):][:80])
        elif prev == 'enabled' and msg.data == 'disabled':
            self._release('robot disabled')

    def _on_buttons(self, msg):
        clutch, grip = self._buttons.update(list(msg.buttons), time.monotonic())
        if clutch is not None:
            self._on_clutch(Bool(data=clutch))
            if clutch and not self._map.engaged:
                self._buttons.unlatch()            # engage refused: no latch either
            elif clutch and self._buttons.latched:
                self.get_logger().info('Clutch LATCHED: stays engaged with the stylus free. '
                                       'Press the clutch button again to release.')
        if grip is not None:
            self._pub_gripper.publish(Bool(data=grip))
            self.get_logger().info('Gripper: ' + ('CLOSE' if grip else 'OPEN'))

    def _release(self, reason):
        self._map.release()
        self._fwd.clear()
        if self._buttons is not None:
            self._buttons.unlatch()
        self._ff.reset()
        self._ff_force = [0.0, 0.0, 0.0]
        self._tank.reset()
        if (bool(self.get_parameter('walls_enabled').value) or
                bool(self.get_parameter('force_feedback_enabled').value) or
                bool(self.get_parameter('pp_enabled').value)):
            self._publish_force([0.0, 0.0, 0.0])
        self._pub_stop.publish(Twist())      # newest input -> franka_teleop stops at once
        self.get_logger().warn(f'RELEASED ({reason}).')

    def _on_timer(self):
        now = time.monotonic()
        dt, self._last_tick = (0.0 if self._last_tick is None else now - self._last_tick), now
        if not self._map.engaged:
            return
        if not self._fresh(self._touch, 'touch_timeout'):
            self._release('no recent /touch/pose')
            return
        x, y, z = self._filtered_target(self._map.target(self._touch[0]))
        self._pub_local.publish(Point(x=x, y=y, z=z))
        d_fwd = self._delay('delay_forward')
        if d_fwd > 0.0:
            now = time.monotonic()
            self._fwd.push(now, (x, y, z))
            sent = self._fwd.get(now, d_fwd)
            if sent is not None:          # nothing to send during the first d_fwd seconds
                xd, yd, zd = sent[0]
                self._pub_target.publish(Point(x=xd, y=yd, z=zd))
        else:
            self._fwd.clear()
            self._pub_target.publish(Point(x=x, y=y, z=z))
        walls = bool(self.get_parameter('walls_enabled').value)
        ff = bool(self.get_parameter('force_feedback_enabled').value)
        pp = bool(self.get_parameter('pp_enabled').value)
        if not (walls or ff or pp):
            return
        f = [0.0, 0.0, 0.0]
        if pp:
            franka = self._franka_sample()
            d_bwd = self._delay('delay_backward')
            if d_bwd > 0.0 and not bool(self.get_parameter('fake_franka').value):
                old = self._bwd.get(time.monotonic(), d_bwd)
                # Freshness is judged on the delayed stream: age minus the injected delay.
                franka = None if old is None else (old[0], old[1] + d_bwd)
            if self._fresh(franka, 'pp_timeout'):
                fc = coupling_force([x, y, z], franka[0],
                                    float(self.get_parameter('pp_stiffness').value),
                                    float(self.get_parameter('pp_deadband').value),
                                    self._map.scale, self._map.yaw_deg,
                                    float(self.get_parameter('max_force').value),
                                    self._error_rate([x, y, z], franka[0]),
                                    float(self.get_parameter('pp_damping').value))
                f = [a + b for a, b in zip(f, fc)]
            else:
                self.get_logger().warn('Position coupling: /franka/pose too old (set franka_teleop '
                                       'state_rate to 100).', throttle_duration_sec=2.0)
        if ff:
            if self._fresh(self._wrench, 'wrench_timeout'):
                f = list(self._ff_force)
            else:
                self.get_logger().warn('No recent /franka/wrench_ext: no force feedback.',
                                       throttle_duration_sec=2.0)
        if walls:
            centre = self._wall_centre()
            if centre is None:
                self.get_logger().warn('Walls: no /franka/workspace_centre (enable franka_teleop).',
                                       throttle_duration_sec=2.0)
                fw = [0.0, 0.0, 0.0]
            else:
                fw = wall_force([x, y, z], centre,
                                [float(v) for v in self.get_parameter('wall_half_size').value],
                                float(self.get_parameter('wall_stiffness').value),
                                self._map.yaw_deg,
                                float(self.get_parameter('wall_max_force').value))
            active = any(v != 0.0 for v in fw)
            if active and not self._wall_active:
                self.get_logger().info('Wall contact: force ('
                                       + ', '.join(f'{v:+.2f}' for v in fw) + ') N')
            self._wall_active = active
            f = [a + b for a, b in zip(f, fw)]
        f = limit_norm(f, float(self.get_parameter('max_force').value))
        if bool(self.get_parameter('tank_enabled').value) and 0.0 < dt < 0.1:
            self._tank.energy_max = float(self.get_parameter('tank_energy_max').value)
            self._tank.refill_power = float(self.get_parameter('tank_refill_power').value)
            power = sum(a * b for a, b in zip(f, self._stylus_vel))
            f = self._tank.limit(f, self._stylus_vel, dt)
            m = Vector3Stamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.vector.x, m.vector.y, m.vector.z = self._tank.energy, power, self._tank.scale
            self._pub_energy.publish(m)
        self._publish_force(f)

    def _publish_status(self):
        self._pub_status.publish(String(data='engaged' if self._map.engaged else 'released'))

    def shutdown(self):
        if self._map.engaged:
            self._release('node shutting down')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TouchToFranka()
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
