# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
Thin wrapper around franky (no ROS here), used by the franka_teleop node.

Commanding principle: every call to send_velocity() starts a short CartesianVelocityMotion
(asynchronous) that replaces the previous one. franky ramps to the commanded velocity, holds
it for `motion_duration_ms` and then decelerates to zero. If the caller stops sending (key
released, node stuck, ...) the robot therefore stops by itself shortly after.
Measured in franky-sim (2026-11-01): 2 cm/s, renewed every 50 ms with 150 ms motions ->
smooth motion; after the last command vx goes to 0 within ~0.2 s.

simulate=True starts franky-sim (MuJoCo) in this process instead of connecting to a robot.
"""
import contextlib

import franky


class FrankyArm:

    def __init__(self, robot_ip, simulate=False, visualize=True, dynamics_factor=0.05,
                 torque_thresholds=None, force_thresholds=None, motion_duration_ms=150,
                 cartesian_impedance=None):
        self._stack = contextlib.ExitStack()
        self._duration = franky.Duration(int(motion_duration_ms))
        if simulate:
            # Imported here so that the real-robot setup does not need franky-sim.
            from franky_sim import SimulationServer
            from franky_sim.mujoco_simulator import MujocoSimulator
            sim = self._stack.enter_context(MujocoSimulator(enable_visualization=visualize))
            model = sim.add_robot()
            server = self._stack.enter_context(SimulationServer(sim))
            server.run_async()
            self.robot = franky.Robot(model.hostname,
                                      realtime_config=franky.RealtimeConfig.Ignore)
        else:
            # RealtimeConfig.Enforce (default): fails if the PC has no real-time kernel.
            if cartesian_impedance:
                # libfranka's internal controller in Cartesian impedance mode, with the given
                # stiffness [N/m x3, N m/rad x3]: pose/velocity motions stay smooth (motion
                # generator), but the robot complies when blocked.
                self.robot = franky.Robot(robot_ip,
                                          controller_mode=franky.ControllerMode.CartesianImpedance)
            else:
                self.robot = franky.Robot(robot_ip)
        self.robot.relative_dynamics_factor = float(dynamics_factor)
        if cartesian_impedance and not simulate:
            self.robot.set_cartesian_impedance([float(v) for v in cartesian_impedance])
        if torque_thresholds is not None and force_thresholds is not None:
            self.robot.set_collision_behavior(list(torque_thresholds), list(force_thresholds))

    # ------------------------------------------------------------------ commands
    def send_velocity(self, linear):
        """Start (or replace) a short Cartesian velocity motion, orientation kept fixed.
        Raises the exception of a previous asynchronous motion if it failed."""
        motion = franky.CartesianVelocityMotion(
            franky.Twist(list(linear), [0.0, 0.0, 0.0]), duration=self._duration)
        self.robot.move(motion, asynchronous=True)

    def send_pose(self, position, quaternion):
        """Start (or replace) a Cartesian motion to the absolute pose position [m] (base
        frame) with orientation quaternion [x, y, z, w]. franky plans a smooth (jerk-limited)
        trajectory from the current state, also when it replaces a running motion, so the
        target can be updated at every tick. Raises a stored motion exception, if any."""
        import numpy as np
        target = franky.Affine(np.array(position, dtype=float), np.array(quaternion, dtype=float))
        motion = franky.CartesianMotion(target, franky.ReferenceType.Absolute)
        self.robot.move(motion, asynchronous=True)

    def send_impedance(self, position, quaternion, translational_stiffness,
                       rotational_stiffness, exponential_decay):
        """Start (or replace) a Cartesian impedance motion towards the absolute pose
        position [m] / quaternion [x, y, z, w]. The robot is pulled to the pose by a virtual
        spring (translational_stiffness [N/m], rotational_stiffness [N m/rad]) with critical
        damping, computed by franky from joint torques at 1 kHz; the target is low-pass filtered
        inside franky (exponential_decay per 1 ms step). The motion has no end: it keeps
        holding the last pose until replaced. Raises a stored motion exception, if any."""
        import numpy as np
        target = franky.Affine(np.array(position, dtype=float), np.array(quaternion, dtype=float))
        motion = franky.ExponentialImpedanceMotion(
            target, franky.ReferenceType.Absolute,
            translational_stiffness=float(translational_stiffness),
            rotational_stiffness=float(rotational_stiffness),
            exponential_decay=float(exponential_decay))
        self.robot.move(motion, asynchronous=True)

    def move_joints(self, q):
        """Blocking joint motion to the absolute joint positions q [rad] (7 values), at the
        global dynamics factor. Used to start teleoperation from a well-conditioned pose."""
        self.robot.move(franky.JointMotion([float(v) for v in q]))

    def joints(self):
        return [float(v) for v in self.robot.current_joint_state.position]

    def stop(self):
        """Command zero velocity (smooth stop). Raises a stored motion exception, if any."""
        self.send_velocity([0.0, 0.0, 0.0])

    def wait(self):
        """Wait for the current motion to end; raises its exception if it failed."""
        self.robot.join_motion()

    def recover(self):
        self.robot.recover_from_errors()

    # ------------------------------------------------------------------ state
    def pose(self):
        """(translation [x, y, z] in metres, quaternion [x, y, z, w]) of the end effector."""
        p = self.robot.current_cartesian_state.pose.end_effector_pose
        return [float(v) for v in p.translation], [float(v) for v in p.quaternion]

    def velocity(self):
        """Measured end-effector linear velocity [m/s], base frame."""
        tw = self.robot.current_cartesian_state.velocity.end_effector_twist
        return [float(v) for v in tw.linear]

    def commanded_position(self):
        """Last end-effector position commanded by the motion generator (O_T_EE_c) [m]: the
        reference the internal controller pulls the robot towards."""
        return [float(v) for v in self.robot.state.O_T_EE_c.translation]

    def desired_position(self):
        """Desired end-effector position used by the controller (O_T_EE_d) [m]."""
        return [float(v) for v in self.robot.state.O_T_EE_d.translation]

    def external_wrench(self):
        """Estimated external wrench on the end effector, O_F_ext_hat_K: [Fx, Fy, Fz] in N
        and [Mx, My, Mz] in N m, base frame (libfranka convention)."""
        return [float(v) for v in self.robot.state.O_F_ext_hat_K]

    def has_errors(self):
        return bool(self.robot.has_errors)

    def close(self):
        with contextlib.suppress(Exception):
            self.robot.join_motion()
        self._stack.close()


class FrankyGripper:
    """Franka Hand through franky.Gripper (separate connection, no ROS here).

    close() grasps whatever is between the fingers: target width 0 with a large outer
    tolerance, so the grasp succeeds for any object narrower than the opening and the
    fingers hold it with `force`. open() moves to the maximum width. Both are asynchronous;
    busy() tells whether the last command is still running and result() returns its outcome.
    """

    def __init__(self, robot_ip):
        self.gripper = franky.Gripper(robot_ip)
        self._future = None

    def busy(self):
        return self._future is not None and not self._future.wait(0.0)

    def result(self):
        """True/False for the last finished command (then cleared), None otherwise."""
        if self._future is None or not self._future.wait(0.0):
            return None
        ok = bool(self._future.get())
        self._future = None
        return ok

    def close(self, speed, force, epsilon_outer=0.1):
        self._future = self.gripper.grasp_async(0.0, float(speed), float(force),
                                                epsilon_inner=0.005,
                                                epsilon_outer=float(epsilon_outer))

    def open(self, speed):
        self._future = self.gripper.open_async(float(speed))

    def width(self):
        return float(self.gripper.width)
