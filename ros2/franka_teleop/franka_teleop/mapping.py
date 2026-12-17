# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
Pure position mapping Touch -> Franka with a clutch (no ROS, no robot; unit-tested).

    p_target = p_franka0 + scale * R(yaw) * (p_touch - p_touch0)

p_touch0 and p_franka0 are stored when the clutch is ENGAGED, so engaging never makes the
robot jump: at that instant the target is exactly where the robot is. While the clutch is
released the robot holds still and the stylus can be repositioned.

touch_base (x right, y forward, z up) has the same orientation as the FR3 base seen by the
operator in the lab (x right, y away, z up; measured 2026-11-02), so yaw_deg = 0 by default.
"""
import math
import time


class ClutchMapping:

    def __init__(self, scale=1.0, yaw_deg=0.0):
        self.scale = float(scale)
        self.yaw_deg = float(yaw_deg)
        self._touch0 = None
        self._franka0 = None

    @property
    def engaged(self):
        return self._touch0 is not None

    def engage(self, touch_position, franka_position):
        self._touch0 = list(touch_position)
        self._franka0 = list(franka_position)

    def release(self):
        self._touch0 = None
        self._franka0 = None

    def target(self, touch_position):
        """Franka target [m] in the robot base frame, or None if the clutch is released."""
        if not self.engaged:
            return None
        d = [touch_position[i] - self._touch0[i] for i in range(3)]
        c = math.cos(math.radians(self.yaw_deg))
        s = math.sin(math.radians(self.yaw_deg))
        d = [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]]
        return [self._franka0[i] + self.scale * d[i] for i in range(3)]


def wall_force(target, centre, half_size, stiffness, yaw_deg=0.0, max_force=1.0):
    """Virtual-wall force [N] for the Touch, in touch_base.

    target, centre, half_size: robot base frame [m] (the franka_teleop workspace box).
    Each component of the target outside the box is pushed back with a spring,
    F_robot = -stiffness * excess, then rotated back into touch_base (inverse of the yaw
    used by ClutchMapping) and limited to max_force (norm).
    """
    excess = []
    for p, c, h in zip(target, centre, half_size):
        lo, hi = c - h, c + h
        excess.append(p - hi if p > hi else (p - lo if p < lo else 0.0))
    fr = [-stiffness * e for e in excess]
    c = math.cos(math.radians(yaw_deg))
    s = math.sin(math.radians(yaw_deg))
    f = [c * fr[0] + s * fr[1], -s * fr[0] + c * fr[1], fr[2]]
    n = math.sqrt(sum(v * v for v in f))
    if n > max_force > 0.0:
        f = [v * max_force / n for v in f]
    return f


def coupling_force(target, robot, stiffness, deadband=0.0, scale=1.0, yaw_deg=0.0,
                   max_force=1.0, error_rate=None, damping=0.0):
    """Position-position coupling force [N] for the Touch, in touch_base.

    target, robot: robot base frame [m] (target = where the stylus asks the robot to be).
    The tracking error e = robot - target is mapped back to the stylus (inverse yaw, divided by
    scale) and rendered as a spring F = stiffness * e [N/m at the stylus], so the stylus is
    pulled towards the robot: a robot that lags or is stopped by a contact is felt directly,
    without the F_ext estimate. Smooth dead zone on |e| (deadband [m], robot side); norm
    limited to max_force.

    With damping > 0 [N s/m at the stylus] and error_rate = d(robot - target)/dt [m/s, robot
    base frame], a damping term on the error rate is added outside the dead zone:
    F = stiffness * e + damping * de/dt, the virtual impedance on the motion error of Pagliara
    et al. (CASE 2024, Eq. 12; 2025, Eq. 29) and the PD position-position law of the
    bilateral teleoperation literature.
    """
    er = [r - t for r, t in zip(robot, target)]
    n = math.sqrt(sum(v * v for v in er))
    if n <= deadband or n == 0.0 or scale <= 0.0:
        return [0.0, 0.0, 0.0]
    er = [v * (n - deadband) / n / scale for v in er]
    c = math.cos(math.radians(yaw_deg))
    s = math.sin(math.radians(yaw_deg))
    e = [c * er[0] + s * er[1], -s * er[0] + c * er[1], er[2]]
    f = [stiffness * v for v in e]
    if damping > 0.0 and error_rate is not None:
        r = [v / scale for v in error_rate]
        d = [c * r[0] + s * r[1], -s * r[0] + c * r[1], r[2]]
        f = [a + damping * b for a, b in zip(f, d)]
    return limit_norm(f, max_force)


class ForceFeedback:
    """FR3 external force -> Touch force (pure math, unit-tested).

    O_F_ext_hat_K from libfranka/franky is the force the robot applies to the environment
    (lab 2026-11-17: pushing the end effector down by hand gave Fz up to +9 N). The force the
    environment applies to the robot is its opposite, so the Touch renders

        F_touch = R(yaw)^T * gain * dz(LPF(-(F_ext - F_bias)), deadband)

    F_bias is the reading stored when the clutch is engaged (offset of about 1 N measured at
    rest). The dead zone removes the noise (about +-0.1 N measured at rest); the norm is limited
    to max_force.
    """

    def __init__(self, gain=0.1, deadband=0.5, alpha=0.2, max_force=1.0, yaw_deg=0.0):
        self.gain, self.deadband, self.alpha = float(gain), float(deadband), float(alpha)
        self.max_force, self.yaw_deg = float(max_force), float(yaw_deg)
        self._bias = None
        self._filt = [0.0, 0.0, 0.0]

    def set_bias(self, f_ext):
        self._bias = list(f_ext)
        self._filt = [0.0, 0.0, 0.0]

    def reset(self):
        self._bias = None
        self._filt = [0.0, 0.0, 0.0]

    def update(self, f_ext):
        """New wrench sample (force part, base frame) -> Touch force [N] in touch_base."""
        if self._bias is None:
            return [0.0, 0.0, 0.0]
        env = [-(f - b) for f, b in zip(f_ext, self._bias)]
        self._filt = [v + self.alpha * (e - v) for v, e in zip(self._filt, env)]
        n = math.sqrt(sum(v * v for v in self._filt))
        if n <= self.deadband:
            return [0.0, 0.0, 0.0]
        fr = [v * (n - self.deadband) / n * self.gain for v in self._filt]   # smooth dead zone
        c = math.cos(math.radians(self.yaw_deg))
        s = math.sin(math.radians(self.yaw_deg))
        f = [c * fr[0] + s * fr[1], -s * fr[0] + c * fr[1], fr[2]]
        return limit_norm(f, self.max_force)


def limit_norm(f, max_norm):
    n = math.sqrt(sum(v * v for v in f))
    if n > max_norm > 0.0:
        return [v * max_norm / n for v in f]
    return list(f)


class StylusButtons:
    """Turns the raw stylus button states into clutch and gripper events.

    Clutch button: hold to move the robot (engage on press, release on release), so the
    robot stops as soon as the operator lets go. A double click (second press within
    double_click seconds of a short first click, itself no longer than double_click) latches
    the clutch: it stays engaged after the button
    is released, so the stylus can be left free (bilateral demo: push the robot by hand, the
    stylus follows). The next press releases it. Gripper button: each press toggles the
    gripper between open and closed. update() returns (clutch, gripper): clutch is True or
    False on a change of the clutch state and None otherwise; gripper is True (close) or
    False (open) on a press of the gripper button and None otherwise.
    """

    def __init__(self, clutch_index=0, gripper_index=1, double_click=0.0):
        self.clutch_index = int(clutch_index)
        self.gripper_index = int(gripper_index)
        self.double_click = float(double_click)      # [s], 0 = no latch
        self._prev = None
        self.gripper_closed = False
        self.latched = False
        self._press_start = None       # time of the current/last clutch press
        self._click_end = None         # release time of the last short click
        self._ignore_release = False

    @staticmethod
    def _get(buttons, i):
        return bool(buttons[i]) if 0 <= i < len(buttons) else False

    def unlatch(self):
        """Forget the latch (call when the clutch is released for another reason)."""
        self.latched = False

    def _clutch_event(self, clutch, now):
        if clutch == self._prev[0]:
            return None
        if clutch:                                   # press
            if self.latched:                         # press while latched -> release
                self.latched = False
                self._ignore_release = True
                self._click_end = None
                return False
            if (self.double_click > 0.0 and self._click_end is not None and
                    now - self._click_end <= self.double_click):
                self.latched = True
                self._click_end = None
            self._press_start = now
            return True
        # release
        if self.latched or self._ignore_release:     # latched, or the press that unlatched
            self._ignore_release = False
            return None
        short = (self._press_start is not None and
                 now - self._press_start <= self.double_click)
        self._click_end = now if short else None     # a long hold never starts a latch
        return False

    def update(self, buttons, now=None):
        if now is None:
            now = time.monotonic()
        clutch = self._get(buttons, self.clutch_index)
        grip = self._get(buttons, self.gripper_index)
        if self._prev is None:
            # First message: report a held clutch, never toggle the gripper.
            self._prev = (clutch, grip)
            if clutch:
                self._press_start = now
            return (True if clutch else None), None
        clutch_event = self._clutch_event(clutch, now)
        grip_event = None
        if grip and not self._prev[1]:
            self.gripper_closed = not self.gripper_closed
            grip_event = self.gripper_closed
        self._prev = (clutch, grip)
        return clutch_event, grip_event


class DelayLine:
    """Constant time delay for a stream of samples (lab 2026-12-14, delay study).

    push(t, value) stores a sample received at time t; get(now, delay) returns the newest
    sample received at least `delay` seconds before `now` as (value, t), or None if there is
    none yet. Older samples are dropped as they become unreachable."""

    def __init__(self):
        self._buf = []

    def clear(self):
        self._buf = []

    def push(self, t, value):
        self._buf.append((t, value))

    def get(self, now, delay):
        limit = now - max(0.0, delay)
        i = -1
        for k, (t, _) in enumerate(self._buf):
            if t <= limit:
                i = k
            else:
                break
        if i < 0:
            return None
        if i > 0:
            del self._buf[:i]
        t, value = self._buf[0]
        return value, t



class EnergyTank:
    """Energy tank on the stylus port, a passivity layer for the delayed coupling (pure math,
    unit-tested).

    Time-domain passivity observer (Hannaford and Ryu, IEEE TRA 2002) with an energy tank as in
    the two-layer approach of Franken, Stramigioli et al. (IEEE T-RO 2011). The force F sent to
    the Touch and the stylus velocity v give the power the coupling delivers to the stylus,
    P = F . v. The tank holds the energy the coupling may still give to the stylus:

        E(k) = min(E(k-1) + refill_power dt - P(k) dt, energy_max).

    Energy the stylus puts into the coupling (operator pushing against the spring) fills the
    tank; a small refill_power stands for the energy that enters from the robot side (a hand
    pushing the robot, the robot following the stylus), which this one-port observer does not
    measure. When a step would take more than E, the force is scaled down so that it takes
    exactly E: only the part of the force that injects energy is reduced, no damping force is
    added, so it also works when the Touch force is saturated.

    energy_max bounds what the stylus gets back after pushing into the spring: with the force
    saturated at 1.5 N, a stylus pushed 5 cm into a contact stores 0.075 J but gets back at
    most energy_max plus the refill, so a contact can feel less springy when the stylus is let
    go. Raise energy_max if that matters more than the delay.

    Replay of the lab recordings of 2026-12-15 (energy_max 0.02 J, refill 0.05 W): the force
    would have been cut only during the free-stylus oscillations (about 1 W injected at the
    peaks), never in stable releases, free motion or the bilateral hand-push video (below
    0.02 W).
    """

    def __init__(self, energy_max=0.02, refill_power=0.05):
        self.energy_max = float(energy_max)       # [J]
        self.refill_power = float(refill_power)   # [W]
        self.energy = self.energy_max
        self.scale = 1.0                          # last force scale (1 = force unchanged)

    def reset(self):
        self.energy = self.energy_max
        self.scale = 1.0

    def limit(self, force, velocity, dt):
        """Force [N] to send this step, after the energy check; updates the tank."""
        self.energy = min(self.energy + self.refill_power * dt, self.energy_max)
        work = sum(f * v for f, v in zip(force, velocity)) * dt     # energy given to the stylus
        self.scale = 1.0
        if work > self.energy:
            self.scale = max(self.energy, 0.0) / work
            force = [f * self.scale for f in force]
            work = self.energy
        self.energy = min(self.energy - work, self.energy_max)
        return force
