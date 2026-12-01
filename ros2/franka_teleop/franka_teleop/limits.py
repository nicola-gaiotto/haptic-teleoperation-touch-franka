# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""
Pure functions (no ROS, no franky) that turn a velocity command into a safe linear velocity
of the Franka end effector. Kept separate so that they can be unit-tested without a robot.

The Twist is read in the OPERATOR frame (usual ROS convention: x forward = away from the
operator, y left, z up), so that the keys of teleop_twist_keyboard follow the operator's view:
i/, = away/towards, j/l (turn) = left/right, t/b = up/down.
It is then rotated about z by operator_yaw_deg into the robot base frame (fr3_link0).
Measured in the lab (2026-11-02): from the operator's position, base +x = operator's right and
base +y = away from the operator, i.e. operator_yaw_deg = 90.
"""
import math


def twist_to_velocity(linear, angular_z, linear_scale, lateral_from_angular, angular_scale,
                      operator_yaw_deg=0.0):
    """Velocity [m/s] in the robot base frame from the fields of a geometry_msgs/Twist given
    in the operator frame. operator_yaw_deg: angle of the operator's forward direction measured
    from base +x towards base +y."""
    fx = linear[0] * linear_scale       # forward (away from the operator)
    fy = linear[1] * linear_scale       # left
    vz = linear[2] * linear_scale
    if lateral_from_angular:
        fy += angular_z * angular_scale     # j (turn left, +angular.z) -> move left
    c = math.cos(math.radians(operator_yaw_deg))
    s = math.sin(math.radians(operator_yaw_deg))
    return [c * fx - s * fy, s * fx + c * fy, vz]


def clamp_speed(vel, max_speed):
    """Scale the velocity down so that its norm is at most max_speed [m/s]."""
    norm = math.sqrt(sum(v * v for v in vel))
    if norm <= max_speed or norm == 0.0:
        return list(vel)
    k = max_speed / norm
    return [v * k for v in vel]


def apply_workspace(vel, position, centre, half_size):
    """Zero the velocity components that would move the end effector further out of the box
    centre +- half_size (per axis). Motion back towards the inside is always allowed.
    An axis with half_size <= 0 is not limited."""
    out = list(vel)
    for i in range(3):
        if half_size[i] <= 0.0:
            continue
        offset = position[i] - centre[i]
        if offset >= half_size[i] and out[i] > 0.0:
            out[i] = 0.0
        elif offset <= -half_size[i] and out[i] < 0.0:
            out[i] = 0.0
    return out


def ramp_velocity(prev, desired, max_accel, dt):
    """Move from prev towards desired by at most max_accel * dt (vector norm) [m/s].
    max_accel <= 0 = off. Smooths the steps between consecutive velocity commands (lab
    2026-11-24: steps at 50 Hz were heard as noise and a large step triggered the libfranka
    'joint_velocity_discontinuity' reflex)."""
    if max_accel <= 0.0 or dt <= 0.0:
        return list(desired)
    d = [b - a for a, b in zip(prev, desired)]
    n = math.sqrt(sum(v * v for v in d))
    step = max_accel * dt
    if n <= step:
        return list(desired)
    return [a + v * step / n for a, v in zip(prev, d)]


def limit_target_into_contact(target, position, f_env, limit):
    """Position-mode version of limit_contact: if |f_env| > limit, remove the component of
    (target - position) that points further into the contact (against f_env)."""
    n = math.sqrt(sum(f * f for f in f_env))
    if limit <= 0.0 or n <= limit:
        return list(target), False
    u = [f / n for f in f_env]
    d = [t - p for t, p in zip(target, position)]
    dn = sum(a * b for a, b in zip(d, u))
    if dn >= 0.0:
        return list(target), False
    return [p + a - dn * c for p, a, c in zip(position, d, u)], True


def is_zero(vel, eps=1e-6):
    return all(abs(v) < eps for v in vel)


def clip_to_box(point, centre, half_size):
    """Clip a point [m] per axis into the box centre +- half_size (half_size <= 0: no limit)."""
    return [point[i] if half_size[i] <= 0.0 else
            min(max(point[i], centre[i] - half_size[i]), centre[i] + half_size[i])
            for i in range(3)]


def apply_floor(vel, position, min_z):
    """Block downward motion when the end effector is at or below min_z [m] (base frame).
    min_z None = off. Motion up and sideways stays allowed."""
    out = list(vel)
    if min_z is not None and position[2] <= min_z and out[2] < 0.0:
        out[2] = 0.0
    return out


def position_to_velocity(target, position, gain, deadband=0.0):
    """Proportional position loop: velocity [m/s] = gain [1/s] * (target - position).
    Inside the deadband [m] (distance to the target) the velocity is zero, so that the robot
    does not keep sending tiny motions while it holds still. The speed limit is applied
    afterwards with clamp_speed."""
    err = [target[i] - position[i] for i in range(3)]
    if math.sqrt(sum(e * e for e in err)) <= deadband:
        return [0.0, 0.0, 0.0]
    return [gain * e for e in err]


def limit_contact(vel, f_env, limit, backoff_gain=0.0, max_backoff=0.005,
                  release_margin=0.0, latched=False):
    """Stop pushing into a contact.

    f_env: force the environment applies to the end effector [N] (base frame), i.e.
    -(O_F_ext_hat_K - bias). If its norm exceeds `limit` and `vel` pushes against it, the
    velocity component that moves against it (further into the contact) is removed; motion
    away from the contact and sideways stays allowed. With backoff_gain > 0 [m/s per N], a
    velocity backoff_gain * (|f_env| - limit) away from the contact (at most max_backoff
    [m/s]) is added, so the force goes back towards the limit instead of staying above it
    (lab 2026-11-20, bag contact5_1629: without it the force reached 14.7 N with a 10 N
    limit). Once limited (`latched`, the previous result), motion into the contact stays
    blocked until the force drops below limit - release_margin or the command moves away:
    without this hysteresis the robot alternated between full speed and stop around the limit
    (lab 2026-11-20, bag contact6_1637: 1 Hz, force 10 -> 16 N). Returns (velocity, limited).
    """
    n = math.sqrt(sum(f * f for f in f_env))
    threshold = limit - max(release_margin, 0.0) if latched else limit
    if limit <= 0.0 or n <= threshold or n == 0.0:
        return list(vel), False
    u = [f / n for f in f_env]
    vn = sum(v * c for v, c in zip(vel, u))
    if vn >= 0.0:
        return list(vel), False
    away = min(max(backoff_gain, 0.0) * max(n - limit, 0.0), max(max_backoff, 0.0))
    return [v + (away - vn) * c for v, c in zip(vel, u)], True


def limit_offset(target, position, max_offset):
    """Move target towards position so that it is at most max_offset [m] away (no limit if
    max_offset <= 0). In impedance mode the spring force is stiffness x offset, so this bounds
    the force the robot can apply, in free motion and in contact."""
    d = [t - p for t, p in zip(target, position)]
    n = math.sqrt(sum(v * v for v in d))
    if max_offset <= 0.0 or n <= max_offset:
        return list(target)
    k = max_offset / n
    return [p + k * v for p, v in zip(position, d)]


def admittance_velocity(f_env, damping, deadband=0.0):
    """Admittance: velocity [m/s] the robot yields to the environment force f_env [N] (base
    frame), v = (|f| - deadband) / damping along f (zero below deadband or if damping <= 0).
    Added to the position loop v = gain * (target - position), the robot in steady contact
    pushes with |f| = damping * gain * |target - position|: a virtual spring of stiffness
    damping x gain [N/m], made with the proven velocity mode (lab 2026-11-30, imp6a: the
    libfranka internal Cartesian impedance left the robot rigid, about 12000 N/m with K=200).
    The deadband hides the bias of the force estimate in free motion (about 1-4 N)."""
    n = math.sqrt(sum(f * f for f in f_env))
    if damping <= 0.0 or n <= max(deadband, 0.0):
        return [0.0, 0.0, 0.0]
    k = (n - max(deadband, 0.0)) / (n * damping)
    return [k * f for f in f_env]


def deadband_force(f, deadband):
    """Smooth dead zone on the force norm: zero below deadband, (|f| - deadband) along f
    above it (no step at the threshold)."""
    n = math.sqrt(sum(v * v for v in f))
    if n <= max(deadband, 0.0) or n == 0.0:
        return [0.0, 0.0, 0.0]
    k = (n - max(deadband, 0.0)) / n
    return [k * v for v in f]


class Admittance:
    """Second-order admittance for the robot reference x_r (pure math, unit-tested):

        M * a + D * v + K * (x_r - target) = f_env

    as in Pagliara et al. (CASE 2024, Eq. 7): virtual mass M [kg], damping D [N s/m], stiffness
    K [N/m]; f_env = force of the environment on the robot [N], base frame. The acceleration is
    limited to max_accel and its change to max_jerk (Omarali et al., TAROS 2019, keep the
    Franka velocity, acceleration and jerk limits), so a short spike of the force estimate
    cannot change the commanded velocity at once (lab 2026-11-30, adm2: with a first-order
    admittance a 5-7.5 N spike during braking caused 'joint_velocity_discontinuity').
    Steady state in contact: f_env = K * (target - x_r).
    """

    def __init__(self):
        self.x = None
        self.v = [0.0, 0.0, 0.0]
        self.a = [0.0, 0.0, 0.0]

    def reset(self, position):
        self.x = list(position)
        self.v = [0.0, 0.0, 0.0]
        self.a = [0.0, 0.0, 0.0]

    def step(self, target, f_env, mass, damping, stiffness, dt, max_speed=0.0,
             max_accel=0.0, max_jerk=0.0):
        # Damping and stiffness implicit (backward Euler): with explicit Euler, D dt / M >= 2
        # (e.g. D 300, M 3, dt 0.02) makes the velocity alternate sign at every step.
        k = dt / mass
        den = 1.0 + k * damping + k * dt * stiffness
        v_new = [(v + k * (f - stiffness * (x + v * dt - t))) / den
                 for f, v, x, t in zip(f_env, self.v, self.x, target)]
        a = [(n - o) / dt for n, o in zip(v_new, self.v)]
        if max_jerk > 0.0:
            da = [n - o for n, o in zip(a, self.a)]
            a = [o + d for o, d in zip(self.a, _clip_norm(da, max_jerk * dt))]
        if max_accel > 0.0:
            a = _clip_norm(a, max_accel)
        v = [v + ai * dt for v, ai in zip(self.v, a)]
        if max_speed > 0.0:
            v = _clip_norm(v, max_speed)
        self.a = a
        self.v = v
        self.x = [x + vi * dt for x, vi in zip(self.x, v)]
        return list(self.x), list(self.v)


def _clip_norm(vec, limit):
    n = math.sqrt(sum(v * v for v in vec))
    if n <= limit or n == 0.0:
        return list(vec)
    return [v * limit / n for v in vec]
