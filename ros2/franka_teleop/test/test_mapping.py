# SPDX-License-Identifier: MIT
from franka_teleop.mapping import ClutchMapping


def _close(a, b):
    return all(abs(x - y) < 1e-12 for x, y in zip(a, b))


def test_released_gives_no_target():
    m = ClutchMapping()
    assert not m.engaged and m.target([0.0, 0.0, 0.0]) is None


def test_engage_does_not_jump():
    m = ClutchMapping(scale=2.0)
    m.engage([0.01, 0.02, -0.03], [0.31, 0.0, 0.49])
    assert _close(m.target([0.01, 0.02, -0.03]), [0.31, 0.0, 0.49])


def test_scaled_displacement_same_axes():
    m = ClutchMapping(scale=1.5)
    m.engage([0.0, 0.0, 0.0], [0.31, 0.0, 0.49])
    # stylus 2 cm right, 1 cm forward, 1 cm down -> robot 3 cm +x, 1.5 cm +y, 1.5 cm -z
    assert _close(m.target([0.02, 0.01, -0.01]), [0.34, 0.015, 0.475])


def test_reclutch_moves_origin():
    m = ClutchMapping()
    m.engage([0.0, 0.0, 0.0], [0.3, 0.0, 0.5])
    m.release()
    assert m.target([0.05, 0.0, 0.0]) is None
    m.engage([-0.05, 0.0, 0.0], [0.35, 0.0, 0.5])      # stylus back left, robot stayed right
    assert _close(m.target([-0.03, 0.0, 0.0]), [0.37, 0.0, 0.5])


def test_yaw():
    m = ClutchMapping(yaw_deg=90.0)
    m.engage([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert _close(m.target([0.01, 0.0, 0.0]), [0.0, 0.01, 0.0])


def test_wall_inside_box_is_zero():
    from franka_teleop.mapping import wall_force
    f = wall_force([0.35, 0.05, 0.45], [0.307, 0.0, 0.487], [0.1] * 3, 100.0)
    assert _close(f, [0.0, 0.0, 0.0])


def test_wall_pushes_back_inside():
    from franka_teleop.mapping import wall_force
    # 5 mm beyond +x and 3 mm below -z, K = 100 N/m -> (-0.5, 0, +0.3) N
    f = wall_force([0.412, 0.0, 0.384], [0.307, 0.0, 0.487], [0.1] * 3, 100.0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(f, [-0.5, 0.0, 0.3]))


def test_wall_force_limited_and_rotated():
    from franka_teleop.mapping import ClutchMapping, wall_force
    f = wall_force([0.0, 0.2, 0.0], [0.0, 0.0, 0.0], [0.1] * 3, 100.0, max_force=1.0)
    assert _close(f, [0.0, -1.0, 0.0])
    # With yaw 90 deg, stylus +x maps to robot +y: a wall at robot +y pushes stylus -x.
    m = ClutchMapping(yaw_deg=90.0)
    m.engage([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    t = m.target([0.12, 0.0, 0.0])
    f = wall_force(t, [0.0, 0.0, 0.0], [0.1] * 3, 10.0, yaw_deg=90.0)
    assert f[0] < 0 and abs(f[1]) < 1e-9


def test_force_feedback_sign_bias_deadband():
    from franka_teleop.mapping import ForceFeedback
    ff = ForceFeedback(gain=0.1, deadband=0.5, alpha=1.0, max_force=1.0)
    rest = [-0.9, 0.6, 0.6]
    assert ff.update(rest) == [0.0, 0.0, 0.0]          # no bias yet -> no force
    ff.set_bias(rest)
    assert _close(ff.update([-0.8, 0.5, 0.7]), [0.0, 0.0, 0.0])   # noise inside dead zone
    # Hand pushing the end effector DOWN (lab: reading Fz = bias + 8.5 N) -> Touch pushed DOWN
    f = ff.update([-0.9, 0.6, 0.6 + 8.5])
    assert abs(f[0]) < 1e-12 and abs(f[1]) < 1e-12 and abs(f[2] + 0.8) < 1e-9
    # Robot moving down onto a table (reading Fz = bias - 8.5 N) -> Touch pushed UP
    ff.set_bias(rest)
    assert ff.update([-0.9, 0.6, 0.6 - 8.5])[2] > 0.79
    # Large force is limited
    assert abs(ff.update([-0.9, 0.6, 0.6 + 50.0])[2] + 1.0) < 1e-9


def test_coupling_force():
    from franka_teleop.mapping import coupling_force
    # robot 2 cm behind the target in x: stylus pulled back (-x), 50 N/m, no dead zone
    f = coupling_force([0.32, 0.0, 0.5], [0.30, 0.0, 0.5], 50.0)
    assert abs(f[0] + 1.0) < 1e-9 and abs(f[1]) < 1e-12 and abs(f[2]) < 1e-12
    # dead zone 5 mm: inside -> zero; outside -> only the excess
    assert coupling_force([0.303, 0.0, 0.5], [0.30, 0.0, 0.5], 50.0, 0.005) == [0.0, 0.0, 0.0]
    f = coupling_force([0.31, 0.0, 0.5], [0.30, 0.0, 0.5], 50.0, 0.005, max_force=10.0)
    assert abs(f[0] + 0.25) < 1e-9
    # robot stopped by a contact below the target: stylus pushed up
    f = coupling_force([0.3, 0.0, 0.47], [0.3, 0.0, 0.49], 50.0)
    assert f[2] > 0.99
    # scale 2: 2 cm robot error = 1 cm at the stylus
    f = coupling_force([0.32, 0.0, 0.5], [0.30, 0.0, 0.5], 50.0, scale=2.0)
    assert abs(f[0] + 0.5) < 1e-9
    # limited to max_force
    f = coupling_force([0.5, 0.0, 0.5], [0.30, 0.0, 0.5], 50.0, max_force=0.7)
    assert abs(abs(f[0]) - 0.7) < 1e-9


def test_stylus_buttons_clutch_hold_and_gripper_toggle():
    from franka_teleop.mapping import StylusButtons
    b = StylusButtons(clutch_index=0, gripper_index=1)
    assert b.update([0, 0]) == (None, None)
    assert b.update([1, 0]) == (True, None)      # clutch pressed -> engage
    assert b.update([1, 0]) == (None, None)      # held: no new event
    assert b.update([1, 1]) == (None, True)      # gripper press -> close
    assert b.update([1, 1]) == (None, None)      # held: no toggle
    assert b.update([0, 0]) == (False, None)     # clutch released; gripper release no event
    assert b.update([0, 1]) == (None, False)     # second press -> open


def test_stylus_buttons_first_message_never_toggles_gripper():
    from franka_teleop.mapping import StylusButtons
    b = StylusButtons()
    assert b.update([1, 1]) == (True, None)
    assert b.update([]) == (False, None)         # missing buttons read as not pressed


def test_coupling_force_damping_term():
    from franka_teleop.mapping import coupling_force
    f0 = coupling_force([0, 0, 0.0], [0, 0, 0.01], 30.0, 0.005)
    f1 = coupling_force([0, 0, 0.0], [0, 0, 0.01], 30.0, 0.005, error_rate=[0, 0, 0.1],
                        damping=3.0)
    assert abs(f0[2] - 0.15) < 1e-9 and abs(f1[2] - 0.45) < 1e-9
    # inside the dead zone: no force, damping included
    assert coupling_force([0, 0, 0], [0, 0, 0.002], 30.0, 0.005, error_rate=[0, 0, 1.0],
                          damping=3.0) == [0.0, 0.0, 0.0]


def test_stylus_buttons_double_click_latches_clutch():
    from franka_teleop.mapping import StylusButtons
    b = StylusButtons(double_click=0.3)
    assert b.update([0, 0], 0.0) == (None, None)
    assert b.update([1, 0], 1.0) == (True, None)     # click 1: engage
    assert b.update([0, 0], 1.1) == (False, None)    # short click released
    assert b.update([1, 0], 1.3) == (True, None)     # click 2 within 0.3 s -> latched
    assert b.latched
    assert b.update([0, 0], 1.4) == (None, None)     # release: stays engaged
    assert b.update([0, 0], 5.0) == (None, None)
    assert b.update([1, 0], 6.0) == (False, None)    # next press releases
    assert not b.latched
    assert b.update([0, 0], 6.1) == (None, None)     # its release: no event
    assert b.update([1, 0], 6.2) == (True, None)     # normal hold again, no re-latch
    assert not b.latched
    assert b.update([0, 0], 8.0) == (False, None)


def test_stylus_buttons_long_hold_then_quick_press_does_not_latch():
    from franka_teleop.mapping import StylusButtons
    b = StylusButtons(double_click=0.3)
    b.update([0, 0], 0.0)
    assert b.update([1, 0], 1.0) == (True, None)     # hold to move
    assert b.update([0, 0], 3.0) == (False, None)    # long hold released
    assert b.update([1, 0], 3.1) == (True, None)     # quick re-grab (ratchet): no latch
    assert not b.latched
    assert b.update([0, 0], 4.0) == (False, None)


def test_stylus_buttons_no_latch_when_disabled():
    from franka_teleop.mapping import StylusButtons
    b = StylusButtons()                               # double_click 0 = off
    b.update([0, 0], 0.0)
    b.update([1, 0], 1.0); b.update([0, 0], 1.05)
    assert b.update([1, 0], 1.1) == (True, None)
    assert not b.latched
    assert b.update([0, 0], 1.2) == (False, None)


def test_delay_line_returns_sample_older_than_delay():
    from franka_teleop.mapping import DelayLine
    d = DelayLine()
    for k in range(10):                 # samples at 0.00, 0.01, ..., 0.09 s
        d.push(k * 0.01, k)
    assert d.get(0.05, 0.1) is None     # nothing is 0.1 s old yet
    v, t = d.get(0.095, 0.05)           # newest sample at or before 0.045 s
    assert v == 4 and abs(t - 0.04) < 1e-12
    v, _ = d.get(0.2, 0.05)
    assert v == 9


def test_delay_line_zero_delay_gives_newest():
    from franka_teleop.mapping import DelayLine
    d = DelayLine()
    d.push(0.0, 'a')
    d.push(0.01, 'b')
    assert d.get(0.01, 0.0)[0] == 'b'
    d.clear()
    assert d.get(1.0, 0.0) is None


def test_energy_tank_passive_spring_is_unchanged():
    # Static robot, stylus oscillating on a spring: the energy the spring gives back is the
    # energy the stylus put in (0.045 J here, below energy_max), so the force is not cut.
    import math
    from franka_teleop.mapping import EnergyTank
    tank = EnergyTank(energy_max=0.1, refill_power=0.0)
    dt, k = 0.01, 100.0
    for i in range(400):
        t = i * dt
        x, v = 0.03 * math.sin(2 * math.pi * 2 * t), 0.03 * 2 * math.pi * 2 * math.cos(2 * math.pi * 2 * t)
        f = [-k * x, 0.0, 0.0]
        out = tank.limit(f, [v, 0.0, 0.0], dt)
        assert abs(out[0] - f[0]) < 0.05 * abs(f[0]) + 0.05     # at most small sampling effects


def test_energy_tank_cuts_sustained_injection():
    # A force always along the velocity (an active, oscillation-pumping coupling) can only give
    # the tank content plus the refill: about refill_power on average.
    from franka_teleop.mapping import EnergyTank
    tank = EnergyTank(energy_max=0.02, refill_power=0.05)
    dt, given = 0.01, 0.0
    for _ in range(500):                                   # 5 s
        out = tank.limit([1.0, 0.0, 0.0], [0.5, 0.0, 0.0], dt)
        given += out[0] * 0.5 * dt
        assert 0.0 <= out[0] <= 1.0
    assert given <= 0.02 + 0.05 * 5.0 + 1e-9               # 0.27 J instead of 2.5 J
    assert tank.scale < 0.2


def test_energy_tank_fills_from_operator_and_resets():
    from franka_teleop.mapping import EnergyTank
    tank = EnergyTank(energy_max=0.02, refill_power=0.0)
    tank.limit([1.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.02)     # empties the tank
    assert tank.energy == 0.0
    tank.limit([-1.0, 0.0, 0.0], [0.5, 0.0, 0.0], 0.01)    # operator pushes against the force
    assert abs(tank.energy - 0.005) < 1e-12
    for _ in range(10):
        tank.limit([-1.0, 0.0, 0.0], [0.5, 0.0, 0.0], 0.01)
    assert tank.energy == 0.02                             # capped
    tank.limit([1.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.02)
    tank.reset()
    assert tank.energy == 0.02 and tank.scale == 1.0
