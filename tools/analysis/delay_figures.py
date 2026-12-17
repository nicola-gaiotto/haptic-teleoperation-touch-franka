#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Delay-study figures and numbers of docs/10 (lab 2026-12-15). No ROS needed.

Usage: delay_figures.py <dir> <out_dir>

<dir> holds the bag folders of the study:
  dly_FFF_BBB  injected forward/backward delay in ms (touch_to_franka delay_forward /
               delay_backward); free motion with button 1 held, bin contacts, pushes;
  rel_000b, rel_025, rel_050, rel_050_k50   release test (clutch latched, stylus pushed and let go).
Figures: delay_R0_scheme, delay_R1_effect, delay_R2_tracking_example, delay_R4_oscillation,
delay_R5_release_test, delay_R6_oscillation_vs_delay (.png and .pdf). Tables of the numbers
are printed.
"""
import argparse
import glob
import os

import numpy as np

import final_tracking_figures as ft     # rosbag reader of the final-system figures

plt = ft.plt
ft.TOPICS = ('/touch/buttons', '/franka/pose', '/franka/wrench_ext', '/touch/force',
             '/touch_to_franka/target_local')
ft.DECODERS['geometry_msgs/msg/Vector3Stamped'] = ft._stamped_3d
plt.rcParams['axes.axisbelow'] = True
BLUE, ORANGE, GREY = '#0072B2', '#E69F00', '#888888'


def interp(a, t):
    return np.column_stack([np.interp(t, a[:, 0], a[:, k]) for k in range(1, a.shape[1])])


def lag(segments, max_lag=0.6, fs=100):
    """Shift [s] of b behind a that minimises the squared difference, over (a, b) segments
    sampled at fs (the shift never crosses a segment boundary)."""
    best = None
    for k in range(int(max_lag * fs)):
        se = [np.sum((a[:len(a) - k] - b[k:]) ** 2) for a, b in segments if len(a) > k + 10]
        n = sum(len(a) - k for a, b in segments if len(a) > k + 10)
        if n and (best is None or sum(se) / n < best[1]):
            best = (k, sum(se) / n)
    return best[0] / fs


def free_motion(d):
    """Delay, error and stylus force with button 1 held and no contact (|F_ext| < 5 N)."""
    tl, p = d['/touch_to_franka/target_local'], d['/franka/pose']
    t = tl[:, 0]
    held = np.interp(t, d['/touch/buttons'][:, 0], d['/touch/buttons'][:, 1]) > 0.5
    cont = np.r_[np.diff(t) < 0.05, False]
    P = interp(p, t)
    fe = np.linalg.norm(interp(d['/franka/wrench_ext'], t), axis=1)
    fs = np.linalg.norm(interp(d['/touch/force'], t), axis=1)
    free = held & (fe < 5.0) & cont
    sp = np.linalg.norm(np.gradient(tl[:, 1:], t, axis=0), axis=1)
    moving = free & (sp > 0.03)
    cut = np.flatnonzero(np.diff(free.astype(int)) != 0) + 1
    segs = [(tl[i, 1:], P[i]) for i in np.split(np.arange(len(t)), cut) if free[i[0]] and len(i) > 100]
    return dict(delay=lag(segs) * 1000,
                err=float(np.sqrt(np.mean(np.sum((P[moving] - tl[moving, 1:]) ** 2, 1)))) * 1000,
                force=float(np.median(fs[moving])))


def window(d, a, b):
    tl, p = d['/touch_to_franka/target_local'], d['/franka/pose']
    m = (tl[:, 0] > a) & (tl[:, 0] < b)
    mp = (p[:, 0] > a) & (p[:, 0] < b)
    x0 = np.median(p[mp, 1])
    return (tl[m, 0] - a, (tl[m, 1] - x0) * 100), (p[mp, 0] - a, (p[mp, 1] - x0) * 100)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('dir'); ap.add_argument('out')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    bag = lambda n: ft.read_bag(os.path.join(a.dir, n))      # noqa: E731

    # R1: same delay each way
    names = sorted(os.path.basename(p) for p in glob.glob(os.path.join(a.dir, 'dly_*')))
    sym = sorted([n for n in names if n.split('_')[1] == n.split('_')[2]], key=lambda n: int(n.split('_')[1]))
    res = {n: free_motion(bag(n)) for n in names}
    print('recording      delay [ms]  error RMS [mm]  stylus force [N]')
    for n in names:
        print(f"{n:14s} {res[n]['delay']:8.0f} {res[n]['err']:12.1f} {res[n]['force']:14.2f}")
    lab = [str(int(n.split('_')[1])) for n in sym]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.6))
    for ax, key, fmt, title in ((a1, 'delay', '{:.0f}', 'Robot lag behind the stylus [ms]'),
                                (a2, 'force', '{:.2f}', 'Drag felt on the stylus, free motion [N]')):
        vals = [res[n][key] for n in sym]
        for r, v in zip(ax.bar(lab, vals, color=BLUE, width=0.6), vals):
            ax.text(r.get_x() + r.get_width() / 2, v, fmt.format(v), ha='center', va='bottom', fontsize=9)
        ax.set_title(title, loc='left', fontsize=11)
        ax.set_xlabel('injected delay, each direction [ms]'); ax.grid(axis='x', visible=False)
    a2.axhline(1.5, color=GREY, lw=1, ls='--'); a2.set_ylim(0, 1.75)
    a2.text(-0.4, 1.53, 'Touch force limit (commanded)', fontsize=8, color=GREY)
    ft.save(fig, a.out, 'delay_R1_effect')

    # R2: back-and-forth motion, 0 / 50 / 100 / 200 ms each way
    fig, axs = plt.subplots(2, 2, figsize=(9, 6))
    axs = axs.ravel()
    for ax, n in zip(axs, ('dly_000_000', 'dly_050_050', 'dly_100_100', 'dly_200_200')):
        d = bag(n); tl = d['/touch_to_franka/target_local']; t = tl[:, 0]
        held = np.interp(t, d['/touch/buttons'][:, 0], d['/touch/buttons'][:, 1]) > 0.5
        best = None
        for i in range(0, len(t) - 400, 20):               # 4 s, button held, most travel
            w = slice(i, i + 400)
            if not held[w].all() or t[i + 399] - t[i] > 4.1:
                continue
            r = np.abs(np.diff(tl[w, 1])).sum() - 0.5 * abs(tl[i + 399, 1] - tl[i, 1])
            if best is None or r > best[0]:
                best = (r, t[i])
        (ts, xs), (tr, xr) = window(d, best[1], best[1] + 4.0)
        ax.plot(ts, xs, color=ORANGE, label='stylus (target)'); ax.plot(tr, xr, color=BLUE, label='robot')
        ax.set_title(f"{int(n.split('_')[1])} ms each way (robot lag {res[n]['delay']:.0f} ms)", loc='left', fontsize=11)
        ax.set_xlabel('time [s]')
    for ax in axs[::2]:
        ax.set_ylabel('left-right position [cm]')
    axs[0].legend(frameon=False, fontsize=9)
    ft.save(fig, a.out, 'delay_R2_tracking_example')

    # R4: free stylus oscillation, 100 ms robot -> Touch (pushes part of dly_000_100)
    d = bag('dly_000_100'); (ts, xs), (tr, xr) = window(d, 49.8, 53.2)
    fig, ax = plt.subplots(figsize=(6, 3.2))
    ax.plot(ts, xs, color=ORANGE, label='stylus (left free)'); ax.plot(tr, xr, color=BLUE, label='robot')
    ax.set_xlabel('time [s]'); ax.set_ylabel('left-right position [cm]'); ax.set_ylim(-9, 14)
    ax.set_title('100 ms delay robot → Touch: the free stylus oscillates (2 Hz)', loc='left', fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc='upper left', ncol=2)
    ft.save(fig, a.out, 'delay_R4_oscillation')

    # R5: release test
    cases = [('rel_000b', 'no delay', (12, 38)), ('rel_050', '50 ms robot → Touch', (17, 40)),
             ('rel_050_k50', '50 ms, spring 50 N/m (instead of 100)', (9, 43))]
    fig, axs = plt.subplots(3, 1, figsize=(8, 7), sharey=True)
    for ax, (n, title, (t0, t1)) in zip(axs, cases):
        (ts, xs), (tr, xr) = window(bag(n), t0, t1)
        ax.plot(ts, xs, color=ORANGE, label='stylus (released after each push)')
        ax.plot(tr, xr, color=BLUE, label='robot')
        ax.set_title(title, loc='left', fontsize=11); ax.set_ylabel('left-right [cm]')
    axs[1].annotate('stylus oscillates,\nrobot stops (reflex)', xy=(21.5, 8), xytext=(12, 9), fontsize=9,
                    arrowprops=dict(arrowstyle='->', color='#555555'), color='#555555')
    axs[0].legend(frameon=False, fontsize=9, loc='lower left', ncol=2); axs[-1].set_xlabel('time [s]')
    ft.save(fig, a.out, 'delay_R5_release_test')

    # R6: oscillation of the free stylus against the robot -> Touch delay
    cases = [('rel_000b', 'no delay', 17.5),
             ('rel_025', '25 ms robot \u2192 Touch', 15.5),
             ('rel_050', '50 ms robot \u2192 Touch', 23.0),
             ('dly_000_100', '100 ms robot \u2192 Touch (after a hand push on the robot)', 49.0),
             ('rel_050_k50', '50 ms robot \u2192 Touch, spring 50 N/m instead of 100', 21.0)]
    fig, axs = plt.subplots(len(cases), 1, figsize=(8, 9.5), sharex=True, sharey=True)
    print('release window          stylus p-p [cm]  freq [Hz]')
    for ax, (n, title, t0) in zip(axs, cases):
        (ts, xs), (tr, xr) = window(bag(n), t0, t0 + 6.0)
        ax.plot(ts, xs, color=ORANGE, label='stylus'); ax.plot(tr, xr, color=BLUE, label='robot')
        pp, f = oscillation(ts, xs)
        print(f'{n:22s} {pp:10.1f} {f:12.1f}')
        txt = 'stable' if pp < 4 else f'oscillates: {pp:.0f} cm peak to peak, {f:.1f} Hz'
        ax.set_title(f'{title}: {txt}', loc='left', fontsize=10); ax.set_ylabel('left-right [cm]')
        ax.set_ylim(-14, 14)
    axs[0].legend(frameon=False, fontsize=9, loc='lower right', ncol=2)
    axs[-1].set_xlabel('time [s]')
    ft.save(fig, a.out, 'delay_R6_oscillation_vs_delay')

    # R0: where the two delays are injected
    scheme(a.out)


def oscillation(t, x):
    """Peak-to-peak [cm] and main frequency [Hz] of the 1.5-4 Hz part of x(t)."""
    g = np.arange(t[0], t[-1], 0.01)
    y = np.interp(g, t, x); Y = np.fft.rfft(y - y.mean()); f = np.fft.rfftfreq(len(y), 0.01)
    Y[(f < 1.5) | (f > 4.0)] = 0
    yb = np.fft.irfft(Y, len(y))
    n = 8192                                   # zero padding: finer frequency grid
    Z = np.abs(np.fft.rfft(yb * np.hanning(len(yb)), n)); fz = np.fft.rfftfreq(n, 0.01)
    return float(np.ptp(yb)), float(fz[np.argmax(Z)])


def scheme(out):
    """Block diagram: Touch -> forward delay -> robot; robot position -> backward delay -> force."""
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
    fig, ax = plt.subplots(figsize=(9, 3.4)); ax.set_xlim(0, 10); ax.set_ylim(-0.15, 4); ax.axis('off')

    def box(x, y, w, h, text, fc='#F2F2F2', ec='#555555', ls='-'):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.05', fc=fc, ec=ec, lw=1.2, ls=ls))
        ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=10)

    def arrow(p, q, text=None, dy=0.15):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle='-|>', mutation_scale=14, lw=1.3, color='#333333'))
        if text:
            ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + dy, text, ha='center', va='bottom', fontsize=8.5,
                    color='#333333')

    box(0.2, 1.3, 1.6, 1.4, 'Touch\n(operator)')
    box(8.2, 1.3, 1.6, 1.4, 'FR3 robot\n(admittance,\nlocal contact)')
    box(4.0, 2.6, 2.0, 0.8, 'forward delay\ndelay_forward', fc='#FBE3B5', ec=ORANGE, ls='--')
    box(4.0, 0.6, 2.0, 0.8, 'backward delay\ndelay_backward', fc='#CFE3F2', ec=BLUE, ls='--')
    box(0.2, 0.05, 1.6, 0.75, 'F = K e + D de/dt\ne = robot - stylus', fc='white')
    arrow((1.8, 2.4), (4.0, 3.0), 'stylus position (target)')
    arrow((6.0, 3.0), (8.2, 2.4), 'delayed target')
    arrow((8.2, 1.6), (6.0, 1.0), 'robot position')
    arrow((4.0, 0.8), (1.85, 0.45), 'delayed robot position', dy=0.12)
    arrow((1.0, 0.85), (1.0, 1.25))
    ax.text(1.1, 1.0, 'force', fontsize=8.5, color='#333333', va='center')
    ax.text(6.0, 0.15, 'Only the coupling between the two devices is delayed; the robot contact control and '
            'the clutch release are not.', ha='center', fontsize=8.5, color=GREY)
    ft.save(fig, out, 'delay_R0_scheme')


if __name__ == '__main__':
    main()
