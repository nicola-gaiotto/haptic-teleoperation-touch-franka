#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Delay-study figures and numbers of docs/10 (lab 2026-12-15). No ROS needed.

Usage: delay_figures.py <dir> <out_dir>

<dir> holds the bag folders of the study:
  dly_FFF_BBB  injected forward/backward delay in ms (touch_to_franka delay_forward /
               delay_backward); free motion with button 1 held, bin contacts, pushes;
  rel_000b, rel_050, rel_050_k50   release test (clutch latched, stylus pushed and let go).
Figures: delay_R1_effect, delay_R2_tracking_example, delay_R4_oscillation,
delay_R5_release_test (.png and .pdf). A table of the numbers is printed.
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
STYLUS, ROBOT = ORANGE, BLUE        # line colours (the report overrides them)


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

    # R2: back-and-forth motion, 0 vs 200 ms each way
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4), sharey=True)
    for ax, n in zip(axs, ('dly_000_000', 'dly_200_200')):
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
        ax.plot(ts, xs, color=STYLUS, label='stylus (target)'); ax.plot(tr, xr, color=ROBOT, label='robot')
        ax.set_title(f"{int(n.split('_')[1])} ms each way (robot lag {res[n]['delay']:.0f} ms)", loc='left', fontsize=11)
        ax.set_xlabel('time [s]')
    axs[0].set_ylabel('left-right position [cm]'); axs[0].legend(frameon=False, fontsize=9)
    ft.save(fig, a.out, 'delay_R2_tracking_example')

    # R4: free stylus oscillation, 100 ms robot -> Touch (pushes part of dly_000_100)
    d = bag('dly_000_100'); (ts, xs), (tr, xr) = window(d, 49.8, 53.2)
    fig, ax = plt.subplots(figsize=(6, 3.2))
    ax.plot(ts, xs, color=STYLUS, label='stylus (left free)'); ax.plot(tr, xr, color=ROBOT, label='robot')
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
        ax.plot(ts, xs, color=STYLUS, label='stylus (released after each push)')
        ax.plot(tr, xr, color=ROBOT, label='robot')
        ax.set_title(title, loc='left', fontsize=11); ax.set_ylabel('left-right [cm]')
    axs[1].annotate('stylus oscillates,\nrobot stops (reflex)', xy=(21.5, 8), xytext=(12, 9), fontsize=9,
                    arrowprops=dict(arrowstyle='->', color='#555555'), color='#555555')
    axs[0].legend(frameon=False, fontsize=9, loc='lower left', ncol=2); axs[-1].set_xlabel('time [s]')
    ft.save(fig, a.out, 'delay_R5_release_test')


if __name__ == '__main__':
    main()
