#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Delay-study figures and numbers of docs/10 and of the report (labs 2026-12-15 and 2026-12-17).
No ROS needed.

Usage: delay_figures.py <dir> <out_dir>   (dly_ and rel_ bags of 2026-12-15, -17 and -18 in one folder)

<dir> holds the bag folders of the study:
  dly_FFF_BBB  injected forward/backward delay in ms (touch_to_franka delay_forward /
               delay_backward); free motion with button 1 held, bin contacts, pushes;
               the same delay both ways, or one direction only (dly_FFF_000, dly_000_BBB);
  rel_000b, rel_025, rel_050, rel_050_k50   release test (clutch latched, stylus pushed and let go).
Figures: delay_R1_effect, delay_R2_tracking_example and delay_R6_oscillation_vs_delay (used in
docs/10 and in the report), plus delay_R4_oscillation and delay_R5_release_test (extra views of
the free-stylus tests), as .png and .pdf. Tables of the numbers are printed.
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
BLUE, ORANGE, GREY, AQUA = '#0072B2', '#E69F00', '#888888', '#009E73'
STYLUS, ROBOT = ORANGE, BLUE        # line colours (the report overrides them)
# Figure sizes [in] and font sizes [pt] of titles and labels. The report overrides them
# (report/scripts/make_figures_tools.py), because it prints the figures at the text width.
FIGSIZE = {'R1': (13.5, 3.6), 'R2': (9, 6), 'R4': (6, 3.2), 'R5': (8, 7), 'R6': (8, 9.5)}
FS_TITLE, FS_TEXT = 11, 9
MS = 5                              # marker size of the R1 lines
LEGEND_TOP = 0.88                   # top of the R1 panels, legend above
R1_TITLES = ('Robot lag behind the stylus [ms]', 'Tracking error, RMS [mm]',
             'Drag felt on the stylus, free motion [N]')


def interp(a, t):
    return np.column_stack([np.interp(t, a[:, 0], a[:, k]) for k in range(1, a.shape[1])])


def lag(segments, max_lag=1.0, fs=100):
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
    # lines against the real delay: same delay both ways, and each direction alone (0 = no delay)
    fwd = sorted([n for n in names if int(n.split('_')[1]) > 0 and int(n.split('_')[2]) == 0],
                 key=lambda n: int(n.split('_')[1]))
    bwd = sorted([n for n in names if int(n.split('_')[1]) == 0 and int(n.split('_')[2]) > 0],
                 key=lambda n: int(n.split('_')[2]))
    zero = [n for n in sym if int(n.split('_')[1]) == 0]
    series = [(sym, lambda n: int(n.split('_')[1]), BLUE, 'o', '-', 'same delay both ways'),
              (zero + fwd, lambda n: int(n.split('_')[1]), ORANGE, 's', '--', 'Touch \u2192 robot only'),
              (zero + bwd, lambda n: int(n.split('_')[2]), AQUA, '^', ':', 'robot \u2192 Touch only')]
    fig, (a1, a3, a2) = plt.subplots(1, 3, figsize=FIGSIZE['R1'])
    for ax, key, title in ((a1, 'delay', R1_TITLES[0]), (a3, 'err', R1_TITLES[1]),
                           (a2, 'force', R1_TITLES[2])):
        for runs, x, col, mk, ls, lab in series:
            if len(runs) < 2:
                continue
            ax.plot([x(n) for n in runs], [res[n][key] for n in runs], color=col, marker=mk, ls=ls,
                    ms=MS, label=lab)
        ax.set_title(title, loc='left', fontsize=FS_TITLE)
        ax.set_xlabel('added delay [ms]'); ax.set_xlim(-15, 515); ax.set_ylim(bottom=0)
        ax.set_xticks(range(0, 501, 100))
    a1.plot([0, 500], [0, 500], color=GREY, lw=0.8, ls=(0, (1, 2)), label='added delay alone')
    a2.axhline(1.5, color=GREY, lw=0.8, ls='--'); a2.set_ylim(0, 1.75)
    a2.text(0, 1.53, 'force limit', fontsize=FS_TEXT, color=GREY, ha='left', va='bottom')
    h, l = a1.get_legend_handles_labels()
    fig.legend(h, l, loc='upper center', ncol=4, frameon=False, fontsize=FS_TEXT,
               bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout(rect=(0, 0, 1, LEGEND_TOP))
    for ext in ('pdf', 'png'):                 # not ft.save: it would redo the layout
        fig.savefig(os.path.join(a.out, f'delay_R1_effect.{ext}'))
    plt.close(fig)

    # R2: back-and-forth motion, 0 / 100 / 250 / 500 ms each way
    fig, axs = plt.subplots(2, 2, figsize=FIGSIZE['R2'])
    axs = axs.ravel()
    for ax, n in zip(axs, ('dly_000_000', 'dly_100_100', 'dly_250_250', 'dly_500_500')):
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
        ax.set_title(f"{int(n.split('_')[1])} ms each way (robot lag {res[n]['delay']:.0f} ms)", loc='left',
                     fontsize=FS_TITLE)
        ax.set_xlabel('time [s]')
    for ax in axs[::2]:
        ax.set_ylabel('left-right position [cm]')
    axs[0].legend(frameon=False, fontsize=FS_TEXT)
    ft.save(fig, a.out, 'delay_R2_tracking_example')

    # R4: free stylus oscillation, 100 ms robot -> Touch (pushes part of dly_000_100)
    d = bag('dly_000_100'); (ts, xs), (tr, xr) = window(d, 49.8, 53.2)
    fig, ax = plt.subplots(figsize=FIGSIZE['R4'])
    ax.plot(ts, xs, color=STYLUS, label='stylus (left free)'); ax.plot(tr, xr, color=ROBOT, label='robot')
    ax.set_xlabel('time [s]'); ax.set_ylabel('left-right position [cm]'); ax.set_ylim(-9, 14)
    ax.set_title('100 ms delay robot → Touch: the free stylus oscillates (2 Hz)', loc='left', fontsize=FS_TITLE)
    ax.legend(frameon=False, fontsize=FS_TEXT, loc='upper left', ncol=2)
    ft.save(fig, a.out, 'delay_R4_oscillation')

    # R5: release test
    cases = [('rel_000b', 'no delay', (12, 38)), ('rel_050', '50 ms robot → Touch', (17, 40)),
             ('rel_050_k50', '50 ms, spring 50 N/m (instead of 100)', (9, 43))]
    fig, axs = plt.subplots(3, 1, figsize=FIGSIZE['R5'], sharey=True)
    for ax, (n, title, (t0, t1)) in zip(axs, cases):
        (ts, xs), (tr, xr) = window(bag(n), t0, t1)
        ax.plot(ts, xs, color=STYLUS, label='stylus (released after each push)')
        ax.plot(tr, xr, color=ROBOT, label='robot')
        ax.set_title(title, loc='left', fontsize=FS_TITLE); ax.set_ylabel('left-right [cm]')
    axs[1].annotate('stylus oscillates,\nrobot stops (reflex)', xy=(21.5, 8), xytext=(12, 9), fontsize=FS_TEXT,
                    arrowprops=dict(arrowstyle='->', color='#555555'), color='#555555')
    axs[0].legend(frameon=False, fontsize=FS_TEXT, loc='lower left', ncol=2); axs[-1].set_xlabel('time [s]')
    ft.save(fig, a.out, 'delay_R5_release_test')

    # R6: oscillation of the free stylus against the robot -> Touch delay
    cases = [('rel_000b', 'no delay', 17.5),
             ('rel_025', '25 ms robot \u2192 Touch', 15.5),
             ('rel_050', '50 ms robot \u2192 Touch', 23.0),
             ('dly_000_100', '100 ms robot \u2192 Touch (after a hand push on the robot)', 49.0),
             ('rel_050_k50', '50 ms robot \u2192 Touch, spring 50 N/m instead of 100', 21.0)]
    fig, axs = plt.subplots(len(cases), 1, figsize=FIGSIZE['R6'], sharex=True, sharey=True)
    print('release window          stylus p-p [cm]  freq [Hz]')
    for ax, (n, title, t0) in zip(axs, cases):
        (ts, xs), (tr, xr) = window(bag(n), t0, t0 + 6.0)
        ax.plot(ts, xs, color=STYLUS, label='stylus'); ax.plot(tr, xr, color=ROBOT, label='robot')
        pp, f = oscillation(ts, xs)
        print(f'{n:22s} {pp:10.1f} {f:12.1f}')
        txt = 'stable' if pp < 4 else f'oscillates: {pp:.0f} cm peak to peak, {f:.1f} Hz'
        ax.set_title(f'{title}: {txt}', loc='left', fontsize=FS_TITLE - 1); ax.set_ylabel('left-right [cm]')
        ax.set_ylim(-14, 14)
    axs[0].legend(frameon=False, fontsize=FS_TEXT, loc='lower right', ncol=2)
    axs[-1].set_xlabel('time [s]')
    ft.save(fig, a.out, 'delay_R6_oscillation_vs_delay')



def oscillation(t, x):
    """Peak-to-peak [cm] and main frequency [Hz] of the 1.5-4 Hz part of x(t)."""
    g = np.arange(t[0], t[-1], 0.01)
    y = np.interp(g, t, x); Y = np.fft.rfft(y - y.mean()); f = np.fft.rfftfreq(len(y), 0.01)
    Y[(f < 1.5) | (f > 4.0)] = 0
    yb = np.fft.irfft(Y, len(y))
    n = 8192                                   # zero padding: finer frequency grid
    Z = np.abs(np.fft.rfft(yb * np.hanning(len(yb)), n)); fz = np.fft.rfftfreq(n, 0.01)
    return float(np.ptp(yb)), float(fz[np.argmax(Z)])

if __name__ == '__main__':
    main()
