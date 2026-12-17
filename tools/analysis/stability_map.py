#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Stability map of the free stylus against coupling stiffness and backward delay
(release test, lab 2026-12-15 and 2026-12-17). No ROS needed.

Usage: stability_map.py <out_dir> LABEL=BAG [LABEL=BAG ...]
  LABEL is K_DELAY, e.g. 100_020 = pp_stiffness 100 N/m, delay_backward 20 ms.
  BAG is a bag folder of the release test: clutch latched (double click), stylus pushed
  5-7 cm and let go sharply, several times; the operator catches the stylus if it keeps
  oscillating.

Each release is an episode of alternating extrema of the stylus-robot error (> 0.8 cm,
less than 0.5 s apart) along its main axis. Episode classes:
  stable  fewer than 3 extrema above 1.5 cm;
  decays  the largest swing is within the first 3 extrema (the oscillation dies by itself);
  grows   the swing grows after the release (the operator had to stop it).
A cell shows the worst class seen in at least 2 releases (one growing oscillation
is enough to show that the coupling can sustain it), with how many releases had it. Figure delay_R7_stability_map (.png, .pdf).
"""
import argparse
import os

import numpy as np

import final_tracking_figures as ft     # rosbag reader of the final-system figures

plt = ft.plt
ft.TOPICS = ('/franka/pose', '/touch_to_franka/target_local')
COLOURS = {'stable': '#009E73', 'decays': '#E69F00', 'grows': '#D55E00'}
TEXT = {'stable': 'stable', 'decays': 'decays', 'grows': 'oscillates'}


def episodes(d, thr=0.008, gap=0.5):
    """Swing amplitudes [m] of each release in a bag."""
    s, r = d['/touch_to_franka/target_local'], d['/franka/pose']
    t = np.arange(s[0, 0], s[-1, 0], 0.01)
    e = np.column_stack([np.interp(t, s[:, 0], s[:, k]) - np.interp(t, r[:, 0], r[:, k])
                         for k in (1, 2, 3)])
    x = e[:, np.argmax(e.std(0))]
    x = x - np.convolve(x, np.ones(100) / 100, 'same')        # remove the slow motion
    ext = []
    for i in range(1, len(x) - 1):
        if abs(x[i]) > thr and (x[i] - x[i - 1]) * (x[i + 1] - x[i]) <= 0:
            if ext and np.sign(x[i]) == np.sign(x[ext[-1]]):
                if abs(x[i]) > abs(x[ext[-1]]):
                    ext[-1] = i
            else:
                ext.append(i)
    out, cur = [], []
    for i in ext:
        if cur and t[i] - t[cur[-1]] > gap:
            out.append(np.abs(x[cur]))
            cur = []
        cur.append(i)
    if cur:
        out.append(np.abs(x[cur]))
    return out


def classify(a, big=0.015):
    if np.sum(a > big) < 3:
        return 'stable'
    if np.argmax(a) >= 3 and a.max() > 1.3 * a[0]:
        return 'grows'
    return 'decays'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out_dir')
    ap.add_argument('bags', nargs='+', help='K_DELAY=bag_folder')
    a = ap.parse_args()
    cells = {}
    for item in a.bags:
        label, path = item.split('=', 1)
        k, dl = (int(v) for v in label.split('_'))
        eps = episodes(ft.read_bag(path))
        cls = [classify(e) for e in eps]
        cells.setdefault((k, dl), []).extend(cls)
        print(f'K {k:3d} N/m, {dl:3d} ms  {os.path.basename(path.rstrip("/"))}: '
              + ', '.join(f'{c} ({len(e)} swings, max {100 * e.max():.1f} cm)'
                          for c, e in zip(cls, eps)))
    ks = sorted({k for k, _ in cells}, reverse=True)
    dls = sorted({dl for _, dl in cells})
    fig, ax = plt.subplots(figsize=(1.0 * len(dls) + 1.6, 1.0 * len(ks) + 1.3))
    for x in range(len(dls)):
        for y in range(len(ks)):
            ax.add_patch(plt.Rectangle((x - 0.46, y - 0.42), 0.92, 0.84, color='#EEEEEE'))
            ax.text(x, y, 'not tested', ha='center', va='center', color='#888888', fontsize=8)
    for (k, dl), cls in cells.items():
        main_cls = next((c for c in ('grows', 'decays') if cls.count(c) >= min(2, len(cls))),
                        'stable')
        x, y = dls.index(dl), ks.index(k)
        ax.add_patch(plt.Rectangle((x - 0.46, y - 0.42), 0.92, 0.84, color=COLOURS[main_cls],
                                   zorder=2))
        ax.texts[(x * len(ks) + y)].set_visible(False)
        ax.text(x, y + 0.1, TEXT[main_cls], ha='center', va='center', color='white',
                fontsize=8.5, weight='bold', zorder=3)
        ax.text(x, y - 0.18, f'{cls.count(main_cls)} of {len(cls)}', ha='center', va='center',
                color='white', fontsize=8, zorder=3)
    ax.set_xlim(-0.5, len(dls) - 0.5)
    ax.set_ylim(-0.5, len(ks) - 0.5)
    ax.set_xticks(range(len(dls)), [str(v) for v in dls])
    ax.set_yticks(range(len(ks)), [f'{k} N/m' for k in ks])
    ax.set_xlabel('Backward delay added [ms]')
    ax.set_ylabel('Coupling stiffness')
    ax.tick_params(length=0)
    for side in ax.spines.values():
        side.set_visible(False)
    ax.grid(False)
    fig.tight_layout()
    os.makedirs(a.out_dir, exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(a.out_dir, f'delay_R7_stability_map.{ext}'), dpi=200)
    print('saved', os.path.join(a.out_dir, 'delay_R7_stability_map.png'))


if __name__ == '__main__':
    main()
