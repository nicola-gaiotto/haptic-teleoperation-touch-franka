#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Tracking figures of a Touch -> FR3 recording (rosbag2, sqlite3), no ROS needed.

Free motion only: stylus button 1 held and |F_ext| < 5 N (no contacts, no hand pushes),
skipping 0.2 s after each press and 0.05 s before each release. Produces:
  A_tracking_timeseries  stylus target and robot on x, y, z, plus |error|, for the held
                         segment with the most stylus travel;
  B_delay_error_vs_speed delay per axis (cross-correlation of velocities) and error
                         versus stylus speed with a linear fit;
  C_error_hist           error distribution per axis.
and prints the numbers (delay, RMS, 95th percentile, maximum, fit, top speed).

Record in the lab with (topics used here):
    ros2 bag record -o <name> /touch/buttons /franka/target /franka/pose /franka/wrench_ext
Run:
    python3 tools/analysis/final_tracking_figures.py <bag dir or .db3> <out dir>
Used for docs/10_final_system.md (recording video_1709, 2026-12-07).
"""
import argparse
import glob
import os
import sqlite3
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

FS = 100.0                                  # resampling rate [Hz]
AX = ['x', 'y', 'z']
C = ['#257de0', '#f47230', '#00b894']
plt.rcParams.update({
    'font.size': 8, 'axes.titlesize': 8, 'axes.labelsize': 8, 'legend.fontsize': 7,
    'xtick.labelsize': 7, 'ytick.labelsize': 7, 'axes.grid': True, 'grid.color': '#e6e6e6',
    'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 1.2,
    'legend.frameon': False, 'savefig.dpi': 200, 'pdf.fonttype': 42,
})


# ------------------------------------------------------------------ rosbag2 reader (CDR)
def _after_header(b):
    return 12 + struct.unpack_from('<I', b, 8)[0]       # stamp + frame_id


def _stamped_3d(blob):          # PoseStamped (position), WrenchStamped (force)
    b = blob[4:]
    off = (_after_header(b) + 7) // 8 * 8
    return struct.unpack_from('<3d', b, off)


def _point(blob):
    return struct.unpack_from('<3d', blob, 4)


def _joy(blob):                 # sensor_msgs/Joy: axes float32[], buttons int32[]
    b = blob[4:]
    off = (_after_header(b) + 3) // 4 * 4
    off += 4 + 4 * struct.unpack_from('<I', b, off)[0]
    n = struct.unpack_from('<I', b, off)[0]
    vals = struct.unpack_from('<%di' % n, b, off + 4)
    return tuple(vals[:2]) + (0,) * (2 - len(vals[:2]))


DECODERS = {
    'geometry_msgs/msg/PoseStamped': _stamped_3d,
    'geometry_msgs/msg/WrenchStamped': _stamped_3d,
    'geometry_msgs/msg/Point': _point,
    'sensor_msgs/msg/Joy': _joy,
}
TOPICS = ('/touch/buttons', '/franka/target', '/franka/pose', '/franka/wrench_ext')


def read_bag(path):
    """{topic: array}, first column = bag time [s] from the first message."""
    if not path.endswith('.db3'):
        path = sorted(glob.glob(os.path.join(path, '*.db3')))[0]
    db = sqlite3.connect(path)
    info = {i: (n, t) for i, n, t in db.execute('SELECT id, name, type FROM topics')}
    t0 = db.execute('SELECT MIN(timestamp) FROM messages').fetchone()[0]
    out = {}
    for tid, stamp, blob in db.execute(
            'SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp'):
        name, typ = info[tid]
        if name in TOPICS and typ in DECODERS:
            out.setdefault(name, []).append(((stamp - t0) * 1e-9, *DECODERS[typ](blob)))
    return {k: np.array(v, dtype=float) for k, v in out.items()}


# ------------------------------------------------------------------ helpers
def resample(arr, grid):
    return np.column_stack([np.interp(grid, arr[:, 0], arr[:, i]) for i in (1, 2, 3)])


def engaged_grids(target_t, gap=0.1, min_len=0.5):
    """100 Hz grids over the periods where /franka/target is published (clutch engaged)."""
    cut = np.flatnonzero(np.diff(target_t) > gap)
    starts, ends = np.r_[0, cut + 1], np.r_[cut, len(target_t) - 1]
    return [np.arange(target_t[a] + 0.2, target_t[b], 1.0 / FS)
            for a, b in zip(starts, ends) if target_t[b] - target_t[a] >= min_len]


def free_motion_segments(d, max_force=5.0):
    b, w = d['/touch/buttons'], d['/franka/wrench_ext']
    out = []
    for g in engaged_grids(d['/franka/target'][:, 0]):
        force = np.interp(g, w[:, 0], np.linalg.norm(w[:, 1:4], axis=1))
        on = (np.interp(g, b[:, 0], b[:, 1]) > 0.5) & (force < max_force)
        cut = np.flatnonzero(np.diff(on.astype(int)) != 0) + 1
        for seg in np.split(np.arange(len(g)), cut):
            if len(seg) and on[seg[0]]:
                out.append(g[seg][20:-5])
    return [g for g in out if len(g) >= FS]


def xcorr_delay(u, y, max_lag=0.5):
    """Lags [s] and normalised cross-correlation of the velocities of u and y."""
    du, dy = np.diff(u) * FS, np.diff(y) * FS
    du, dy = du - du.mean(), dy - dy.mean()
    lags = np.arange(0, int(max_lag * FS) + 1)
    r = np.array([np.dot(du[:len(du) - k], dy[k:]) for k in lags])
    return lags / FS, r / (np.sqrt(np.dot(du, du) * np.dot(dy, dy)) + 1e-12)


def save(fig, out, name):
    fig.tight_layout()
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'))
    plt.close(fig)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag', help='bag directory or .db3 file')
    ap.add_argument('out', help='output directory for the figures')
    ap.add_argument('--title', default='Position tracking, free motion')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    d = read_bag(args.bag)
    grids = free_motion_segments(d)
    T = [resample(d['/franka/target'], g) for g in grids]
    R = [resample(d['/franka/pose'], g) for g in grids]

    # A: the segment with the most stylus travel
    k = max(range(len(grids)), key=lambda i: np.linalg.norm(np.diff(T[i], axis=0), axis=1).sum())
    g, tk, rk = grids[k], T[k], R[k]
    fig, axs = plt.subplots(4, 1, figsize=(6.3, 5.0), sharex=True,
                            gridspec_kw={'height_ratios': [1, 1, 1, 0.8]})
    for i, a in enumerate(AX):
        axs[i].plot(g - g[0], (tk[:, i] - tk[0, i]) * 100, color=C[0], label='stylus (command)')
        axs[i].plot(g - g[0], (rk[:, i] - tk[0, i]) * 100, color=C[1], label='robot')
        axs[i].set_ylabel(f'{a} [cm]')
    axs[0].legend(loc='lower right', ncol=2)
    axs[3].plot(g - g[0], np.linalg.norm(rk - tk, axis=1) * 1000, color=C[2])
    axs[3].set_ylabel('|error| [mm]')
    axs[3].set_xlabel('time [s]')
    axs[0].set_title(args.title, loc='left')
    save(fig, args.out, 'A_tracking_timeseries')

    # B: delay per axis and error versus speed
    fig, axs = plt.subplots(1, 2, figsize=(6.3, 2.5))
    delay = {}
    for i in range(3):
        rsum, wsum = 0.0, 0
        for ti, ri in zip(T, R):
            lags, r = xcorr_delay(ti[:, i], ri[:, i])
            rsum, wsum = rsum + r * len(ti), wsum + len(ti)
        r = rsum / wsum
        delay[AX[i]] = lags[np.argmax(r)] * 1000
        axs[0].plot(lags * 1000, r, color=C[i], label=f'{AX[i]}: {delay[AX[i]]:.0f} ms')
        axs[0].plot(delay[AX[i]], r.max(), 'o', ms=4, color=C[i])
    axs[0].set_xlabel('lag robot vs stylus [ms]')
    axs[0].set_ylabel('velocity cross-correlation')
    axs[0].legend(loc='lower left')
    axs[0].set_title('Delay', loc='left')
    speed = np.concatenate([np.linalg.norm(np.gradient(ti, 1 / FS, axis=0), axis=1) for ti in T])
    err = np.concatenate([np.linalg.norm(ri - ti, axis=1) for ti, ri in zip(T, R)]) * 1000
    axs[1].plot(speed, err, '.', ms=1.2, color=C[0], alpha=0.3, rasterized=True)
    fit = np.polyfit(speed, err / 1000, 1)
    xs = np.linspace(0, speed.max(), 20)
    axs[1].plot(xs, np.polyval(fit, xs) * 1000, color=C[1], lw=1.6,
                label=f'fit: {fit[0] * 1000:.0f} ms x speed + {fit[1] * 1000:.1f} mm')
    axs[1].set_xlabel('stylus speed [m/s]')
    axs[1].set_ylabel('|robot - stylus| [mm]')
    axs[1].legend(loc='upper left')
    axs[1].set_title('Error vs speed', loc='left')
    save(fig, args.out, 'B_delay_error_vs_speed')

    # C: error distribution per axis
    e = np.vstack([ri - ti for ti, ri in zip(T, R)]) * 1000
    fig, ax = plt.subplots(figsize=(3.6, 2.5))
    for i in range(3):
        ax.hist(e[:, i], bins=np.arange(-25, 25.5, 1), histtype='step', lw=1.3, color=C[i],
                label=f'{AX[i]}: RMS {np.sqrt(np.mean(e[:, i] ** 2)):.1f} mm')
    ax.set_xlabel('robot - stylus error [mm]')
    ax.set_ylabel('samples')
    ax.legend(loc='upper left', fontsize=6.5)
    ax.set_title('Tracking error, free motion', loc='left')
    save(fig, args.out, 'C_error_hist')

    en = np.linalg.norm(e, axis=1)
    print(f'free motion: {len(en) / FS:.1f} s in {len(grids)} segments, '
          f'top stylus speed {speed.max():.2f} m/s')
    print('delay [ms]: ' + ', '.join(f'{a} {v:.0f}' for a, v in delay.items()))
    print('RMS error [mm]: ' + ', '.join(
        f'{a} {np.sqrt(np.mean(e[:, i] ** 2)):.1f}' for i, a in enumerate(AX))
        + f', 3D {np.sqrt(np.mean(en ** 2)):.1f}; 95th percentile {np.percentile(en, 95):.1f}'
        f', max {en.max():.1f}')
    print(f'error vs speed: {fit[0] * 1000:.0f} ms x speed + {fit[1] * 1000:.1f} mm')


if __name__ == '__main__':
    main()
