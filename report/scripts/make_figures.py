#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Generate the report figures from the lab recordings (rosbag2 sqlite3, no ROS needed).

Usage:
    python3 report/scripts/make_figures.py --bags <dir with extracted bags> \
        --calib <dir with force_calibration_2026-11-20_*.csv> --out report/figures

<dir with extracted bags> contains one folder per recording (e.g. adm6_1557/adm6_1557_0.db3),
as obtained by extracting the results/<date>/touch_<name>_<date>.tar.gz archives.

Conventions used in all plots:
- environment force on the robot = -(O_F_ext_hat_K - bias), bias = median of the first second
  of the recording (robot idle, no contact);
- robot position from /franka/pose (franky O_T_EE), base frame of the FR3.
"""
import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from bagio import read_bag  # noqa: E402

BLUE, ORANGE, AQUA, GREY, RED = '#257de0', '#f47230', '#00b894', '#8a8a8a', '#ec4647'

plt.rcParams.update({
    'font.family': 'serif', 'font.size': 9, 'axes.titlesize': 9, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
    'grid.color': '#dddddd', 'grid.linewidth': 0.5, 'lines.linewidth': 1.0,
    'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02,
})


def bag(root, name, topics=None):
    return read_bag(os.path.join(root, name, name + '_0.db3'), topics)


def env_force(w):
    """Environment force on the robot, bias removed (first second)."""
    bias = np.median(w[w[:, 0] < 1.0, 1:4], axis=0)
    return -(w[:, 1:4] - bias)


def shade_clutch(ax, b, color='#e8f1fb'):
    """Shade the intervals in which stylus button 1 (clutch) is held."""
    t, on = b[:, 0], b[:, 1] > 0.5
    edges = np.flatnonzero(np.diff(on.astype(int)))
    starts = list(t[edges[on[edges + 1]] + 1]) if len(edges) else []
    ends = list(t[edges[~on[edges + 1]] + 1]) if len(edges) else []
    if on[0]:
        starts.insert(0, t[0])
    if on[-1]:
        ends.append(t[-1])
    for s, e in zip(starts, ends):
        ax.axvspan(s, e, color=color, lw=0, zorder=0)


def velocity(p, tau=0.03):
    """Finite-difference velocity of /franka/pose, low-pass filtered."""
    t = p[:, 0]
    v = np.gradient(p[:, 1:4], t, axis=0)
    out = np.empty_like(v)
    out[0] = v[0]
    for k in range(1, len(v)):
        a = min(1.0, (t[k] - t[k - 1]) / tau)
        out[k] = out[k - 1] + a * (v[k] - out[k - 1])
    return out


# ---------------------------------------------------------------- contact comparison
CONTACT_RUNS = [
    ('imp4_1731', (50, 85), 'imp4: velocity loop + libfranka Cartesian impedance, K = 500 N/m'),
    ('adm1_1754', (54, 89), 'adm1: first-order admittance, D = 100 N s/m'),
    ('adm6_1557', (55, 90), 'adm6: second-order admittance + velocity compensation'),
    ('speed2_1632', (80, 115), 'speed2: final configuration (contact damping 2000 N s/m)'),
]


def fig_contact(root, out):
    """Bin contacts with four control schemes, same 35 s window length for each."""
    fig, axes = plt.subplots(len(CONTACT_RUNS), 1, figsize=(6.3, 6.4), sharex=True)
    for ax, (name, (t0, t1), title) in zip(axes, CONTACT_RUNS):
        d = bag(root, name, ['/franka/wrench_ext', '/touch/buttons'])
        w = d['/franka/wrench_ext']
        f = env_force(w)
        b = d['/touch/buttons'].copy()
        b[:, 0] -= t0
        shade_clutch(ax, b)
        m = (w[:, 0] >= t0) & (w[:, 0] <= t1)
        ax.plot(w[m, 0] - t0, f[m, 2], color=BLUE, lw=0.8)
        ax.axhline(10, color=GREY, ls='--', lw=0.7)
        ax.set_ylim(-5, 35)
        ax.set_xlim(0, t1 - t0)
        ax.set_title(title, loc='left')
        ax.set_ylabel('$F_z$ [N]')
        if name.startswith('imp4'):
            k = np.argmax(np.where(m, f[:, 2], -np.inf))
            ax.annotate('collision reflex', xy=(w[k, 0] - t0, f[k, 2]),
                        xytext=(w[k, 0] - t0 - 11, 27), fontsize=7, color='#555555',
                        arrowprops=dict(arrowstyle='->', color='#555555', lw=0.7))
    axes[-1].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'contact_comparison.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- adm6 detail
def fig_adm6(root, out):
    d = bag(root, 'adm6_1557', ['/franka/wrench_ext', '/franka/pose', '/touch/pose',
                                '/touch/buttons', '/touch/force_rendered', '/franka/target'])
    w, p, b = d['/franka/wrench_ext'], d['/franka/pose'], d['/touch/buttons']
    tf = d['/touch/force_rendered']
    f = env_force(w)
    fig, axes = plt.subplots(3, 1, figsize=(6.3, 5.6), sharex=True)
    for ax in axes:
        shade_clutch(ax, b)
    axes[0].plot(p[:, 0], p[:, 3], color=BLUE, label='robot $z$')
    tg = d['/franka/target']
    axes[0].plot(tg[:, 0], tg[:, 3], '.', ms=1.0, color=ORANGE, label='target from stylus')
    axes[0].set_ylabel('height [m]')
    axes[0].legend(loc='upper right', ncol=2, frameon=False)
    axes[1].plot(w[:, 0], f[:, 2], color=BLUE, lw=0.7)
    axes[1].axhline(13, color=GREY, ls='--', lw=0.7)
    axes[1].text(w[-1, 0], 13.5, 'predicted bound 13 N', ha='right', va='bottom', fontsize=7,
                 color='#555555')
    axes[1].set_ylabel('$F_z$ on robot [N]')
    axes[2].plot(tf[:, 0], tf[:, 3], color=ORANGE, lw=0.7)
    axes[2].set_ylabel('stylus $F_z$ [N]')
    axes[2].set_xlabel('time [s]')
    axes[2].set_xlim(p[0, 0], p[-1, 0])
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'adm6_overview.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- soft stop
def releases(root, name, vmin=0.06):
    d = bag(root, name, ['/franka/pose', '/touch/buttons'])
    p, b = d['/franka/pose'], d['/touch/buttons']
    v = velocity(p)
    on = b[:, 1] > 0.5
    idx = np.flatnonzero(on[:-1] & ~on[1:]) + 1
    curves = []
    for k in idx:
        tr = b[k, 0]
        i = np.searchsorted(p[:, 0], tr)
        if i < 5 or i + 120 > len(p):
            continue
        vr = v[i]
        s = np.linalg.norm(vr)
        if s < vmin:
            continue
        u = vr / s
        nxt = np.flatnonzero(on[k:])                 # next clutch engage ends the curve
        t_end = min(tr + 0.6, b[k + nxt[0], 0] if len(nxt) else np.inf)
        sel = (p[:, 0] > tr - 0.15) & (p[:, 0] < t_end)
        x = (p[sel, 1:4] - p[i, 1:4]) @ u
        curves.append((p[sel, 0] - tr, x * 1000, s))
    return curves


def fig_softstop(root, out):
    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.6), sharey=True)
    for ax, (name, title) in zip(axes, [('adm7_1607', 'adm7: soft stop with spring (K 400 N/m)'),
                                        ('adm8_1625', 'adm8: soft stop, damping only')]):
        cs = releases(root, name)
        for t, x, s in cs:
            ax.plot(t, x, color=BLUE if s < 0.09 else ORANGE, lw=0.8, alpha=0.8)
        ax.axvline(0, color=GREY, lw=0.6)
        ax.axhline(0, color=GREY, lw=0.6)
        ax.set_title(f'{title}\n{len(cs)} releases above 0.06 m/s', loc='left')
        ax.set_xlabel('time from clutch release [s]')
    axes[0].set_ylabel('displacement along motion [mm]')
    axes[1].plot([], [], color=BLUE, label='< 0.09 m/s')
    axes[1].plot([], [], color=ORANGE, label='>= 0.09 m/s')
    axes[1].legend(frameon=False, loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'soft_stop.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- velocity bias
def fig_velocity_bias(root, out):
    d = bag(root, 'adm4d_1538', ['/franka/wrench_ext', '/franka/pose', '/touch/buttons'])
    w, p, b = d['/franka/wrench_ext'], d['/franka/pose'], d['/touch/buttons']
    v = velocity(p)
    f = env_force(w)
    t = w[:, 0]
    fi = np.column_stack([np.interp(p[:, 0], t, f[:, k]) for k in range(3)])
    held = np.interp(p[:, 0], b[:, 0], b[:, 1]) > 0.5
    free = held & (np.linalg.norm(fi, axis=1) < 8) & (p[:, 3] > 0.36)
    B = (75, 35, 50)
    fig, axes = plt.subplots(1, 3, figsize=(6.3, 2.4), sharey=True)
    for k, ax in enumerate(axes):
        vk, fk = v[free, k], fi[free, k]
        ax.plot(vk, fk, '.', ms=1.0, color=BLUE, alpha=0.3)
        bins = np.linspace(-0.15, 0.15, 16)
        c = 0.5 * (bins[1:] + bins[:-1])
        med = [np.median(fk[(vk >= a) & (vk < e)]) if np.sum((vk >= a) & (vk < e)) > 20
               else np.nan for a, e in zip(bins[:-1], bins[1:])]
        ax.plot(c, med, 'o-', ms=3, color=ORANGE, label='binned median')
        vv = np.linspace(-0.15, 0.15, 3)
        ax.plot(vv, -B[k] * vv, '--', color=GREY, lw=0.8, label=f'$-B v$, B = {B[k]}')
        ax.set_xlim(-0.1, 0.1)
        ax.set_ylim(-8, 8)
        ax.set_title('xyz'[k] + ' axis', loc='left')
        ax.set_xlabel('robot velocity [m/s]')
        ax.legend(frameon=False, fontsize=6.5, loc='upper right')
    axes[0].set_ylabel('force estimate, free motion [N]')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'velocity_bias.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- pick and place
def fig_pick(root, out, window=(180, 255)):
    """One pick-and-place cycle of pick1_1642: position from the start of the window."""
    d = bag(root, 'pick1_1642', ['/franka/pose', '/touch/buttons', '/franka/gripper'])
    p, b, g = d['/franka/pose'], d['/touch/buttons'].copy(), d['/franka/gripper']
    t0, t1 = window
    b[:, 0] -= t0
    m = (p[:, 0] >= t0) & (p[:, 0] <= t1)
    fig, ax = plt.subplots(figsize=(6.3, 2.6))
    shade_clutch(ax, b)
    p0 = p[m][0, 1:4]
    for k in range(3):
        ax.plot(p[m, 0] - t0, (p[m, 1 + k] - p0[k]) * 100, color=(BLUE, ORANGE, AQUA)[k],
                lw=1.0, label='xyz'[k])
    for t, closed in g:
        if t0 <= t <= t1:
            ax.axvline(t - t0, color='#333333', ls='-' if closed else ':', lw=0.9)
            ax.text(t - t0 + 0.6, 0.97, 'grasp' if closed else 'release', fontsize=7,
                    color='#333333', va='top', transform=ax.get_xaxis_transform())
    ax.set_xlim(0, t1 - t0)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('end-effector displacement [cm]')
    ax.legend(ncol=3, frameon=False, loc='upper center', bbox_to_anchor=(0.5, 1.16))
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'pick_and_place.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- force calibration
def _csv(path):
    with open(path) as fh:
        return np.array([(float(r['requested_N']), float(r['measured_N'])) for r in csv.DictReader(fh)])


def fig_calibration(calib, out, final_check=None):
    """(a) calibration with the estimated gain 2000 (2026-11-20, up/down passes);
    (b) checks with the calibrated gain: 2026-11-20 (mean of up and down) and, if given,
    the final check of 2026-12-15 (increasing steps only)."""
    r = _csv(os.path.join(calib, 'force_calibration_2026-11-20_updown.csv'))
    up = np.r_[0:5, 9:14]
    down = np.r_[5:9, 14:18]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(5.2, 2.5))
    ax.plot(r[up, 0], r[up, 1], '^', color=BLUE, ms=4, label='force increasing')
    ax.plot(r[down, 0], r[down, 1], 'v', color=ORANGE, ms=4, label='force decreasing')
    x = np.linspace(0, 2.6, 2)
    ax.plot(x, 0.295 * x - 0.016, '--', color=GREY, label='fit 0.295 x - 0.016')
    ax.set_xlabel('requested force, gain 2000 [N]')
    ax.set_ylabel('scale reading [N]')
    ax.set_title('Calibration', loc='left')
    ax.legend(frameon=False, loc='upper left', fontsize=7)
    c = _csv(os.path.join(calib, 'force_calibration_2026-11-20_check.csv'))
    req = np.unique(c[:, 0])
    # each requested value is reached once going up and once going down: the mean cancels friction
    mean = [c[c[:, 0] == q, 1].mean() for q in req]
    bx.plot([0, 1.6], [0, 1.6], '--', color=GREY, lw=0.8, label='measured = requested')
    bx.plot(req, mean, 'o', color=BLUE, ms=4, label='first check (up and down)')
    if final_check:
        f = _csv(final_check)
        bx.plot(f[:, 0], f[:, 1], 's', color=ORANGE, ms=4, label='final check (up only)')
    bx.set_xlim(0, 1.6)
    bx.set_ylim(0, 1.6)
    bx.set_xlabel('requested force, gain 6780 [N]')
    bx.set_ylabel('scale reading [N]')
    bx.set_title('Check with the calibrated gain', loc='left')
    bx.legend(frameon=False, loc='upper left', fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'force_calibration.pdf'))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bags', required=True)
    ap.add_argument('--calib', required=True)
    ap.add_argument('--final-check', help='force_check_1512.csv of 2026-12-15')
    ap.add_argument('--out', default='report/figures')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    fig_contact(a.bags, a.out)
    fig_pick(a.bags, a.out)
    fig_calibration(a.calib, a.out, a.final_check)
    import make_figures_extra as extra          # hand push, delay before/after, final tracking
    extra.fig_hand_push(a.bags, a.out)
    extra.fig_latency(a.bags, a.out)
    print('final tracking (RMS, max mm):', extra.fig_tracking_final(a.bags, a.out))


if __name__ == '__main__':
    main()
