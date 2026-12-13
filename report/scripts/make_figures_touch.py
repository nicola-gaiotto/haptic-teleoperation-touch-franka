#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Figures of the Touch chapters, from the data versioned in the repository.

Usage (from the repository root):
    python3 report/scripts/make_figures_touch.py --out report/figures

Inputs:
    data/kinematics_logs/kin_log.csv   OpenHaptics log used for the kinematic fit
    calibration/kinematics.json        identified kinematic model
    calibration/gravity.json           identified gravity model and its calibration poses
Prints the numbers quoted in the report (kinematic residual, gravity fit residuals).
"""
import argparse
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

BLUE, ORANGE, GREY = '#257de0', '#f47230', '#8a8a8a'

plt.rcParams.update({
    'font.family': 'serif', 'font.size': 9, 'axes.titlesize': 9, 'axes.labelsize': 9,
    'legend.fontsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
    'grid.color': '#dddddd', 'grid.linewidth': 0.5, 'lines.linewidth': 1.0,
    'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02,
})


def forward_kinematics(enc, k):
    """Stylus position [mm, OpenHaptics frame] from the OpenHaptics encoders (kinematics.json)."""
    e = np.column_stack([enc, np.ones(len(enc))])
    q = e @ np.array(k['enc_to_q'])
    l1, l2, o = k['L1_mm'], k['L2_mm'], k['offset_mm']
    r = l1 * np.cos(q[:, 1]) + l2 * np.sin(q[:, 2])
    x = -np.sin(q[:, 0]) * r + o[0]
    y = l1 * np.sin(q[:, 1]) - l2 * np.cos(q[:, 2]) + o[1]
    z = np.cos(q[:, 0]) * r + o[2]
    return np.column_stack([x, y, z])


def to_ros(p_mm):
    """OpenHaptics frame [mm] -> touch_base [m]: x_ros = x, y_ros = -z, z_ros = y."""
    return np.column_stack([p_mm[:, 0], -p_mm[:, 2], p_mm[:, 1]]) / 1000.0


def fig_kinematics(root, out):
    d = np.genfromtxt(os.path.join(root, 'data/kinematics_logs/kin_log.csv'),
                      delimiter=',', names=True)
    k = json.load(open(os.path.join(root, 'calibration/kinematics.json')))
    enc = np.column_stack([d['enc0'], d['enc1'], d['enc2']])
    meas = np.column_stack([d['x'], d['y'], d['z']])
    model = forward_kinematics(enc, k)
    err = np.linalg.norm(model - meas, axis=1)
    print(f'kinematics: {len(d)} samples over {d["t"][-1]:.0f} s, '
          f'model - OpenHaptics RMS {np.sqrt(np.mean(err ** 2)) * 1000:.2f} um, '
          f'max {err.max() * 1000:.2f} um')
    p = to_ros(meas)
    ink = to_ros(forward_kinematics(np.array([k['inkwell_encoders_openhaptics']]), k))[0]
    print('inkwell [m]:', np.round(ink, 3))

    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.8))
    for ax, (i, j), lab in zip(axes, [(0, 1), (1, 2)],
                               [('$x$ (right) [m]', '$y$ (forward) [m]'),
                                ('$y$ (forward) [m]', '$z$ (up) [m]')]):
        ax.plot(p[:, i], p[:, j], '.', ms=1.0, color=BLUE, alpha=0.35)
        ax.plot(ink[i], ink[j], 'o', ms=5, mfc='white', mec=ORANGE, mew=1.5, label='inkwell')
        ax.set_xlabel(lab[0])
        ax.set_ylabel(lab[1])
        ax.set_aspect('equal', adjustable='datalim')
    axes[0].set_title('top view', loc='left')
    axes[1].set_title('side view', loc='left')
    axes[0].legend(frameon=False, loc='lower left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'touch_kinematic_workspace.pdf'))
    plt.close(fig)


def fig_gravity(root, out):
    g = json.load(open(os.path.join(root, 'calibration/gravity.json')))
    s = np.array(g['samples_q1_q2_m1_m2'])
    c1, c2 = np.array(g['motor1']), np.array(g['motor2'])

    def model(q1, q2, c):
        return c[0] * np.cos(q1) + c[1] * np.sin(q1) + c[2] * np.sin(q2) + c[3] * np.cos(q2)

    for name, c, col in (('motor 1', c1, 2), ('motor 2', c2, 3)):
        res = s[:, col] - model(s[:, 0], s[:, 1], c)
        print(f'gravity {name}: {len(s)} poses, residual RMS {np.sqrt(np.mean(res ** 2)):.1f}, '
              f'max |res| {np.abs(res).max():.1f} command units')

    fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.6))
    qq = np.linspace(-0.2, 1.9, 200)
    for ax, (col, qcol, c, title, qlab) in zip(axes, [
            (2, 0, c1, 'motor 1', '$q_1$ [deg]'), (3, 1, c2, 'motor 2', '$q_2$ [deg]')]):
        # The decoupled model depends on one angle only: plot it along that angle.
        # The decoupled model of motor 1 uses q1 only, that of motor 2 q2 only.
        curve = (c[0] * np.cos(qq) + c[1] * np.sin(qq) if qcol == 0
                 else c[2] * np.sin(qq) + c[3] * np.cos(qq))
        ax.plot(np.degrees(qq), curve, color=GREY, lw=1.2, label='identified model')
        ax.plot(np.degrees(s[:, qcol]), s[:, col], 'o', ms=4, color=BLUE,
                label='holding command (mean of both sides)')
        ax.set_xlabel(qlab)
        ax.set_title(title, loc='left')
    axes[0].set_ylabel('motor command [units]')
    axes[1].legend(frameon=False, loc='lower right', fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'touch_gravity_model.pdf'))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='.', help='repository root')
    ap.add_argument('--out', default='report/figures')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    fig_kinematics(a.root, a.out)
    fig_gravity(a.root, a.out)


if __name__ == '__main__':
    main()
