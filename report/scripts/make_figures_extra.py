# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Extra figures (thread 'force feedback / lag'), same conventions as make_figures.py."""
import os, sys
import numpy as np
from make_figures import (bag, env_force, shade_clutch, velocity, plt, BLUE, ORANGE, AQUA, GREY)


def _episodes(t, mask, min_len=0.5):
    e = np.flatnonzero(np.diff(mask.astype(int)))
    edges = np.r_[0, e + 1, len(mask)]
    return [(t[a], t[b - 1]) for a, b in zip(edges[:-1], edges[1:])
            if mask[a] and t[b - 1] - t[a] > min_len]


# ---------------------------------------------------------------- hand push stiffness
def fig_hand_push(root, out, name='adm6_1557', windows=((93.0, 96.5), (97.2, 101.6)),
                  K=400.0, db=5.0):
    d = bag(root, name, ['/franka/wrench_ext', '/franka/pose'])
    w, p = d['/franka/wrench_ext'], d['/franka/pose']
    f = env_force(w)
    fig, ax = plt.subplots(figsize=(3.6, 2.8))
    for (a, e), c, lab in zip(windows, (BLUE, ORANGE), ('push 1', 'push 2')):
        sel = (p[:, 0] > a) & (p[:, 0] < e)
        z0 = np.median(p[(p[:, 0] > a - 0.6) & (p[:, 0] < a), 3])
        dz = (p[sel, 3] - z0) * 1000
        fz = np.interp(p[sel, 0], w[:, 0], f[:, 2])
        ax.plot(np.abs(dz), np.abs(fz), '.', ms=1.5, color=c, alpha=0.6, label=lab)
    x = np.linspace(0, 35, 2)
    ax.plot(x, db + K * x / 1000, '--', color=GREY, lw=0.9,
            label=f'model: {db:.0f} N + {K:.0f} N/m $\\cdot$ d')
    ax.text(34.5, 0.5, 'loading above, unloading below:\nthe gap is the admittance damping', ha='right',
            fontsize=6.5, color='#555555')
    ax.set_xlabel('robot displacement $|\\Delta z|$ [mm]')
    ax.set_ylabel('hand force $|F_z|$ [N]')
    ax.set_xlim(0, 35)
    ax.set_ylim(0, 20)
    ax.legend(frameon=False, loc='upper left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'hand_push.pdf'))
    plt.close(fig)
    return name


# ---------------------------------------------------------------- free motion before/after comp
def _free_stats(root, name):
    d = bag(root, name, ['/franka/wrench_ext', '/franka/pose', '/touch/buttons'])
    w, p, b = d['/franka/wrench_ext'], d['/franka/pose'], d['/touch/buttons']
    v = velocity(p)
    a = np.gradient(v, p[:, 0], axis=0)
    a = np.linalg.norm(a, axis=1)
    sp = np.linalg.norm(v, axis=1)
    held = np.interp(p[:, 0], b[:, 0], b[:, 1]) > 0.5
    f = env_force(w)
    fi = np.column_stack([np.interp(p[:, 0], w[:, 0], f[:, k]) for k in range(3)])
    # free motion: clutch held, moving, away from the bin (z above 0.36 m)
    free = held & (sp > 0.02) & (p[:, 3] > 0.36)
    B = np.array([75.0, 35.0, 50.0])
    fc = fi + np.clip(B * v, -3, 3)            # what the admittance sees after compensation
    return a[free], np.linalg.norm(fi[free], axis=1), np.linalg.norm(fc[free], axis=1), sp[free]


def fig_free_motion(root, out, name='adm6_1557'):
    _, fraw, fc, sp = _free_stats(root, name)
    fig, ax = plt.subplots(figsize=(3.6, 2.6))
    bins = np.linspace(0, 10, 41)
    ax.hist(fraw, bins, density=True, histtype='step', color=GREY, lw=1.2,
            label=f'raw estimate (median {np.median(fraw):.1f} N)')
    ax.hist(fc, bins, density=True, histtype='step', color=BLUE, lw=1.2,
            label=f'after $-Bv$ comp. (median {np.median(fc):.1f} N)')
    ax.axvline(5, color='#555555', ls=':', lw=0.8)
    ax.text(5.2, ax.get_ylim()[1] * 0.55, 'dead band 5 N', fontsize=6.5, color='#555555')
    ax.set_xlabel('force estimate in free motion [N]')
    ax.set_ylabel('density')
    ax.legend(frameon=False, fontsize=6.5, loc='upper right')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'free_motion_compensation.pdf'))
    plt.close(fig)
    return (np.median(fraw), np.median(fc), np.mean(fraw > 5), np.mean(fc > 5), sp.max())


# ---------------------------------------------------------------- free-motion tracking
def fig_tracking(root, out, name='adm6_1557', window=(18, 48)):
    d = bag(root, name, ['/franka/pose', '/franka/target', '/touch/buttons'])
    p, tg, b = d['/franka/pose'], d['/franka/target'], d['/touch/buttons']
    fig, axes = plt.subplots(2, 1, figsize=(6.3, 3.6), sharex=True,
                             gridspec_kw={'height_ratios': [2, 1]})
    for ax in axes:
        shade_clutch(ax, b)
    for k, c in zip(range(3), (BLUE, ORANGE, AQUA)):
        axes[0].plot(p[:, 0], p[:, 1 + k], color=c, lw=1.0, label='robot ' + 'xyz'[k])
        axes[0].plot(tg[:, 0], tg[:, 1 + k], '--', color=c, lw=0.8, alpha=0.8)
    axes[0].plot([], [], '--', color=GREY, label='stylus target')
    axes[0].set_ylabel('position [m]')
    axes[0].legend(ncol=4, frameon=False, loc='upper center', bbox_to_anchor=(0.5, 1.2))
    pe = np.column_stack([np.interp(tg[:, 0], p[:, 0], p[:, 1 + k]) for k in range(3)])
    err = np.linalg.norm(tg[:, 1:4] - pe, axis=1) * 1000
    axes[1].plot(tg[:, 0], err, '.', ms=1.2, color=BLUE)
    axes[1].set_ylabel('error [mm]')
    axes[1].set_xlabel('time [s]')
    axes[1].set_xlim(*window)
    sel = (tg[:, 0] > window[0]) & (tg[:, 0] < window[1])
    lo = min(p[(p[:, 0] > window[0]) & (p[:, 0] < window[1]), 1:4].min(), tg[sel, 1:4].min())
    hi = max(p[(p[:, 0] > window[0]) & (p[:, 0] < window[1]), 1:4].max(), tg[sel, 1:4].max())
    axes[0].set_ylim(lo - 0.02, hi + 0.02)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'tracking_free_motion.pdf'))
    plt.close(fig)
    return np.median(err[sel]), np.percentile(err[sel], 95)


if __name__ == '__main__':
    root, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    print(fig_hand_push(root, out))
    print(fig_free_motion(root, out))
    print(fig_tracking(root, out))
