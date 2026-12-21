#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Video frames and stylus/robot position without delay and with the same delay each way
(lab 2026-12-18, recording video_dly250 and the phone video of the same session).
Needs ffmpeg; no ROS.

Usage: delay_video_figure.py <video.mp4> <bag_dir> <out_dir> [--offset S]
  --offset  bag time minus video time [s] (29 for video_dly250: found by matching the robot
            motion seen in the video with the recorded robot speed).
Figure delay_R3_video (.png, .pdf): one column without delay, one with 250 ms each way; on
top a video frame, below the left-right position of the stylus target and of the robot over
6 s, with the frame time marked.
"""
import argparse
import os
import subprocess
import tempfile

import numpy as np

import final_tracking_figures as ft     # rosbag reader of the final-system figures

plt = ft.plt
ft.TOPICS = ('/franka/pose', '/touch_to_franka/target_local', '/touch/buttons')
BLUE, ORANGE = '#0072B2', '#E69F00'
CASES = (('No added delay', 45.0, 48.5), ('250 ms each way', 86.0, 89.6))   # title, start, frame [s]
FIGSIZE = (10, 6.2)                       # [in]; the report script prints it at the text width
FS_TITLE, FS_LEGEND, FS_NOTE = 11, 9, 8
HEIGHT_RATIOS = (1.1, 1)                  # video frames, positions
STYLUS, ROBOT = ORANGE, BLUE


def frame(video, t):
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'f.png')
        subprocess.run(['ffmpeg', '-v', 'error', '-y', '-ss', f'{t:.2f}', '-i', video,
                        '-frames:v', '1', out], check=True)
        return plt.imread(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('video'); ap.add_argument('bag'); ap.add_argument('out')
    ap.add_argument('--offset', type=float, default=29.0)
    a = ap.parse_args()
    d = ft.read_bag(a.bag)
    t0 = d['/touch/buttons'][0, 0]
    tl, p = d['/touch_to_franka/target_local'], d['/franka/pose']
    fig, axs = plt.subplots(2, 2, figsize=FIGSIZE, gridspec_kw=dict(height_ratios=HEIGHT_RATIOS))
    for col, (title, start, tf) in enumerate(CASES):
        img = frame(a.video, tf - a.offset)
        axs[0, col].imshow(img)
        axs[0, col].set_axis_off()
        axs[0, col].set_title(title, loc='left', fontsize=FS_TITLE)
        ms = (tl[:, 0] - t0 >= start) & (tl[:, 0] - t0 <= start + 6)
        mr = (p[:, 0] - t0 >= start) & (p[:, 0] - t0 <= start + 6)
        x0 = np.median(p[mr, 1])
        ax = axs[1, col]
        ax.plot(tl[ms, 0] - t0 - start, (tl[ms, 1] - x0) * 100, color=STYLUS, label='stylus (target)')
        ax.plot(p[mr, 0] - t0 - start, (p[mr, 1] - x0) * 100, color=ROBOT, label='robot')
        ax.axvline(tf - start, color='#888888', lw=1, ls='--')
        ax.set_xlabel('time [s]')
        if col == 0:
            ax.set_ylabel('left-right position [cm]')
            ax.legend(frameon=False, fontsize=FS_LEGEND)
    for col, (_, start, tf) in enumerate(CASES):
        ax = axs[1, col]
        lo, hi = ax.get_ylim()
        ax.text(tf - start + 0.08, lo + 0.04 * (hi - lo), 'frame above', fontsize=FS_NOTE,
                color='#888888', va='bottom')
    fig.tight_layout()
    ft.save(fig, a.out, 'delay_R3_video')


if __name__ == '__main__':
    main()
