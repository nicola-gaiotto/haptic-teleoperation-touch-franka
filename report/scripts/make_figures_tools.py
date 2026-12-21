# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Report versions of the figures made by tools/analysis (same data and numbers, report style:
serif fonts as in make_figures.py, stylus in blue and robot in orange as in the other figures).

Usage (from the repository root):
    python3 report/scripts/make_figures_tools.py --final <video_1709 bag dir> \
        --delay <folder with the dly_* and rel_* bag dirs> \
        [--video <phone video .mp4> --video-bag <video_dly250 bag dir>] --out report/figures
Writes final_B_delay_error_vs_speed.pdf, delay_R1_effect.pdf, delay_R2_tracking_example.pdf,
delay_R6_oscillation_vs_delay.pdf and, with --video, delay_R3_video.pdf (needs ffmpeg).
"""
import argparse
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'tools', 'analysis'))

import final_tracking_figures as ft  # noqa: E402  (sets its own style first)
import make_figures as mf            # noqa: E402  (report style overrides it)
FT_TOPICS = ft.TOPICS
import delay_figures as dfig         # noqa: E402  (changes ft.TOPICS for its own bags)
DELAY_TOPICS = ft.TOPICS
import delay_video_figure as dvf     # noqa: E402  (changes ft.TOPICS for its own bag)
VIDEO_TOPICS = ft.TOPICS

mf.plt.rcParams.update({'savefig.dpi': 200, 'axes.axisbelow': True})
dfig.BLUE = mf.BLUE
dfig.STYLUS, dfig.ROBOT = mf.BLUE, mf.ORANGE
# Sizes for printing at the text width (6.3 in), so that the fonts keep their size in points.
dfig.FIGSIZE.update({'R1': (6.3, 2.5), 'R2': (6.3, 4.1), 'R6': (5.8, 6.8)})
dfig.FS_TITLE, dfig.FS_TEXT = 8, 6.5
dvf.FIGSIZE, dvf.HEIGHT_RATIOS = (6.3, 4.4), (1.35, 1)
dvf.FS_TITLE, dvf.FS_LEGEND, dvf.FS_NOTE = 8, 7, 6
dvf.STYLUS, dvf.ROBOT = mf.BLUE, mf.ORANGE
R1_TITLES = ('Robot lag [ms]', 'Tracking error, RMS [mm]', 'Drag on the stylus [N]')
_save = ft.save


def save(fig, out, name):
    """ft.save with shorter labels for the three narrow panels of R1."""
    if name == 'delay_R1_effect':
        for ax, title in zip(fig.axes, R1_TITLES):
            ax.set_title(title, loc='left', fontsize=7.5)
            ax.set_xlabel('delay each way [ms]', fontsize=7)
            ax.tick_params(labelsize=6)
            for t in ax.texts:
                t.set_fontsize(5.5)
        drag = fig.axes[2]
        drag.set_ylim(0, 1.9)
        for t in drag.texts:
            if t.get_text() == '1.50':
                t.set_text('1.5')
            elif t.get_text().startswith('Touch force limit'):
                t.set_position((-0.4, 1.7))
    _save(fig, out, name)


ft.save = save


def run(module, args):
    argv = sys.argv
    sys.argv = ['x'] + args
    try:
        module.main()
    finally:
        sys.argv = argv


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--final', required=True)
    ap.add_argument('--delay', required=True)
    ap.add_argument('--video', help='phone video of the session video_dly250 (.mp4)')
    ap.add_argument('--video-bag', help='bag dir video_dly250')
    ap.add_argument('--out', default='report/figures')
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        ft.TOPICS = FT_TOPICS
        run(ft, [a.final, tmp])
        shutil.copy(os.path.join(tmp, 'B_delay_error_vs_speed.pdf'),
                    os.path.join(a.out, 'final_B_delay_error_vs_speed.pdf'))
        ft.TOPICS = DELAY_TOPICS
        run(dfig, [a.delay, tmp])
        for name in ('delay_R1_effect', 'delay_R2_tracking_example', 'delay_R6_oscillation_vs_delay'):
            shutil.copy(os.path.join(tmp, name + '.pdf'), os.path.join(a.out, name + '.pdf'))
        if a.video:
            ft.TOPICS = VIDEO_TOPICS
            run(dvf, [a.video, a.video_bag, tmp])
            shutil.copy(os.path.join(tmp, 'delay_R3_video.pdf'),
                        os.path.join(a.out, 'delay_R3_video.pdf'))


if __name__ == '__main__':
    main()
