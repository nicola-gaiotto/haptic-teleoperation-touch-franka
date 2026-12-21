# Project report (LaTeX)

Source of the project report. Content in English; every number comes from a measurement on the
hardware, named in the text, and statements without a measurement are marked as hypotheses.

Structure agreed with the supervisor (2026-12-14): Part I is the project report (chapters 1-7),
Part II a user manual for future students (chapters 8-10: setup, operation, troubleshooting and
calibration). Current state (2026-12-16): both parts written, photos, screenshots and video frames of 16 December inserted.
Earlier drafts are kept, not compiled, in `drafts/`.

## Build

- **Overleaf:** upload the whole `report/` folder, compiler pdfLaTeX, main document `main.tex`.
- **Local:** `cd report && latexmk -pdf main.tex` (TeX Live with `latexmk`).
- **GitHub:** every push that changes `report/` runs the workflow *Build report PDF*; the PDF is
  in the run's artifacts (`report-pdf`).

## Layout

| Path | Content |
|---|---|
| `main.tex` | preamble, macros (`\placeholder`, `\photoslot`, `\photolabel`, `\hypothesis`), chapter list |
| `chapters/` | one file per chapter or appendix (`chNN_*.tex`, `appX_*.tex`) |
| `drafts/` | earlier, longer versions of the text, not compiled |
| `figures/` | figures; `figures/photos/` holds the photos taken in the lab |
| `references.bib` | bibliography (natbib, `IEEEtranN`) |
| `scripts/` | scripts that generate the figures from data, no ROS needed |

Orange **TO DO** boxes (`\placeholder{...}`) and dashed photo slots (`\photoslot{...}`) mark
material still to be produced (photos, screenshots, videos, measurements); none must be left
before submission: `grep -n "placeholder\|photoslot" report/chapters/*.tex`.

## Regenerating the figures

Touch figures (kinematic workspace, gravity model), from the data in the repository:

```bash
python3 report/scripts/make_figures_touch.py          # run from the repository root
```

Robot figures (delay before/after tuning, final tracking, contact comparison, hand push, pick and
place, force calibration): extract the recordings of `results/2026-11-24/` (lag1, lag7),
`results/2026-11-30/`, `results/2026-12-01/` and `results/2026-12-07/` (speed2, video) of the
project files into one folder, then:

```bash
python3 report/scripts/make_figures.py --bags <folder with lag1_1145/, adm6_1557/, ...> \
    --calib <results/2026-11-20> --final-check <results/2026-12-15/force_check_1512.csv> \
    --out report/figures
```

Delay-error and time-delay figures, in the report style, from the scripts of `tools/analysis`
(the numbers they print are those of chapter 6):

```bash
python3 report/scripts/make_figures_tools.py --final <video_1709 bag folder> \
    --delay <folder with the dly_* and rel_* bag folders of 2026-12-15, -17 and -18> \
    [--video <phone video IMG_9084.mp4> --video-bag <video_dly250 bag folder>] --out report/figures
```

With `--video` it also writes the video figure `delay_R3_video.pdf` (needs `ffmpeg`).

All scripts need `numpy` and `matplotlib`.
