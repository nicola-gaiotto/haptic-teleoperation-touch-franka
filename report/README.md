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

Delay-error figure and time-delay figures: `tools/analysis/final_tracking_figures.py` and
`tools/analysis/delay_figures.py` of the repository (copies of their output are in `figures/`).

Robot figures (delay before/after tuning, final tracking, contact comparison, hand push, pick and
place): extract the recordings of `results/2026-11-24/` (lag1, lag7), `results/2026-11-30/`,
`results/2026-12-01/` and `results/2026-12-07/` (speed2, video) of the project files into one
folder, then:

```bash
python3 report/scripts/make_figures.py --bags <folder with adm6_1557/, adm7_1607/, ...> \
    --calib <folder with force_calibration_2026-11-20_updown.csv> --out report/figures
```

All scripts need `numpy` and `matplotlib`.
