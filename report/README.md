# Project report (LaTeX)

Source of the project report. Content in English; every number comes from a measurement on the
hardware, named in the text, and statements without a measurement are marked as hypotheses.

Current state (2026-12-13): chapters 1-8 (the Touch alone and its connection to the FR3) are
written; chapter 9 is an outline of the robot-side chapters, which will be written once the
supervisor has approved the structure. The first full draft is kept in `drafts/2026-12-01/`.

## Build

- **Overleaf:** upload the whole `report/` folder, compiler pdfLaTeX, main document `main.tex`.
- **Local:** `cd report && latexmk -pdf main.tex` (TeX Live with `latexmk`).
- **GitHub:** every push that changes `report/` runs the workflow *Build report PDF*; the PDF is
  in the run's artifacts (`report-pdf`).

## Layout

| Path | Content |
|---|---|
| `main.tex` | preamble, macros (`\placeholder`, `\photoslot`, `\hypothesis`), chapter list |
| `chapters/` | one file per chapter or appendix (`chNN_*.tex`, `appX_*.tex`) |
| `drafts/` | earlier text that is not compiled (material for the robot-side chapters) |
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

Robot figures: extract the recordings of `results/2026-11-30/` and `results/2026-12-01/`
(project files) into one folder, then:

```bash
python3 report/scripts/make_figures.py --bags <folder with adm6_1557/, adm7_1607/, ...> \
    --calib <folder with force_calibration_2026-11-20_updown.csv> --out report/figures
```

All scripts need `numpy` and `matplotlib`.
