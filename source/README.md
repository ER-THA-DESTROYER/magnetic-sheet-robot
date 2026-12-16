# Python reference model, tracking tools and tracked data

Snapshot of the project's Python side, copied here so the website repository holds all the source.

- `sim/model/`: the model (`rod.py` statics, `dynamics.py` dynamics, `field.py` dipole field,
  `params.py` parameter table with sources) and the tracking helpers.
- `sim/tests/`: tests (`python -m pytest -q` inside `sim/`).
- `sim/tools/`: command-line tools: `track_magnet.py`, `track_robot.py` (3 December recording),
  `track_sideview.py` (8 December clips), `simulate_video.py` (model driven by a tracked magnet),
  `simulate_video_field_scaled.py` and `run_field_scaled.sh` (the same comparison with the dipole scaled
  to the Hall sensor readings, about 2 min per run), `report_figures.py` (report Figures 2 to 4) and
  `report_jig_figure.py` (report Figure 1, relabelled from `../media/jig_side_view.png`).
- `sim/notebooks/`: studies (static shapes under the magnet, obstacle jump).
- `data/tracked/`: tracked robot and magnet positions for the three recordings.
- `data/compare/`: `simulate_video.py` results for the three recordings with the article model
  (`_size1.00`) and the refined model (`_size1.25`). `field_scaled/` holds the field-scaled reruns.
- `docs/figures/`: the report figures (`fig1_jig.png` to `fig4_jump.png`) and `jump_study.json`
  (obstacle study results, read by `report_figures.py`).
- `motor_log_instructions.md`: what the Arduino should log for the simulator to read it.

The tools expect the layout `sim/`, `data/`, `docs/figures/` next to each other, with the website
files one level up. Run them from `source/`, for example `python sim/tools/report_figures.py`. The original videos
are not in the repository. Needs Python 3 with NumPy, SciPy, Matplotlib, OpenCV and scikit-image.
Written with AI assistance (Claude Code); see the AI-use statement on the website.
