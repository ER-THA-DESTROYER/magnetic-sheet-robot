# Python reference model, tracking tools and tracked data

Snapshot of the project's Python side, copied here so the website repository holds all the source.

- `sim/model/`: the model (`rod.py` statics, `dynamics.py` dynamics, `field.py` dipole field,
  `params.py` parameter table with sources) and the tracking helpers.
- `sim/tests/`: tests (`python -m pytest -q` inside `sim/`).
- `sim/tools/`: command-line tools: `track_magnet.py`, `track_robot.py` (3 December recording),
  `track_sideview.py` (8 December clips), `simulate_video.py` (model driven by a tracked magnet).
- `sim/notebooks/`: studies (static shapes under the magnet, obstacle jump).
- `data/tracked/`: tracked robot and magnet positions for the three recordings.
- `motor_log_instructions.md`: what the Arduino should log for the simulator to read it.

The tools expect the layout `sim/`, `data/`, `docs/figures/` next to each other. The original videos
are not in the repository. Needs Python 3 with NumPy, SciPy, Matplotlib, OpenCV and scikit-image.
Written with AI assistance (Claude Code); see the AI-use statement on the website.
