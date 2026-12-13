# 10 December six-height runs: analysis scripts

Scripts used for the "Rolling at six heights" part of the website (written with AI assistance).
Paths inside point to a scratch folder (`/tmp/exp6/`): videos `vid/v<height>.mp4`, sensor exports
`raw/field_<height>.csv`. The sensor exports from Drive are cumulative (each holds every earlier run),
so each run is the rows after the previous file's length.

- `track.py HEIGHT`: line up frames on the ruler, build the time-position map along the table, follow the robot.
- `final.py`: scale from ruler ticks, sync on the middle of the 2 s pause, travel and hop counts.
- `graph.py`, `pos.py`, `fieldplot.py`: figures. `cube.py`: exact cube and point dipole field on the axis.
- `amp.py`: field amplitudes per run from the sensor logs.
