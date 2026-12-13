# web/: project website and in-browser simulator

Static site, no build step.

- View locally: `cd web && python3 -m http.server 8765`, then open http://127.0.0.1:8765
  (it must be served over http; opening `index.html` as a file will not load the modules).
- Test the JS solver against the Python reference: `cd web && node --test`

| File | Role |
|---|---|
| `index.html` | home page: video, overview, links to the sections |
| `design.html`, `modeling.html`, `validation.html`, `references.html`, `team.html` | the five required sections (Design and Fabrication; Modeling and Simulation with the simulator; Experiments and Comparison), references and AI use, team |
| `style.css`, `site.js` | cream and green theme; header height for the sticky simulator |
| `hardware.js` | 3 December recording with tracking and simulation overlay (Experimental validation page) |
| `sim.js` | solver, port of `sim/model/` (Python is the reference) |
| `view.js` | three.js 3D view |
| `app.js` | simulator controls and readouts |
| `data/params.json`, `data/reference_cases.json` | written by `sim/tools/export_reference.py` |
| `data/comparison.json` | written by `sim/tools/compare_video.py` |
| `media/` | videos shown on the page |
| `vendor/` | three.js r160 (MIT license, see `THREE_LICENSE`) |

## Replacing the placeholder video with a real recording

1. Put the video and its actuation CSV (columns `t, magnet_x, magnet_y, magnet_z, magnet_angle`,
   mm and degrees, one row per frame) in `data/exp/`, plus a `<stem>_meta.json` with `video`,
   `actuation`, `fps`, `px_per_mm`, `origin_px` (pixel of x = 0 on the ground surface under the
   sheet), `frame_size`, `sheet_thickness_mm`, and `what` (a one-line description).
2. `cd sim && python tools/track_video.py ../data/exp/<stem>_meta.json`
3. `python tools/compare_video.py ../data/exp/<stem>_meta.json`
4. Copy the video to `web/media/` and point the two `<video>` tags in `index.html` at it.
   The "placeholder" notices disappear from the comparison once the meta file has no `hidden_truth`.

The placeholder pipeline: `python tools/make_dummy_video.py` writes the synthetic video to `data/dummy/`.
