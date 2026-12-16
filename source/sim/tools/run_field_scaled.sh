#!/bin/zsh
# Field sensitivity of the video comparison (2026-12-14, report Section 5).
# Reruns simulate_video.py with the dipole moment scaled so its on-axis Bz matches the
# Infineon readings (field table on the website Validation page):
#   21.3 mm: 149.5 / 165.1 = 0.906 (Exp. 3; Exp. 2 clipped)   29.3 mm: 0.97   45.3 mm: 17.6 / 17.2 = 1.023 (Exp. 2)
# plus a control (scale 1) and a field sweep at the article size for Experiment 1.
# About 2 min per run on 10 cores. Results go to data/compare/field_scaled/.
TOOLS="$(cd "$(dirname "$0")" && pwd)"
OUT="$TOOLS/../../data/compare/field_scaled"; mkdir -p "$OUT"
PY=${PY:-python3}                     # set PY=/path/to/python to use another interpreter
cd "$TOOLS/.."
r() { local out=$1 scale=$2 stem=$3; shift 3
      BR_SCALE=$scale $PY "$TOOLS/simulate_video_field_scaled.py" $stem "$OUT/$out" "$@" > "$OUT/${out%.json}.log" 2>&1; echo "done $out"; }
E1=(--depth-mm 29.5 --x0-mm 5.6 --window 24 72 --roll 44 54)
C21=(--depth-mm 21.3 --x0-mm 0 --window 0 18.8 --roll 1 8)
C45=(--depth-mm 45.3 --x0-mm 0 --window 0 12 --roll 2.5 9.5)
r ctrl_21_1.25_s1.json 1.0 20261208_sideview-21mm_01 --size-scale 1.25 $C21
r 21_1.00_s0.906.json 0.906 20261208_sideview-21mm_01 --size-scale 1.0 $C21
r 21_1.25_s0.906.json 0.906 20261208_sideview-21mm_01 --size-scale 1.25 $C21
r e1_1.00_s0.97.json 0.97 20261203_sideview-magnet_01 --size-scale 1.0 $E1
r e1_1.25_s0.97.json 0.97 20261203_sideview-magnet_01 --size-scale 1.25 $E1
r 45_1.00_s1.023.json 1.023 20261208_sideview-45mm_01 --size-scale 1.0 $C45
r 45_1.25_s1.023.json 1.023 20261208_sideview-45mm_01 --size-scale 1.25 $C45
for sc in 0.8 0.6 0.4; do r e1_1.00_s$sc.json $sc 20261203_sideview-magnet_01 --size-scale 1.0 $E1; done
