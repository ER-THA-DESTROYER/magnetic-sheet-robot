"""Rerun simulate_video with the dipole moment scaled to the measured field (field sensitivity check; driven by run_field_scaled.sh)."""
import os, sys
SIM = str(__import__("pathlib").Path(__file__).resolve().parents[1])
sys.path.insert(0, SIM); sys.path.insert(0, SIM + "/tools")
import matplotlib.figure
matplotlib.figure.Figure.savefig = lambda *a, **k: None   # do not overwrite docs/figures
import simulate_video as sv
sv.MOMENT = sv.MOMENT * float(os.environ["BR_SCALE"])
if __name__ == "__main__":
    sv.main()
