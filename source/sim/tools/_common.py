"""Shared helpers for the command-line tools in sim/tools/."""
import csv
import sys
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parents[1]
ROOT = SIM.parent
sys.path.insert(0, str(SIM))

from model import magnetization as mag  # noqa: E402
from model.field import PlanarDipole, cube_moment  # noqa: E402
from model.params import value  # noqa: E402
from model.rod import Sheet, ramp_statics  # noqa: E402


def nominal_sheet(N=40, E_scale=1.0, M_scale=1.0):
    return Sheet(value("L"), value("w"), value("t"), value("E") * E_scale,
                 value("rho"), value("M") * M_scale,
                 mag.harmonic(value("L"), value("beta_R")), N)


def read_actuation(path):
    """Actuation CSV (data contract columns) -> dict of float arrays."""
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def simulate_actuation(sheet, act, approach_from_mm=120.0):
    """Static shape for every actuation row, following the magnet path.

    Plane of the model: x = travel, y = up. The magnet is brought in from
    approach_from_mm along its first pose direction so the first row is reached
    the same way the sheet would reach it physically.
    Returns a list of (N+1, 2) node arrays in mm (None where no resting state).
    """
    moment = cube_moment(value("magnet_Br"), value("magnet_side"))
    pos = np.column_stack([act["magnet_x"], act["magnet_y"]]) * 1e-3
    ang = np.deg2rad(act["magnet_angle"])
    d0 = np.linalg.norm(pos[0])
    lead = [pos[0] / d0 * d for d in np.arange(approach_from_mm * 1e-3, d0, -2.5e-3)]
    poses = [(p, ang[0]) for p in lead] + list(zip(pos, ang))

    def field_at(i):
        p, a = poses[int(i)]
        return PlanarDipole(p, moment, a)

    q0 = np.concatenate([[-sheet.L / 2, sheet.t / 2], np.zeros(sheet.N)])
    ramp = ramp_statics(sheet, field_at, range(len(poses)), q0=q0, g=value("g"),
                        ground_K=value("ground_K"), hold_centroid_x=0.0)
    shapes = [r.nodes * 1e3 for r in ramp.results][len(lead):]
    return shapes + [None] * (len(pos) - len(shapes))
