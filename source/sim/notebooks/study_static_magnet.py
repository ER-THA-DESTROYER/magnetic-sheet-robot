"""Study: static shape of the sheet on the ground vs magnet distance.

The magnet (point dipole, supplied N52 cube) sits on the vertical line through
the sheet's centre, below or above the ground, and is brought in from 120 mm.
Each distance starts from the previous equilibrium (continuation), the sheet's
centroid is held laterally (stand-in for static friction).

Run from sim/:  python notebooks/study_static_magnet.py
Writes docs/figures/static_magnet_cases.png and static_magnet_cases.csv.
Simulation output, AI-assisted code.
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))

from model import magnetization as mag  # noqa: E402
from model.field import PlanarDipole, cube_moment  # noqa: E402
from model.params import value  # noqa: E402
from model.rod import Sheet, diagnose, ramp_statics  # noqa: E402

L, K, G = value("L"), value("ground_K"), value("g")
MOMENT = cube_moment(value("magnet_Br"), value("magnet_side"))
N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
sheet = Sheet(L, value("w"), value("t"), value("E"), value("rho"), value("M"),
              mag.harmonic(L, value("beta_R")), N)
q_flat = np.concatenate([[-L / 2, sheet.t / 2], np.zeros(N)])
distances = np.arange(120.0, 34.9, -2.5) * 1e-3     # m, far to near
report_at = (0.060, 0.050, 0.040)

rows = []
fig, axes = plt.subplots(2, 4, figsize=(13, 5.5), sharex=True, sharey=True)
for r, (side, side_name) in enumerate(((-1.0, "below"), (+1.0, "above"))):
    for c, pole_deg in enumerate((90, -90, 0, 180)):
        def field_at(d, side=side, pole_deg=pole_deg):
            return PlanarDipole((0.0, side * d), MOMENT, np.deg2rad(pole_deg))

        ramp = ramp_statics(sheet, field_at, distances, q0=q_flat, g=G,
                            ground_K=K, hold_centroid_x=0.0)
        ax = axes[r, c]
        for d, res in zip(ramp.fractions, ramp.results):
            if not any(np.isclose(d, x) for x in report_at):
                continue
            B = field_at(d).B(np.array([[0.0, sheet.t / 2]]))[0]
            dg = diagnose(sheet, res, field_at(d), g=G, ground_K=K)
            y = res.nodes[:, 1] - sheet.t / 2
            rows.append(dict(
                side=side_name, pole_deg=pole_deg, distance_mm=round(d * 1e3, 1),
                Bx_mT=B[0] * 1e3, By_mT=B[1] * 1e3, converged=res.converged,
                stable=res.stable,
                max_height_mm=y.max() * 1e3,
                end_to_end_mm=np.linalg.norm(res.nodes[-1] - res.nodes[0]) * 1e3,
                end0_height_mm=y[0] * 1e3, end1_height_mm=y[-1] * 1e3,
                n_contact=dg["n_contact"],
                Fmag_y_over_weight=dg["F_mag"][1] / dg["weight"],
                mu_required=dg["mu_required"]))
            ax.plot(res.nodes[:, 0] * 1e3, y * 1e3, lw=2, label=f"{d * 1e3:.0f} mm")
        note = (f"lifts off at {ramp.liftoff_fraction * 1e3:.1f} mm"
                if ramp.lifted_off else "rests at all distances")
        rows.append(dict(side=side_name, pole_deg=pole_deg, distance_mm="liftoff",
                         max_height_mm=(ramp.liftoff_fraction * 1e3
                                        if ramp.lifted_off else "none")))
        ax.axhline(0, color="0.6", lw=1)
        ax.set_aspect("equal")
        ax.set_title(f"magnet {side_name}, pole at {pole_deg}°\n{note}", fontsize=9)
        if ax.lines[:-1]:
            ax.legend(fontsize=7, title="distance", title_fontsize=7)
        if r == 1:
            ax.set_xlabel("x [mm]")
        if c == 0:
            ax.set_ylabel("height above ground [mm]")
fig.suptitle(f"SIMULATION: sheet on the ground under the N52 cube (dipole model), "
             f"N = {N} links, Hu et al. 2018 sheet parameters", fontsize=10)
fig.tight_layout()
out = SIM.parent / "docs" / "figures"
fig.savefig(out / "static_magnet_cases.png", dpi=150)
keys = list(rows[0].keys())
with open(out / "static_magnet_cases.csv", "w", newline="") as fh:
    wr = csv.DictWriter(fh, fieldnames=keys)
    wr.writeheader()
    wr.writerows(rows)
for row in rows:
    print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()})
