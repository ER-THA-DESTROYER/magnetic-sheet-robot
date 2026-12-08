"""Figure: static sheet shapes in a uniform field (C and V shapes of Hu et al.).

Run from sim/:  python notebooks/fig_statics_shapes.py
Writes docs/figures/statics_shapes.png. Simulation output, AI-assisted code.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))

from model import magnetization as mag  # noqa: E402
from model.field import UniformField  # noqa: E402
from model.params import value  # noqa: E402
from model.rod import Sheet, solve_statics  # noqa: E402

L, beta = value("L"), value("beta_R")
sheet = Sheet(L, value("w"), value("t"), value("E"), value("rho"), value("M"),
              mag.harmonic(L, beta), N=60)
levels_mT = [2.0, 5.0, 10.0, 18.5]

fig, axes = plt.subplots(1, 2, figsize=(9, 4), sharey=True)
for ax, sign, title in zip(
        axes, (-1.0, 1.0),
        ("B antiparallel to [cos βR, sin βR]: 'C' shape",
         "B parallel to [cos βR, sin βR]: 'V' shape")):
    q = None
    B_now = 0.0
    for B_mT in levels_mT:
        for B in np.linspace(B_now, B_mT * 1e-3, 6)[1:]:
            res = solve_statics(
                sheet, UniformField(sign * B * np.cos(beta), sign * B * np.sin(beta)),
                q0=q, fix_base=True, g=0.0)
            q = np.concatenate([[res.x0, res.y0], res.theta])
        B_now = B_mT * 1e-3
        # draw in a frame centred on the sheet's centroid
        p = (res.nodes - res.nodes.mean(axis=0)) * 1e3
        ax.plot(p[:, 0], p[:, 1], lw=2, label=f"{B_mT:g} mT")
    ax.plot([-L / 2 * 1e3, L / 2 * 1e3], [0, 0], color="0.6", lw=1, ls="--", label="0 mT")
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x [mm]")
    ax.legend(title="|B|", fontsize=8)
axes[0].set_ylabel("y [mm]")
fig.suptitle("SIMULATION: free sheet in a uniform field, no gravity "
             "(Hu et al. 2018 parameters, N = 60 links)", fontsize=10)
fig.tight_layout()
out = SIM.parent / "docs" / "figures" / "statics_shapes.png"
fig.savefig(out, dpi=160)
print(out)
