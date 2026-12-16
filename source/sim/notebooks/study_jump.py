"""Study: obstacle traversal by jumping (simulation only).

The sheet lies flat on the ground at rest with no field. A uniform field is then
switched on: the body snaps toward its curled shape, strikes the ground and
leaves it.

Parts:
  A  traversal of a wall of height h = 10 mm (54 t for the model thickness
     t = 0.185 mm; 10 t for the roughly 1 mm the team quoted for its sample)
     with a uniform 40 mT field switched on instantly at 15 deg, held for 50 ms, then off;
  B  jump height against field strength and against how fast the field rises;
  C  the supplied cube magnet below the plate, pole turned by 180 deg at
     several speeds (what the hardware stage could do);
  D  magnetization profiles compared at 30 mT.

Run from sim/:  python notebooks/study_jump.py
Writes docs/figures/jump_study.png, docs/figures/jump_study.json and the
website's data/jump_traversal.json. Simulation output, AI-assisted code.
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SIM = Path(__file__).resolve().parents[1]
ROOT = SIM.parent
# Website files: web/ next to sim/ in the working copy, the repository root when this is source/ in it.
WEB = ROOT / "web" if (ROOT / "web").is_dir() else ROOT.parent
sys.path.insert(0, str(SIM))

from model import magnetization as mag  # noqa: E402
from model.dynamics import Terrain, simulate  # noqa: E402
from model.field import PlanarDipole, UniformField, cube_moment  # noqa: E402
from model.params import value  # noqa: E402
from model.rod import Sheet  # noqa: E402

L = value("L")
MOMENT = cube_moment(value("magnet_Br"), value("magnet_side"))
WALL = (8.5e-3, 9.5e-3, 10.0e-3)            # x_left, x_right, height [m]
B_JUMP, A_JUMP = 40e-3, 15.0                  # field [T] and its direction [deg]
T_PULSE = 0.05                                # the reversed field is switched off after this time [s]
PROFILES = {
    "harmonic, 1 turn (Hu et al.)": lambda: mag.harmonic(L, value("beta_R")),
    "harmonic, 2 turns": lambda: mag.harmonic(L, value("beta_R"), turns=2.0),
    "uniform along the length": lambda: mag.uniform(0.0),
}


def make_sheet(profile="harmonic, 1 turn (Hu et al.)", N=16):
    return Sheet(L, value("w"), value("t"), value("E"), value("rho"), value("M"), PROFILES[profile](), N)


def uniform(B, deg):
    return UniformField(B * np.cos(np.radians(deg)), B * np.sin(np.radians(deg)))


def rest_state(sheet, field_at_full, t_ramp=0.02, t_rest=0.06):
    """Flat sheet centred on x = 0, field ramped on, motion left to die out."""
    q0 = np.concatenate([[-L / 2, sheet.t / 2], np.zeros(sheet.N)])
    out = simulate(sheet, lambda t: field_at_full(min(1.0, t / t_ramp)), q0, t_rest, terrain=Terrain(),
                   joint_damping=3e-4, record_dt=1e-3)
    return out.q[-1]


def clearance(out):
    """Height of the lowest point of the body above the ground at each recorded time [m]."""
    return np.array([out.nodes(i)[:, 1].min() for i in range(len(out.t))]) - out.sheet.t / 2


def flat_rest(sheet):
    """Flat on the ground, centred on x = 0, no field: the resting position."""
    return np.concatenate([[-L / 2, sheet.t / 2], np.zeros(sheet.N)])


def jump_uniform(args):
    """Peak clearance [mm] and travel [mm]: flat sheet at rest, uniform field at a0 rising to B in T s."""
    profile, B, a0, T = args
    sheet = make_sheet(profile)
    q = flat_rest(sheet)
    out = simulate(sheet, lambda t: uniform(B * (min(1.0, t / T) if T > 0 else 1.0), a0), q,
                   T + 0.14, terrain=Terrain(), record_dt=5e-4)
    return float(clearance(out).max() * 1e3), float((out.centroid[-1, 0] - out.centroid[0, 0]) * 1e3)


def jump_magnet(args):
    """Same for the cube magnet (dipole) a distance d below, pole turned from a0 by 180 deg in T s."""
    d, a0, T = args
    sheet = make_sheet()
    q = rest_state(sheet, lambda f: PlanarDipole((0.0, -d), MOMENT * f, np.radians(a0)), t_ramp=0.03, t_rest=0.08)
    out = simulate(sheet,
                   lambda t: PlanarDipole((0.0, -d), MOMENT, np.radians(a0 + 180.0 * (min(1.0, t / T) if T > 0 else 1.0))),
                   q, T + 0.15, terrain=Terrain(), record_dt=5e-4)
    return float(clearance(out).max() * 1e3)


def traversal(N=24):
    sheet = make_sheet(N=N)
    q = flat_rest(sheet)
    terrain = Terrain(walls=[WALL])
    off = UniformField(0.0, 0.0)
    out = simulate(sheet, lambda t: uniform(B_JUMP, A_JUMP) if t < T_PULSE else off, q, 0.30, terrain=terrain,
                   record_dt=5e-4)
    nodes = np.array([out.nodes(i) for i in range(len(out.t))])
    return sheet, out, nodes


def main():
    results = {"wall_mm": [w * 1e3 for w in WALL], "thickness_model_mm": value("t") * 1e3,
               "field_mT": B_JUMP * 1e3, "start": "flat at rest, no field", "direction_deg": A_JUMP, "pulse_ms": T_PULSE * 1e3}

    # ---- A: traversal
    sheet, out, nodes = traversal()
    r = sheet.t / 2
    over = (nodes[:, :, 0].max(axis=1) > WALL[0] - r) & (nodes[:, :, 0].min(axis=1) < WALL[1] + r)
    low = nodes[:, :, 1].min(axis=1) - r
    passed = bool(nodes[-1, :, 0].min() > WALL[1])
    results["traversal"] = {
        "links": sheet.N,
        "cleared_wall": passed,
        "lowest_point_above_wall_top_mm": float((low[over].min() - WALL[2]) * 1e3) if over.any() else None,
        "peak_clearance_mm": float(low.max() * 1e3),
        "landing_x_mm": float(out.centroid[-1, 0] * 1e3),
        "time_over_wall_ms": [float(out.t[over][0] * 1e3), float(out.t[over][-1] * 1e3)] if over.any() else None,
        "max_contact_penetration_mm": out.max_penetration * 1e3,
        "kinetic_energy_end_over_peak": float(out.kinetic[-1] / out.kinetic.max()),
    }
    mesh = {}
    for N in (16, 32):
        s2, o2, n2 = traversal(N)
        mesh[N] = {"peak_clearance_mm": float((n2[:, :, 1].min(axis=1).max() - s2.t / 2) * 1e3),
                   "landing_x_mm": float(o2.centroid[-1, 0] * 1e3),
                   "cleared_wall": bool(n2[-1, :, 0].min() > WALL[1])}
    results["traversal"]["other_meshes"] = mesh
    step = 2                                                   # 1 ms frames for the website
    (WEB / "data/jump_traversal.json").write_text(json.dumps({
        "is_simulation": True, "wall_mm": results["wall_mm"], "thickness_mm": sheet.t * 1e3,
        "field_mT": B_JUMP * 1e3, "direction_deg": A_JUMP,
        "t_ms": [round(float(t) * 1e3, 2) for t in out.t[::step]],
        "nodes_mm": np.round(nodes[::step] * 1e3, 3).tolist(),
    }, separators=(",", ":")))

    with ProcessPoolExecutor() as pool:
        # ---- B: field strength and reversal time
        strengths = [10, 15, 20, 25, 30, 35, 40]
        hero = "harmonic, 1 turn (Hu et al.)"
        res = list(pool.map(jump_uniform, [(hero, B * 1e-3, A_JUMP, 0.0) for B in strengths]))
        results["strength"] = [{"B_mT": B, "peak_clearance_mm": c, "travel_mm": dx} for B, (c, dx) in zip(strengths, res)]
        times = [0.0, 0.5e-3, 1e-3, 2e-3, 5e-3, 20e-3, 100e-3]
        res = list(pool.map(jump_uniform, [(hero, B_JUMP, A_JUMP, T) for T in times]))
        results["reversal_time"] = [{"T_ms": T * 1e3, "peak_clearance_mm": c} for T, (c, _) in zip(times, res)]

        # ---- C: supplied magnet below the plate
        cases = [(d, a0, T) for d in (0.030, 0.045) for T in (0.0, 5e-3, 50e-3, 300e-3) for a0 in (90, 0, -90, 180)]
        res = list(pool.map(jump_magnet, cases))
        table = {}
        for (d, a0, T), c in zip(cases, res):
            key = (d, T)
            if key not in table or c > table[key][0]:
                table[key] = (c, a0)
        results["cube_magnet_below"] = [
            {"distance_mm": d * 1e3, "T_ms": T * 1e3, "best_peak_clearance_mm": c, "best_start_pole_deg": a0}
            for (d, T), (c, a0) in table.items()]

        # ---- D: magnetization profiles at 30 mT, best of 12 field directions
        angles = range(0, 360, 30)
        results["profiles"] = []
        for name in PROFILES:
            res = list(pool.map(jump_uniform, [(name, 30e-3, a, 0.0) for a in angles]))
            best = int(np.argmax([c for c, _ in res]))
            results["profiles"].append({"profile": name, "best_peak_clearance_mm": res[best][0],
                                        "at_direction_deg": angles[best],
                                        "median_peak_clearance_mm": float(np.median([c for c, _ in res]))})

    (ROOT / "docs/figures/jump_study.json").write_text(json.dumps(results, indent=1))

    # ---- figure
    fig = plt.figure(figsize=(11, 7.5))
    ax = fig.add_axes([0.07, 0.42, 0.9, 0.53])
    ax.add_patch(plt.Rectangle((WALL[0] * 1e3, 0), (WALL[1] - WALL[0]) * 1e3, WALL[2] * 1e3, color="0.45"))
    ax.axhline(0, color="0.3", lw=1)
    stop = int(np.argmax(out.t > 0.15))
    picks = list(range(0, stop, 8))
    for k, i in enumerate(picks):
        ax.plot(nodes[i, :, 0] * 1e3, nodes[i, :, 1] * 1e3, color=plt.cm.viridis(k / len(picks)), lw=1.6)
    ax.plot(out.centroid[:stop, 0] * 1e3, out.centroid[:stop, 1] * 1e3, color="0.6", lw=0.8, ls="--")
    ax.set_aspect("equal")
    ax.set_xlim(-6, 36)
    ax.set_ylim(-1, 25)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    tr = results["traversal"]
    ax.set_title(f"SIMULATION: jump from rest over a {WALL[2] * 1e3:.0f} mm wall, uniform {B_JUMP * 1e3:.0f} mT switched on at t = 0 "
                 f"(shape every 4 ms, dark to light; peak clearance {tr['peak_clearance_mm']:.1f} mm)", fontsize=10)
    ax2 = fig.add_axes([0.07, 0.08, 0.25, 0.25])
    ax2.plot([s["B_mT"] for s in results["strength"]], [s["peak_clearance_mm"] for s in results["strength"]], "o-")
    ax2.axhline(WALL[2] * 1e3, color="0.45", ls=":")
    ax2.set_xlabel("field strength (mT)")
    ax2.set_ylabel("peak clearance (mm)")
    ax3 = fig.add_axes([0.39, 0.08, 0.25, 0.25])
    ax3.semilogx([max(s["T_ms"], 0.1) for s in results["reversal_time"]],
                 [s["peak_clearance_mm"] for s in results["reversal_time"]], "o-")
    ax3.axhline(WALL[2] * 1e3, color="0.45", ls=":")
    ax3.set_xlabel("field rise time (ms; 0.1 = instant)")
    ax4 = fig.add_axes([0.71, 0.08, 0.26, 0.25])
    for d in (30.0, 45.0):
        rows = [r for r in results["cube_magnet_below"] if r["distance_mm"] == d]
        ax4.semilogx([max(r["T_ms"], 0.1) for r in rows], [r["best_peak_clearance_mm"] for r in rows], "o-",
                     label=f"cube magnet {d:.0f} mm below")
    ax4.axhline(WALL[2] * 1e3, color="0.45", ls=":")
    ax4.set_xlabel("pole reversal time (ms; 0.1 = instant)")
    ax4.legend(fontsize=8)
    fig.savefig(ROOT / "docs/figures/jump_study.png", dpi=150)
    print(json.dumps(results, indent=1))


if __name__ == "__main__":
    main()
