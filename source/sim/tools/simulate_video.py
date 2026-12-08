"""Drive the dynamic model with the magnet motion tracked in a hardware video.

    simulate_video.py STEM OUT.json [--speedup 20] [--links 16]

Reads data/tracked/STEM_robot.csv (magnet position and rotation, robot track).
The magnet is a point dipole on the servo axis. Its motion between T_START and
T_END of the video is replayed `speedup` times faster than real time (the robot
responds in milliseconds, the stage moves over seconds, so the motion stays
quasi-static; check by changing --speedup).

Not known from the video, so every combination is run and the one whose robot
position follows the tracked robot best is kept (reported as calibrated):
  * which way the sheet lies (4 placements of the magnetization profile),
  * the pole direction at the start (4 values 90 deg apart, because the tracked
    holder edge fixes the angle only up to a quarter turn),
  * the rotation sense in the model plane.
The sheet is the design sheet (3.7 x 1.5 x 0.185 mm) with L, w and t multiplied
together by --size-scale. 1.0 is the baseline model; the default is the calibrated
effective size factor of params.py (1.25, fitted on the 3 December recording and
checked on the two 8 December clips).

Writes OUT.json (simulated shape for every 30 Hz video sample, mm, plate frame,
x measured from the robot's parked start, y up from the plate surface) and
docs/figures/STEM_sim_vs_video.png.
"""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from _common import ROOT
from model import magnetization as mag
from model.dynamics import Terrain, simulate
from model.field import PlanarDipole, cube_moment
from model.params import value
from model.rod import Sheet

# Geometry read off the video (estimated; see docs/ai_log.md 2026-12-06):
MAGNET_DEPTH = 29.5e-3     # servo axis below the plate surface [m]; 332 px at 11.24 px/mm
MAGNET_X0 = 5.6e-3         # servo axis minus robot x at the start [m]; +/- 2 mm
T_START, T_END = 24.0, 72.0  # video time window that is simulated [s]
MU = 0.5                   # friction coefficient (assumed)
L = value("L")
MOMENT = cube_moment(value("magnet_Br"), value("magnet_side"))
PLACEMENTS = {             # the same sheet put down four ways: (turns, phase)
    "as drawn": (1.0, value("beta_R")),
    "turned end for end": (1.0, np.pi - value("beta_R")),
    "upside down": (-1.0, -value("beta_R")),
    "upside down, turned": (-1.0, value("beta_R") - np.pi),
}


def load(stem, x0=MAGNET_X0):
    d = np.genfromtxt(ROOT / f"data/tracked/{stem}_robot.csv", delimiter=",", names=True)
    t = d["t_video_s"]
    ok = ~np.isnan(d["magnet_angle_deg"])
    angle = np.interp(t, t[ok], d["magnet_angle_deg"][ok])
    okx = ~np.isnan(d["x_mm"])
    return {"t": t, "magnet_x": d["magnet_x_mm"] * 1e-3 + x0, "angle": angle,
            "robot_x": np.interp(t, t[okx], d["x_mm"][okx]), "height": d["height_mm"], "width": d["width_mm"]}


def run(args):
    stem, placement, pole0, sense, speedup, N, size, depth, x0, T_START, T_END = args
    data = load(stem, x0)
    turns, beta = PLACEMENTS[placement]
    sheet = Sheet(L * size, value("w") * size, value("t") * size, value("E"), value("rho"), value("M"),
                  mag.harmonic(L * size, beta, turns=turns), N)
    t, mx = data["t"], data["magnet_x"]
    pole = np.radians(pole0 + sense * (data["angle"] - data["angle"][0]))
    terrain = Terrain(mu=MU)

    def magnet(tv, strength=1.0):
        return PlanarDipole((np.interp(tv, t, mx), -depth), MOMENT * strength, np.interp(tv, t, pole))

    q0 = np.concatenate([[-sheet.L / 2, sheet.t / 2], np.zeros(N)])
    rest = simulate(sheet, lambda s: magnet(T_START, min(1.0, s / 0.03)), q0, 0.08, terrain=terrain,
                    joint_damping=3e-4, record_dt=1e-2)
    out = simulate(sheet, lambda s: magnet(T_START + s * speedup), rest.q[-1], (T_END - T_START) / speedup,
                   terrain=terrain, joint_damping=3e-4, record_dt=1.0 / 30.0 / speedup)
    nodes = np.array([out.nodes(i) for i in range(len(out.t))]) * 1e3
    x_start = nodes[0, :, 0].mean()
    nodes[:, :, 0] -= x_start                       # x from the robot's parked start, like the track
    tv = T_START + out.t * speedup
    x_sim = nodes[:, :, 0].mean(axis=1)
    x_trk = np.interp(tv, t, data["robot_x"])
    rms = float(np.sqrt(np.mean((x_sim - x_trk) ** 2)))
    return {"placement": placement, "pole0_deg": pole0, "sense": sense, "rms_x_mm": rms,
            "start_shift_mm": float(x_start), "t": tv, "nodes": nodes, "thickness_mm": sheet.t * 1e3}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stem")
    ap.add_argument("out")
    ap.add_argument("--speedup", type=float, default=20.0)
    ap.add_argument("--links", type=int, default=16)
    ap.add_argument("--size-scale", type=float, default=value("size_factor"),
                    help="uniform factor on L, w, t of the design sheet (1.0 = baseline, default = calibrated size_factor)")
    ap.add_argument("--depth-mm", type=float, default=MAGNET_DEPTH * 1e3, help="magnet centre below the table top")
    ap.add_argument("--x0-mm", type=float, default=MAGNET_X0 * 1e3,
                    help="added to magnet_x_mm of the track to get magnet x from the robot's start")
    ap.add_argument("--window", type=float, nargs=2, default=(24.0, 72.0), help="video time simulated [s]")
    ap.add_argument("--moving", type=float, nargs=2, default=(29.0, 70.0), help="window for mean outline size [s]")
    ap.add_argument("--roll", type=float, nargs=2, default=(44.0, 54.0), help="steady one-way rolling stretch [s]")
    args = ap.parse_args()
    depth, x0 = args.depth_mm * 1e-3, args.x0_mm * 1e-3
    T_START, T_END = args.window
    data = load(args.stem, x0)
    jobs = [(args.stem, p, pole0, sense, args.speedup, args.links, args.size_scale, depth, x0, T_START, T_END)
            for p, pole0, sense in product(PLACEMENTS, (0, 90, 180, 270), (1, -1))]
    with ProcessPoolExecutor() as pool:
        results = list(pool.map(run, jobs))
    results.sort(key=lambda r: r["rms_x_mm"])
    for r in results:
        print(f"{r['placement']:22s} pole0 {r['pole0_deg']:3d} sense {r['sense']:+d}: RMS x {r['rms_x_mm']:.2f} mm")
    best = results[0]

    tv, nodes, half_t = best["t"], best["nodes"], best["thickness_mm"] / 2
    x_sim = nodes[:, :, 0].mean(axis=1)
    h_sim = nodes[:, :, 1].max(axis=1) + half_t
    w_sim = np.ptp(nodes[:, :, 0], axis=1) + 2 * half_t
    x_trk, h_trk, w_trk = (np.interp(tv, data["t"], data[k]) for k in ("robot_x", "height", "width"))
    moving = (tv > args.moving[0]) & (tv < args.moving[1])
    metrics = {
        "rms_x_mm": best["rms_x_mm"],
        "max_abs_x_error_mm": float(np.abs(x_sim - x_trk).max()),
        "final_x_error_mm": float(x_sim[-1] - x_trk[-1]),
        "travel_range_sim_mm": [float(x_sim.min()), float(x_sim.max())],
        "travel_range_video_mm": [float(x_trk.min()), float(x_trk.max())],
        "mean_height_sim_mm": float(h_sim[moving].mean()), "mean_height_video_mm": float(h_trk[moving].mean()),
        "mean_width_sim_mm": float(w_sim[moving].mean()), "mean_width_video_mm": float(w_trk[moving].mean()),
        "parked_height_sim_mm": float(h_sim[0]), "parked_height_video_mm": float(h_trk[0]),
        "parked_width_sim_mm": float(w_sim[0]), "parked_width_video_mm": float(w_trk[0]),
    }
    turns = np.interp(tv, data["t"], data["angle"]) / 360.0
    roll = (tv > args.roll[0]) & (tv < args.roll[1])       # steady rolling stretch in one direction
    per_turn = lambda x: float(np.polyfit(turns[roll], x[roll], 1)[0])  # noqa: E731
    metrics["travel_per_magnet_turn_video_mm"] = abs(per_turn(x_trk))
    metrics["travel_per_magnet_turn_sim_mm"] = abs(per_turn(x_sim))
    metrics["travel_per_magnet_turn_magnet_mm"] = abs(per_turn(np.interp(tv, data["t"], data["magnet_x"]) * 1e3))
    out = {
        "is_simulation": True, "stem": args.stem, "speedup": args.speedup, "links": args.links,
        "assumed": {"magnet_depth_mm": depth * 1e3, "magnet_x0_mm": x0 * 1e3, "friction": MU},
        "window_s": [T_START, T_END], "roll_window_s": list(args.roll),
        "calibrated": {"placement": best["placement"], "pole_at_start_deg": best["pole0_deg"], "rotation_sense": best["sense"],
                       "size_scale": args.size_scale, "L_mm": L * args.size_scale * 1e3,
                       "w_mm": value("w") * args.size_scale * 1e3, "t_mm": value("t") * args.size_scale * 1e3},
        "candidates": [{k: r[k] for k in ("placement", "pole0_deg", "sense", "rms_x_mm")} for r in results],
        "metrics": metrics, "thickness_mm": best["thickness_mm"],
        "t": np.round(tv, 3).tolist(), "nodes_mm": np.round(nodes, 3).tolist(),
        "x_sim_mm": np.round(x_sim, 3).tolist(), "height_sim_mm": np.round(h_sim, 3).tolist(),
    }
    out["metrics"] = metrics = {k: (None if isinstance(v, float) and np.isnan(v) else v) for k, v in metrics.items()}
    with open(args.out, "w") as fh:
        json.dump(out, fh, separators=(",", ":"))
    print(json.dumps(metrics, indent=1))

    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    axes[0].plot(tv, x_trk, label="video (tracked)")
    axes[0].plot(tv, x_sim, "--", label="simulation")
    axes[0].plot(data["t"], (data["magnet_x"] - x0) * 1e3, ":", color="0.5", label="magnet (tracked, input)")
    axes[0].set_ylabel("robot x from start (mm)")
    axes[0].legend()
    axes[0].set_title(f"Simulation driven by the tracked magnet vs tracked robot ({args.stem}); RMS x error "
                      f"{metrics['rms_x_mm']:.2f} mm", fontsize=10)
    axes[1].plot(tv, x_sim - x_trk, color="k")
    axes[1].axhline(0, color="0.6", lw=0.8)
    axes[1].set_ylabel("simulation - video (mm)")
    axes[2].plot(tv, h_trk, label="video outline height")
    axes[2].plot(tv, h_sim, "--", label="simulation")
    axes[2].set_ylabel("height (mm)")
    axes[2].set_xlabel("video time (s)")
    axes[2].set_xlim(T_START, T_END)
    axes[2].legend()
    fig.tight_layout()
    fig.savefig(ROOT / f"docs/figures/{args.stem}_sim_vs_video.png", dpi=150)


if __name__ == "__main__":
    main()
