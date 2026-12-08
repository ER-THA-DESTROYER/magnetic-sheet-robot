"""Export Python reference cases for the JS port regression test.

Run from sim/:  python tools/export_reference.py
Writes web/data/reference_cases.json. Each case lists the sheet parameters,
the sequence of fields applied (continuation path) and the final node
positions from the Python reference model. web/tests/reference.test.mjs
replays the same sequence with web/sim.js and compares.
"""
import json

import numpy as np

from _common import ROOT, nominal_sheet
from model.field import PlanarDipole, UniformField, cube_moment
from model.params import value
from model.rod import diagnose, solve_statics

N = 40
sheet = nominal_sheet(N)
beta = value("beta_R")
moment = cube_moment(value("magnet_Br"), value("magnet_side"))
G, K = value("g"), value("ground_K")
WEIGHT = sheet.rho * sheet.A * sheet.L * G


def make(spec):
    if spec["type"] == "uniform":
        return UniformField(spec["Bx"], spec["By"])
    return PlanarDipole((spec["x"], spec["y"]), spec["moment"], spec["angle"])


def run(name, steps, q0, **kw):
    q = np.asarray(q0, dtype=float)
    for spec in steps:
        res = solve_statics(sheet, make(spec), q0=q, **kw)
        q = np.concatenate([[res.x0, res.y0], res.theta])
    assert res.converged and res.stable, name
    d = diagnose(sheet, res, make(steps[-1]), g=kw.get("g", G), ground_K=kw.get("ground_K"))
    js = {"fixBase": kw.get("fix_base", False), "g": kw.get("g", G),
          "groundK": kw.get("ground_K"), "holdCentroidX": kw.get("hold_centroid_x")}
    return {"name": name, "steps": steps, "q0": list(map(float, q0)), "options": js,
            "nodes_mm": (res.nodes * 1e3).tolist(),
            "F_mag_over_weight": (d["F_mag"] / WEIGHT).tolist()}


flat = np.concatenate([[-sheet.L / 2, sheet.t / 2], np.zeros(N)])
below = lambda d, a: {"type": "dipole", "x": 0.0, "y": -d, "moment": moment,  # noqa: E731
                      "angle": float(np.deg2rad(a))}
approach = [d * 1e-3 for d in np.arange(120.0, 49.9, -2.5)]
cases = [
    run("C shape, uniform 18.5 mT, free sheet, no gravity",
        [{"type": "uniform", "Bx": float(-B * np.cos(beta)), "By": float(-B * np.sin(beta))}
         for B in np.linspace(0, 18.5e-3, 11)[1:]],
        np.zeros(N + 2), fix_base=True, g=0.0),
    run("V shape, uniform 18.5 mT, free sheet, no gravity",
        [{"type": "uniform", "Bx": float(B * np.cos(beta)), "By": float(B * np.sin(beta))}
         for B in np.linspace(0, 18.5e-3, 11)[1:]],
        np.zeros(N + 2), fix_base=True, g=0.0),
    run("cube magnet 50 mm below, pole up, on the ground",
        [below(d, 90.0) for d in approach], flat, g=G, ground_K=K, hold_centroid_x=0.0),
    run("cube magnet 50 mm below, pole down, on the ground",
        [below(d, -90.0) for d in approach], flat, g=G, ground_K=K, hold_centroid_x=0.0),
]
out = {
    "sheet": {"L": sheet.L, "w": sheet.w, "t": sheet.t, "E": sheet.E, "rho": sheet.rho,
              "M": sheet.M, "N": N, "profile": {"type": "harmonic", "beta": beta, "turns": 1}},
    "cases": cases,
}
(ROOT / "web" / "data" / "reference_cases.json").write_text(json.dumps(out))
print("wrote", len(cases), "cases")

# parameter table for the website (single source: sim/model/params.py)
from model.params import PARAMS  # noqa: E402

(ROOT / "web" / "data" / "params.json").write_text(json.dumps(
    {k: {"value": float(p.value), "unit": p.unit, "source": p.source, "ref": p.ref, "note": p.note}
     for k, p in PARAMS.items()}, indent=1))

# ---------------------------------------------------------------------------
# Dynamics reference (sim/model/dynamics.py) for the JS port: a free fall and
# the obstacle-traversal jump (uniform 40 mT field reversed at t = 0).
# Written to web/data/reference_dynamics.json; web/tests/dynamics.test.mjs
# replays both with web/sim.js using the same N and time step.
# ---------------------------------------------------------------------------
from model.dynamics import Terrain, self_crossings, simulate, stable_step  # noqa: E402

SELF_K = 1.0e6   # self-contact stiffness, the default of simulate()


def sheet_spec(sh):
    return {"L": sh.L, "w": sh.w, "t": sh.t, "E": sh.E, "rho": sh.rho, "M": sh.M, "N": sh.N,
            "profile": {"type": "harmonic", "beta": beta, "turns": 1}}


def uniform(B, deg):
    return UniformField(B * np.cos(np.deg2rad(deg)), B * np.sin(np.deg2rad(deg)))


def run_dt(sh, q0, t_end, terrain):
    """The step simulate() will use, so the JS replay can use the same one."""
    return t_end / int(np.ceil(t_end / stable_step(sh, q0, terrain, self_K=SELF_K)))


ff = nominal_sheet(12)
ff_q0 = np.concatenate([[0.0, 5e-3], np.full(12, 0.3)])
ff_out = simulate(ff, lambda t: UniformField(0.0, 5e-3), ff_q0, t_end=0.01, dt=1e-5, terrain=None,
                  joint_damping=0.0)

JB, A0, A1 = 40e-3, -15.0, 165.0
WALL = (-9.5e-3, -8.5e-3, 10e-3)
T_REST, T_RAMP, T_FLY = 0.06, 0.02, 0.12
js = nominal_sheet(16)
j_q0 = np.concatenate([[-js.L / 2, js.t / 2], np.zeros(16)])
rest_dt = run_dt(js, j_q0, T_REST, Terrain())
rest = simulate(js, lambda t: uniform(JB * min(1.0, t / T_RAMP), A0), j_q0, T_REST, terrain=Terrain(),
                joint_damping=3e-4, record_dt=1e-3)
fly_dt = run_dt(js, rest.q[-1], T_FLY, Terrain())
fly = simulate(js, lambda t: uniform(JB, A1), rest.q[-1], T_FLY, terrain=Terrain(), record_dt=5e-4)
walled = simulate(js, lambda t: uniform(JB, A1), rest.q[-1], T_FLY, terrain=Terrain(walls=[WALL]),
                  record_dt=5e-4)
low = np.array([fly.nodes(i)[:, 1].min() for i in range(len(fly.t))]) - js.t / 2
# complete traversal: the field is a 50 ms pulse, so the sheet lands and comes to rest
T_OFF, T_END = 0.05, 0.35
OFF = UniformField(0.0, 0.0)
pulse = simulate(js, lambda t: uniform(JB, A1) if t < T_OFF else OFF, rest.q[-1], T_END,
                 terrain=Terrain(walls=[WALL]), dt=fly_dt, record_dt=5e-4)
p_low = np.array([pulse.nodes(i)[:, 1].min() for i in range(len(pulse.t))]) - js.t / 2
i3 = int(np.argmin(np.abs(fly.t - 3e-3)))
dyn = {
    "free_fall": {"sheet": sheet_spec(ff), "q0": ff_q0.tolist(), "dt": 1e-5, "t_end": 0.01,
                  "field": {"type": "uniform", "Bx": 0.0, "By": 5e-3}, "joint_damping": 0.0,
                  "nodes_mm": (ff_out.nodes(-1) * 1e3).tolist(),
                  "energy_J": float(ff_out.kinetic[-1] + ff_out.potential[-1])},
    "jump": {"sheet": sheet_spec(js), "q0": j_q0.tolist(), "B": JB, "angle_rest_deg": A0,
             "angle_flip_deg": A1, "t_ramp": T_RAMP, "t_rest": T_REST, "t_fly": T_FLY,
             "rest_joint_damping": 3e-4, "fly_joint_damping": 1e-4,
             "terrain": {"mu": 0.5, "K": 1e6, "zeta": 0.5, "v_slip": 1e-3},
             "rest_dt": rest_dt, "fly_dt": fly_dt, "stable_step": float(stable_step(js, j_q0, Terrain(), self_K=SELF_K)), "self_K": SELF_K,
             "rest_q": rest.q[-1].tolist(), "rest_nodes_mm": (rest.nodes(-1) * 1e3).tolist(),
             "t_early": float(fly.t[i3]), "early_nodes_mm": (fly.nodes(i3) * 1e3).tolist(),
             "clearance_mm": float(low.max() * 1e3),
             "apex_time": float(fly.t[int(np.argmax(low))]),
             "travel_mm": float((fly.centroid[-1, 0] - fly.centroid[0, 0]) * 1e3),
             "wall": list(WALL),
             "wall_untouched": bool(np.allclose(walled.q, fly.q, atol=0, rtol=0)),
             "walled_final_x_mm": float(walled.centroid[-1, 0] * 1e3),
             "pulse": {"t_off": T_OFF, "t_end": T_END, "dt": fly_dt,
                       "clearance_mm": float(p_low.max() * 1e3),
                       "final_nodes_mm": (pulse.nodes(-1) * 1e3).tolist(),
                       "final_kinetic_J": float(pulse.kinetic[-1]),
                       "self_crossings": int(sum(self_crossings(pulse.nodes(i)) for i in range(len(pulse.t)))),
                       "min_self_distance_mm": float(pulse.min_self_distance * 1e3),
                       "lowest_over_wall_mm": float(min(
                           (pulse.nodes(i)[:, 1].min() - js.t / 2) * 1e3 for i in range(len(pulse.t))
                           if pulse.nodes(i)[:, 0].max() > WALL[0] - js.t / 2
                           and pulse.nodes(i)[:, 0].min() < WALL[1] + js.t / 2))}},
}
(ROOT / "web" / "data" / "reference_dynamics.json").write_text(json.dumps(dyn))
print("dynamics reference: clearance %.2f mm (field left on), %.2f mm (50 ms pulse); wall untouched %s; "
      "pulse run ends at x %.2f to %.2f mm"
      % (dyn["jump"]["clearance_mm"], dyn["jump"]["pulse"]["clearance_mm"], dyn["jump"]["wall_untouched"],
         pulse.nodes(-1)[:, 0].min() * 1e3, pulse.nodes(-1)[:, 0].max() * 1e3))
