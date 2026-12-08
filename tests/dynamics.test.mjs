// Regression test: the JS dynamics (web/sim.js) must reproduce the Python
// reference model (sim/model/dynamics.py) on the cases exported by
// sim/tools/export_reference.py into data/reference_dynamics.json.
// Run from web/:  node --test
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";

import { makeField, makeProfile, makeSheet, makeTerrain, nodePositions, selfCrossings, simulate, slideWithSpin, stableStep, turnToward } from "../sim.js";
import { cubeMoment } from "../sim.js";

const ref = JSON.parse(readFileSync(new URL("../data/reference_dynamics.json", import.meta.url)));
const rad = (deg) => (deg * Math.PI) / 180;
const uniform = (B, deg) => makeField({ type: "uniform", Bx: B * Math.cos(rad(deg)), By: B * Math.sin(rad(deg)) });
const worstNode = (sheet, q, nodesMm) => {
  const nodes = nodePositions(sheet, q);
  return Math.max(...nodesMm.map(([x, y], j) => Math.hypot(nodes[j][0] * 1e3 - x, nodes[j][1] * 1e3 - y)));
};

test("free flight in a uniform field matches Python", () => {
  const c = ref.free_fall;
  const sheet = makeSheet({ ...c.sheet, phi: makeProfile(c.sheet.profile) });
  const field = makeField(c.field);
  const out = simulate(sheet, () => field, c.q0, c.t_end, { dt: c.dt, terrain: null, jointDamping: c.joint_damping });
  const worst = worstNode(sheet, out.q.at(-1), c.nodes_mm);
  assert.ok(worst < 1e-6, `largest node difference ${worst.toExponential(2)} mm`);
  const energy = out.kinetic.at(-1) + out.potential.at(-1);
  assert.ok(Math.abs(energy - c.energy_J) < 1e-9 * Math.abs(c.energy_J), "total energy");
});

const j = ref.jump;
const jumpSheet = makeSheet({ ...j.sheet, phi: makeProfile(j.sheet.profile) });
const terrain = (walls = []) => makeTerrain({ mu: j.terrain.mu, K: j.terrain.K, zeta: j.terrain.zeta, vSlip: j.terrain.v_slip, walls });
const flipped = uniform(j.B, j.angle_flip_deg);
const fly = (q0, walls) => simulate(jumpSheet, () => flipped, q0, j.t_fly,
  { dt: j.fly_dt, terrain: terrain(walls), jointDamping: j.fly_joint_damping, recordDt: 5e-4 });
const clearanceMm = (out) => Math.max(...out.q.map((q) =>
  Math.min(...nodePositions(jumpSheet, q).map((p) => p[1])) - jumpSheet.t / 2)) * 1e3;

test("stable time step matches Python", () => {
  const dt = stableStep(jumpSheet, j.q0, terrain(), 0.4, j.self_K);
  assert.ok(Math.abs(dt / j.stable_step - 1) < 0.02, `dt ${dt} vs ${j.stable_step}`);
});

test("settling under the ramped field reaches the Python rest shape", () => {
  const out = simulate(jumpSheet, (t) => uniform(j.B * Math.min(1, t / j.t_ramp), j.angle_rest_deg), j.q0, j.t_rest,
    { dt: j.rest_dt, terrain: terrain(), jointDamping: j.rest_joint_damping, recordDt: 1e-3 });
  const worst = worstNode(jumpSheet, out.q.at(-1), j.rest_nodes_mm);
  assert.ok(worst < 1e-3, `largest node difference ${worst.toExponential(2)} mm`);
});

test("first 3 ms of the jump match Python", () => {
  const out = simulate(jumpSheet, () => flipped, j.rest_q, j.t_early,
    { dt: j.fly_dt, terrain: terrain(), jointDamping: j.fly_joint_damping });
  assert.ok(Math.abs(out.t.at(-1) - j.t_early) < 1e-9, "same instant");
  const worst = worstNode(jumpSheet, out.q.at(-1), j.early_nodes_mm);
  assert.ok(worst < 1e-3, `largest node difference ${worst.toExponential(2)} mm`);
});

test("jump apex clearance and travel match Python", () => {
  const out = fly(j.rest_q, []);
  const clearance = clearanceMm(out);
  assert.ok(Math.abs(clearance / j.clearance_mm - 1) < 0.03, `clearance ${clearance.toFixed(2)} vs ${j.clearance_mm.toFixed(2)} mm`);
  const travel = (out.centroid.at(-1)[0] - out.centroid[0][0]) * 1e3;
  assert.ok(Math.abs(travel - j.travel_mm) < 1.0, `travel ${travel.toFixed(2)} vs ${j.travel_mm.toFixed(2)} mm`);
});

test("complete traversal: 50 ms field pulse, over the 10 mm wall, at rest beyond it", () => {
  const [x0, x1, h] = j.wall;
  const p = j.pulse;
  assert.ok(h >= 10 * jumpSheet.t, "wall at least 10 body thicknesses high");
  const off = uniform(0, 0);
  const out = simulate(jumpSheet, (t) => (t < p.t_off ? flipped : off), j.rest_q, p.t_end,
    { dt: p.dt, terrain: terrain([j.wall]), jointDamping: j.fly_joint_damping, recordDt: 5e-4 });
  assert.equal(out.maxPenetrationWall, 0, "never touches the wall");
  const crossings = out.q.reduce((sum, q) => sum + selfCrossings(nodePositions(jumpSheet, q)), 0);
  assert.equal(crossings, 0, "the sheet never passes through itself");
  assert.ok(Math.abs(out.minSelfDistance * 1e3 - p.min_self_distance_mm) < 0.01, "closest self approach");
  assert.ok(out.minSelfDistance > 0.7 * jumpSheet.t, "centrelines stay about a thickness apart");
  assert.ok(Math.abs(clearanceMm(out) / p.clearance_mm - 1) < 0.03, "apex clearance");
  const start = nodePositions(jumpSheet, out.q[0]);
  const end = nodePositions(jumpSheet, out.q.at(-1));
  assert.ok(Math.min(...start.map((pt) => pt[0])) > x1, "starts on the +x side");
  assert.ok(Math.max(...end.map((pt) => pt[0])) < x0, "ends on the -x side");
  assert.ok(Math.max(...end.map((pt) => pt[1])) < jumpSheet.t, "lying on the ground");
  assert.ok(out.kinetic.at(-1) < 1e-15, "at rest");
  const worst = worstNode(jumpSheet, out.q.at(-1), p.final_nodes_mm);
  assert.ok(worst < 0.05, `resting place differs from Python by ${worst.toExponential(2)} mm`);
});

test("a sliding sheet is stopped by a wall", () => {
  const stiff = makeSheet({ ...j.sheet, E: j.sheet.E * 100, N: 12, phi: makeProfile(j.sheet.profile) });
  const q0 = new Float64Array(14);
  q0[0] = -stiff.L / 2;
  q0[1] = stiff.t / 2;
  const v0 = new Float64Array(14);
  v0[0] = 0.05;
  const none = makeField({ type: "uniform", Bx: 0, By: 0 });
  const out = simulate(stiff, () => none, q0, 0.05, { v0, terrain: makeTerrain({ mu: 0, walls: [[3e-3, 4e-3, 2e-3]] }) });
  const end = nodePositions(stiff, out.q.at(-1));
  assert.ok(Math.max(...end.map((p) => p[0])) < 3e-3);
  assert.ok(out.maxPenetration < 0.2 * stiff.t);
});

test("selfCrossings counts links that cross", () => {
  const straight = [[0, 0], [1, 0], [2, 0], [3, 0]];
  const loop = [[0, 0], [2, 0], [2, 1], [1, 1], [1, -1], [0, -1]];
  assert.equal(selfCrossings(straight), 0);
  assert.equal(selfCrossings(loop), 1);
});

test("without self-contact the same jump passes through itself", () => {
  const out = simulate(jumpSheet, () => flipped, j.rest_q, 0.05,
    { dt: j.fly_dt, terrain: terrain(), jointDamping: j.fly_joint_damping, recordDt: 2e-4, selfK: null });
  const crossings = out.q.reduce((sum, q) => sum + selfCrossings(nodePositions(jumpSheet, q)), 0);
  assert.ok(crossings > 0);
});

// The simulator's obstacle example: flat sheet at rest, 40 mT at 15 degrees switched on for 50 ms.
// Python (sim/notebooks/study_jump.py, 16 links): peak clearance 23.0 mm, rests at x = 15.9 mm.
test("jump from the flat resting sheet clears the 10 mm wall as in the Python study", () => {
  const wall = [8.5e-3, 9.5e-3, 10e-3];
  const q0 = new Float64Array(jumpSheet.N + 2);
  q0[0] = -jumpSheet.L / 2;
  q0[1] = jumpSheet.t / 2;
  const on = uniform(40e-3, 15), off = uniform(0, 0);
  const out = simulate(jumpSheet, (t) => (t < 0.05 ? on : off), q0, 0.3,
    { terrain: terrain([wall]), jointDamping: 1e-4, recordDt: 5e-4 });
  let peak = 0;
  for (const q of out.q) peak = Math.max(peak, Math.min(...nodePositions(jumpSheet, q).map((p) => p[1])) - jumpSheet.t / 2);
  const end = nodePositions(jumpSheet, out.q.at(-1)).map((p) => p[0]);
  assert.ok(Math.abs(peak * 1e3 - 23.0) < 0.5, `peak clearance ${(peak * 1e3).toFixed(2)} mm`);
  assert.ok(Math.min(...end) > wall[1], "rests beyond the wall");
  assert.ok(Math.abs((end.reduce((a, b) => a + b, 0) / end.length) * 1e3 - 15.9) < 1.0, "rests where Python does");
});

test("turnToward moves an angle toward its target by at most the given step", () => {
  assert.equal(turnToward(10, 100, 30), 40);
  assert.equal(turnToward(10, -100, 30), -20);
  assert.equal(turnToward(90, 100, 30), 100);
  assert.equal(turnToward(100, 100, 30), 100);
});

test("slideWithSpin moves the stage a fixed distance per magnet turn, in the direction of the turn", () => {
  assert.equal(slideWithSpin(5.6, 90, 90, 5.4), 5.6);
  assert.ok(Math.abs(slideWithSpin(5.6, 90, 90 + 720, 5.4) - (5.6 + 10.8)) < 1e-12);
  assert.ok(Math.abs(slideWithSpin(5.6, 90, 90 - 180, 5.4) - (5.6 - 2.7)) < 1e-12);
});

test("rolling as on the rig: under the cube magnet that spins and slides, the robot keeps up with it", () => {
  // the simulator's rig example: magnet 29.3 mm below, 5.6 mm ahead, pole up, 5.4 mm of slide per turn,
  // refined model (size factor 1.25), 16 links
  const params = JSON.parse(readFileSync(new URL("../data/params.json", import.meta.url)));
  const P = (name) => params[name].value;
  const s = P("size_factor");
  const sheet = makeSheet({ L: P("L") * s, w: P("w") * s, t: P("t") * s, rho: P("rho"), E: P("E"), M: P("M"), N: 16,
    phi: makeProfile({ type: "harmonic", beta: P("beta_R"), turns: 1 }) });
  const terrain = makeTerrain({ K: P("ground_K") });
  const moment = cubeMoment(P("magnet_Br"), P("magnet_side"));
  const turns = 3, revs = 6.5;
  const magnet = (n, k = 1) => makeField({ type: "dipole", x: slideWithSpin(5.6, 90, 90 + 360 * n, 5.4) * 1e-3, y: -29.3e-3,
    moment: moment * k, angle: rad(90 + 360 * n) });
  const flat = new Float64Array(sheet.N + 2);
  flat[0] = -sheet.L / 2;
  flat[1] = sheet.t / 2;
  const options = { terrain, g: P("g"), jointDamping: 3e-4, selfK: 1e6, recordDt: 1e-2 };
  const rest = simulate(sheet, (t) => magnet(0, Math.min(1, t / 0.03)), flat, 0.08, options);
  const out = simulate(sheet, (t) => magnet(Math.min(t * revs, turns)), rest.q.at(-1), turns / revs + 0.05, options);
  const meanX = (q) => nodePositions(sheet, q).reduce((sum, p) => sum + p[0], 0) / (sheet.N + 1);
  const perTurn = ((meanX(out.q.at(-1)) - meanX(rest.q.at(-1))) * 1e3) / turns;
  assert.ok(perTurn > 4.5 && perTurn < 6.5, `robot travel ${perTurn.toFixed(2)} mm per magnet turn (magnet 5.4)`);
});
