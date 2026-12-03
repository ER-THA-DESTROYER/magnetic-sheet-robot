// Regression test: the JS solver (web/sim.js) must reproduce the Python
// reference model on the cases exported by sim/tools/export_reference.py.
// Run from web/:  node --test
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";

import { diagnose, makeField, makeProfile, makeSheet, nodePositions, solveStatics } from "../sim.js";

const ref = JSON.parse(readFileSync(new URL("../data/reference_cases.json", import.meta.url)));
const sheet = makeSheet({ ...ref.sheet, phi: makeProfile(ref.sheet.profile) });
const TOL_MM = 0.002; // about 0.05% of the 3.7 mm body length

for (const c of ref.cases) {
  test(`matches Python: ${c.name}`, () => {
    let q = Float64Array.from(c.q0);
    let res;
    for (const spec of c.steps) {
      res = solveStatics(sheet, makeField(spec), q, c.options);
      q = res.q;
    }
    assert.ok(res.converged, "converged");
    assert.ok(res.stable, "stable");
    const nodes = nodePositions(sheet, res.q);
    let worst = 0;
    c.nodes_mm.forEach(([x, y], j) => {
      worst = Math.max(worst, Math.hypot(nodes[j][0] * 1e3 - x, nodes[j][1] * 1e3 - y));
    });
    assert.ok(worst < TOL_MM, `largest node difference ${worst.toExponential(2)} mm`);

    const d = diagnose(sheet, res.q, makeField(c.steps.at(-1)), { g: 9.81, groundK: c.options.groundK });
    const weight = sheet.rho * sheet.A * sheet.L * 9.81;
    c.F_mag_over_weight.forEach((f, k) => {
      assert.ok(Math.abs(d.Fmag[k] / weight - f) < 1e-3, `magnetic force component ${k}`);
    });
  });
}

test("a magnet 40 mm above lifts the sheet off the ground", () => {
  const moment = ref.cases[2].steps[0].moment;
  let q = Float64Array.from(ref.cases[2].q0);
  let lifted = false;
  for (let d = 120; d >= 40 && !lifted; d -= 2.5) {
    const field = makeField({ type: "dipole", x: 0, y: d * 1e-3, moment, angle: Math.PI / 2 });
    const res = solveStatics(sheet, field, q, { g: 9.81, groundK: 1e6, holdCentroidX: 0 });
    lifted = res.airborne;
    q = res.q;
  }
  assert.ok(lifted);
});
