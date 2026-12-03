// Simulator UI: reads the controls, runs the solver (sim.js), updates the 3D
// view (view.js) and the readouts. All shapes shown are simulation output.
import { cubeMoment, diagnose, makeField, makeProfile, makeSheet, nodePositions, solveStatics } from "./sim.js";
import { createView } from "./view.js";

const $ = (id) => document.getElementById(id);
const rad = (deg) => (deg * Math.PI) / 180;
const params = await (await fetch("data/params.json")).json();
const P = (name) => params[name].value;

// ------------------------------------------------------------ parameter table
const LABELS = {
  L: "Sheet length L", w: "Sheet width w", t: "Sheet thickness t", E: "Young's modulus E",
  rho: "Density ρ", M: "Magnetization magnitude M", beta_R: "Profile phase β_R",
  magnet_side: "Magnet cube side a", magnet_Br: "Magnet remanence B_r",
  g: "Gravity g", ground_K: "Ground penalty stiffness K",
};
const tbody = document.querySelector("#param-table tbody");
for (const [name, p] of Object.entries(params)) {
  const tr = document.createElement("tr");
  const cells = [LABELS[name] ?? name, Number(p.value.toPrecision(4)).toString(), p.unit, p.source,
    [p.ref, p.note].filter(Boolean).join("; ")];
  cells.forEach((text, i) => {
    const td = document.createElement("td");
    td.textContent = text;
    if (i === 1) td.className = "num";
    tr.appendChild(td);
  });
  tbody.appendChild(tr);
}
$("t-readout").textContent = (P("t") * 1e3).toFixed(3);
$("h-readout").textContent = (P("t") * 1e4).toFixed(2);

// -------------------------------------------------------------------- state
const DEFAULTS = {
  source: "magnet", side: "below", dist: 50, offset: 0, pole: 90, bmag: 18.5, bdir: -135,
  profile: "harmonic", beta: 45, turns: 1, uangle: 0, sega: 90, segb: -90, split: 0.5,
  E: P("E") / 1e3, M: P("M") / 1e3, N: 40,
};
const PRESETS = {
  default: {},
  cshape: { source: "uniform", bmag: 18.5, bdir: -135 },
  vshape: { source: "uniform", bmag: 18.5, bdir: 45 },
};
const ACTUATION = ["dist", "offset", "pole", "bmag", "bdir"];
const MAX_STEP = { dist: 2.5, offset: 2.5, pole: 5, bmag: 1, bdir: 5 };
const OPTIONS = { g: P("g"), groundK: P("ground_K"), holdCentroidX: 0 };
const MOMENT = cubeMoment(P("magnet_Br"), P("magnet_side"));

const state = { ...DEFAULTS };
let applied = {};        // actuation values the current shape corresponds to
let sheet = null;
let q = null;            // last resting configuration
let last = null;         // last solver result
let playing = null;
const view = createView($("view3d"));

function buildSheet() {
  const spec = {
    harmonic: { type: "harmonic", beta: rad(state.beta), turns: state.turns },
    uniform: { type: "uniform", angle: rad(state.uangle) },
    "two-segment": { type: "two-segment", a: rad(state.sega), b: rad(state.segb), split: state.split },
  }[state.profile];
  sheet = makeSheet({
    L: P("L"), w: P("w"), t: P("t"), rho: P("rho"), E: state.E * 1e3, M: state.M * 1e3,
    N: state.N, phi: makeProfile(spec),
  });
}

function fieldSpec(a) {
  if (state.source === "uniform") {
    const B = a.bmag * 1e-3;
    return { type: "uniform", Bx: B * Math.cos(rad(a.bdir)), By: B * Math.sin(rad(a.bdir)) };
  }
  const sign = state.side === "below" ? -1 : 1;
  return { type: "dipole", x: a.offset * 1e-3, y: sign * a.dist * 1e-3, moment: MOMENT, angle: rad(a.pole) };
}

// one quasi-static step to actuation a; returns false if the sheet lifted off
function solveAt(a) {
  const res = solveStatics(sheet, makeField(fieldSpec(a)), q, OPTIONS);
  last = { ...res, actuation: { ...a } };
  if (res.airborne || !Number.isFinite(res.energy)) return false;
  q = res.q;
  applied = { ...a };
  return true;
}

// move from the applied actuation to the target in small steps (continuation)
function moveTo(target) {
  const steps = Math.max(1, ...ACTUATION.map((k) => Math.ceil(Math.abs(target[k] - applied[k]) / MAX_STEP[k])));
  const start = { ...applied };
  for (let i = 1; i <= steps; i++) {
    const a = {};
    for (const k of ACTUATION) a[k] = start[k] + ((target[k] - start[k]) * i) / steps;
    if (!solveAt(a)) break;
  }
  render();
}

// flat sheet, then bring the field on from far away / zero
function reset() {
  buildSheet();
  q = new Float64Array(sheet.N + 2);
  q[0] = -sheet.L / 2;
  q[1] = sheet.t / 2;
  const target = Object.fromEntries(ACTUATION.map((k) => [k, state[k]]));
  applied = { ...target, dist: Math.max(120, state.dist), bmag: 0 };
  solveAt(applied);
  moveTo(target);
}

// ------------------------------------------------------------------- output
function render() {
  const nodes = nodePositions(sheet, q);
  const mm = nodes.map(([x, y]) => [x * 1e3, y * 1e3]);
  const spec = fieldSpec(applied);
  const field = makeField(spec);
  const d = diagnose(sheet, q, field, OPTIONS);
  const [Bx, By] = field(0, sheet.t / 2);
  const lifted = last.airborne || !Number.isFinite(last.energy);

  view.update({
    nodes: mm, width: sheet.w * 1e3, thickness: sheet.t * 1e3,
    mAngles: Array.from(sheet.phiMid, (phi, i) => phi + q[2 + i]),
    showM: $("show-m").checked,
    magnet: state.source === "magnet"
      ? { x: spec.x * 1e3, y: spec.y * 1e3, angle: spec.angle, side: P("magnet_side") * 1e3 } : null,
    uniform: state.source === "uniform" && applied.bmag > 0 ? { angle: rad(applied.bdir) } : null,
  });

  $("sim-status").textContent = lifted
    ? "Lift-off: no resting state at this setting (the pull exceeds the weight). Showing the last resting shape; move the magnet away."
    : "";
  const peak = Math.max(...mm.map((p) => p[1])) - (sheet.t * 1e3) / 2;
  const span = Math.hypot(mm.at(-1)[0] - mm[0][0], mm.at(-1)[1] - mm[0][1]);
  const pull = -d.Fmag[1] / d.weight;
  const rows = [
    ["Field at the sheet", `${(Math.hypot(Bx, By) * 1e3).toFixed(1)} mT at ${((Math.atan2(By, Bx) * 180) / Math.PI).toFixed(0)}°`],
    ["Peak height", `${peak.toFixed(2)} mm`],
    ["End-to-end distance", `${span.toFixed(2)} mm (flat: ${(sheet.L * 1e3).toFixed(2)})`],
    ["Magnetic pull toward ground", `${pull.toFixed(2)} × weight`],
    ["Friction needed to stay put", Number.isFinite(d.muRequired) ? `μ ≥ ${d.muRequired.toFixed(3)}` : "no contact"],
    ["State", lifted ? "lifted off" : last.stable ? "resting, stable" : "resting, unstable", lifted || !last.stable],
  ];
  $("readout").replaceChildren(...rows.flatMap(([k, v, bad]) => {
    const dt = document.createElement("dt");
    dt.textContent = k;
    const dd = document.createElement("dd");
    dd.textContent = v;
    if (bad) dd.className = "bad";
    return [dt, dd];
  }));
}

// ----------------------------------------------------------------- controls
function syncControls() {
  for (const [key, value] of Object.entries(state)) {
    const el = $(key);
    if (!el) continue;
    el.value = value;
    const out = document.querySelector(`output[for="${key}"]`);
    if (out) out.textContent = `${Number(value).toFixed(el.step < 1 ? (el.step < 0.1 ? 2 : 1) : 0)} ${el.dataset.unit}`.trim();
  }
  document.querySelectorAll("[data-show]").forEach((el) => { el.hidden = el.dataset.show !== state.source; });
  document.querySelectorAll("[data-show-profile]").forEach((el) => { el.hidden = el.dataset.showProfile !== state.profile; });
}

function stopPlaying() {
  playing = null;
  document.querySelectorAll("#play-distance, #play-rotate").forEach((b) => b.classList.remove("active"));
}

$("sim-controls").addEventListener("input", (event) => {
  const key = event.target.id;
  if (!(key in state)) {
    if (key === "show-m") render();
    return;
  }
  stopPlaying();
  state[key] = event.target.type === "range" ? Number(event.target.value) : event.target.value;
  syncControls();
  if (ACTUATION.includes(key)) moveTo(Object.fromEntries(ACTUATION.map((k) => [k, state[k]])));
  else reset();   // source, side, profile or sheet change: start again from flat
});

document.querySelectorAll("[data-preset]").forEach((button) => {
  button.addEventListener("click", () => {
    stopPlaying();
    Object.assign(state, DEFAULTS, PRESETS[button.dataset.preset]);
    syncControls();
    reset();
    view.viewRobot();
  });
});
$("reset").addEventListener("click", () => { stopPlaying(); reset(); });
$("view-robot").addEventListener("click", view.viewRobot);
$("view-setup").addEventListener("click", view.viewSetup);

function togglePlay(kind, button) {
  const start = playing !== kind;
  stopPlaying();
  if (!start) return;
  playing = kind;
  button.classList.add("active");
  let direction = -1;
  const tick = () => {
    if (playing !== kind) return;
    if (kind === "distance") {
      state.source = "magnet";
      state.dist += direction * 0.5;
      if (state.dist <= 40 || state.dist >= 120) direction *= -1;
    } else if (state.source === "magnet") {
      state.pole = ((state.pole + 180 + 2) % 360) - 180;
    } else {
      state.bdir = ((state.bdir + 180 + 2) % 360) - 180;
    }
    syncControls();
    const target = Object.fromEntries(ACTUATION.map((k) => [k, state[k]]));
    // stepping across the +/-180 degree seam is a 2 degree move, not 358
    for (const k of ["pole", "bdir"]) if (Math.abs(target[k] - applied[k]) > 180) applied[k] += target[k] > applied[k] ? 360 : -360;
    moveTo(target);
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
}
$("play-distance").addEventListener("click", (e) => togglePlay("distance", e.currentTarget));
$("play-rotate").addEventListener("click", (e) => togglePlay("rotate", e.currentTarget));

syncControls();
reset();
