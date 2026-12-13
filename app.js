// Simulator UI: reads the controls, runs the solver (sim.js), updates the 3D
// view (view.js) and the readouts. All shapes shown are simulation output.
import {
  cubeMoment, diagnose, makeDynamics, makeField, makeProfile, makeSheet, makeTerrain, nodePositions, simulate,
  solveStatics, stableStep, turnToward, slideWithSpin,
} from "./sim.js";
import { createView } from "./view.js";
import { BAUD, fakeStreamText, makeLineSplitter, makeMagnetTracker, parseLine } from "./serial.js";

const $ = (id) => document.getElementById(id);
const rad = (deg) => (deg * Math.PI) / 180;
const params = await (await fetch("data/params.json")).json();
const P = (name) => params[name].value;

// ------------------------------------------------------------ parameter table
const LABELS = {
  L: "Sheet length L", w: "Sheet width w", t: "Sheet thickness t", E: "Young's modulus E",
  rho: "Density ρ", M: "Magnetization magnitude M", beta_R: "Profile phase β_R",
  magnet_side: "Magnet cube side a", magnet_Br: "Magnet remanence B_r",
  size_factor: "Effective size factor (model refinement)", g: "Gravity g", ground_K: "Ground penalty stiffness K",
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

// obstacle-traversal example: must stay in step with sim/tools/export_reference.py
// (web/data/reference_dynamics.json, checked by tests/dynamics.test.mjs)
const WALL = [8.5e-3, 9.5e-3, 10e-3];     // x left, x right, height [m]
// Obstacle traversal: the flat sheet at rest (no field), then a uniform field switched on at `dir`
// for tOff seconds. Same case as sim/notebooks/study_jump.py.
const TRAVERSAL = { bmag: 40, dir: 15, tOff: 0.05, tFly: 0.12, N: 16 };
let slowMotion = 40;                      // playback is this many times slower than real time
// The launch (snap and strike on the ground) is over in a few milliseconds, so it is shown first:
// a short hold on the resting shape, then the first LAUNCH.until seconds in close-up, much slower.
const LAUNCH = { hold: 1200, until: 6e-3, slow: 800, halfWidth: 3.5, height: 4 };
// Rolling example, set up from the hardware recording of 3 December 2026: magnet centre this far
// below the sheet's ground, starting this far to the +x side of the sheet, pole at 270 deg, turning
// counter-clockwise while it travels perTurn mm per turn. The stage's 39 rpm is replayed `revs`
// turns per second of simulated time (about 10 times faster; the sheet responds within milliseconds).
// A second rolling example uses a rotating uniform field instead (rolling as in Hu et al.): there the
// sheet turns evenly, while under the nearby stage magnet (30 to 60 mT, pulsing twice per turn, pulling
// the sheet down) it sticks and then snaps round.
// The rig (magnet stage): stand settings for the magnet centre below the table top [mm], where the
// magnet starts relative to the robot, and how far the stage slides per magnet turn (5.2 to 5.7 mm
// in the 8 December 2026 clips, 4.6 mm on 3 December). A counter-clockwise turn goes with +x travel.
const RIG = { depths: [21.3, 29.3, 45.3, 61.3], depth: 29.3, offset: 5.6, pole: 90, perTurn: 5.4 };
const ROLLS = {
  rig: { kind: "magnet", dist: RIG.depth, offset: RIG.offset, pole: RIG.pole, sense: 1, perTurn: RIG.perTurn,
    revs: 6.5, turns: 4, slow: 25, scale: P("size_factor"), N: 16, damping: 3e-4, tRamp: 0.03, tRest: 0.08 },
  field: { kind: "uniform", bmag: 18.5, pole: 270, sense: -1, revs: 6.5, turns: 4, slow: 25, scale: 1, N: 16,
    damping: 3e-4, tRamp: 0.03, tRest: 0.08 },
};
let ROLL = ROLLS.rig;
// Turning the square magnet by hand runs the dynamic model: the field direction follows the control at
// up to `revs` turns per second of simulated time, shown `slow` times slower, so the sheet rolls and travels.
const LIVE = { revs: 6.5, slow: 25, damping: 3e-4 };
// Live motor stream (Arduino over USB, or the built-in test stream): the cube magnet below the plate
// follows the logged stage position and rotation. The sheet responds within milliseconds, so the
// model runs `compress` times less simulated time than real time and still keeps up (the offline
// video comparison uses 20). depth and offset are the values estimated from the 12/3 video.
const HW = { compress: 10, depth: 29.3, offset: 5.6, pole: 90, N: 16, scale: P("size_factor") };
const SELF_K = 1e6;                       // self-contact stiffness, as in the Python model
$("h-readout").textContent = (WALL[2] * 1e3).toFixed(0);

// -------------------------------------------------------------------- state
const DEFAULTS = {
  source: "magnet", side: "below", dist: RIG.depth, offset: RIG.offset, pole: RIG.pole, bmag: 18.5, bdir: -135,
  profile: "harmonic", beta: 45, turns: 1, uangle: 0, sega: 90, segb: -90, split: 0.5,
  E: P("E") / 1e3, M: P("M") / 1e3, N: 40, scale: P("size_factor"),
};
const PRESETS = {
  default: { source: "magnet" },
  cshape: { source: "uniform", bmag: 18.5, bdir: -135, scale: 1 },     // Hu et al.: design size, uniform field
  vshape: { source: "uniform", bmag: 18.5, bdir: 45, scale: 1 },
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
let jump = null;         // running dynamic playback, or null in the slow (quasi-static) mode
let traversal = false;   // obstacle wall present
let note = "";           // status line left by the last jump
const view = createView($("view3d"));

function buildSheet() {
  const spec = {
    harmonic: { type: "harmonic", beta: rad(state.beta), turns: state.turns },
    uniform: { type: "uniform", angle: rad(state.uangle) },
    "two-segment": { type: "two-segment", a: rad(state.sega), b: rad(state.segb), split: state.split },
  }[state.profile];
  sheet = makeSheet({
    L: P("L") * state.scale, w: P("w") * state.scale, t: P("t") * state.scale, rho: P("rho"),
    E: state.E * 1e3, M: state.M * 1e3, N: state.N, phi: makeProfile(spec),
  });
  // body thickness and obstacle ratio shown next to the simulator follow the size scale
  $("t-readout").textContent = (sheet.t * 1e3).toFixed(3);
  $("ht-readout").textContent = (WALL[2] / sheet.t).toFixed(0);
  $("l-readout").textContent = `${(sheet.L * 1e3).toFixed(2)} × ${(sheet.w * 1e3).toFixed(2)}`;
  showModel();
}

// Which model is running: the article model (sheet at the size published by Hu et al.) or the
// refined model (effective size factor fitted to our recordings). Shown on the 3D view and on the switch.
const REFINED = P("size_factor");
function showModel() {
  const tag = $("model-tag");
  if (!tag) return;
  const article = state.scale === 1, refined = Math.abs(state.scale - REFINED) < 1e-9;
  tag.textContent = article ? "ARTICLE MODEL: Hu et al. 2018 sheet, 3.7 mm"
    : refined ? `REFINED MODEL: size factor ${REFINED}, matched to our videos`
      : `CUSTOM SIZE: factor ${state.scale}`;
  tag.classList.toggle("article", article);
  $("model-article")?.classList.toggle("on", article);
  $("model-refined")?.classList.toggle("on", refined);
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

const targetOf = () => Object.fromEntries(ACTUATION.map((k) => [k, state[k]]));
const wrap180 = (deg) => ((((deg + 180) % 360) + 360) % 360) - 180;
const meanX = (qq) => nodePositions(sheet, qq).reduce((sum, p) => sum + p[0], 0) / (sheet.N + 1);
const flatStart = () => {
  const flat = new Float64Array(sheet.N + 2);
  flat[0] = -sheet.L / 2;
  flat[1] = sheet.t / 2;
  return flat;
};

// go to the actuation in `state`, turning the short way round
function goToState() {
  const target = targetOf();
  // stepping across the +/-180 degree seam is a small move, not a full turn
  for (const k of ["pole", "bdir"]) {
    while (target[k] - applied[k] > 180) applied[k] += 360;
    while (target[k] - applied[k] < -180) applied[k] -= 360;
  }
  moveTo(target);
}

// flat sheet, then bring the field on from far away / zero
function reset() {
  jump = null;
  note = "";
  OPTIONS.holdCentroidX = 0;
  buildSheet();
  q = flatStart();
  const target = targetOf();
  applied = { ...target, dist: Math.max(120, state.dist), bmag: 0 };
  solveAt(applied);
  moveTo(target);
}

// ------------------------------------------------------------------- output
// square magnet symbol on the 3D view: pole direction of the cube magnet, or the direction of the
// uniform field (drawn as the magnet that would give that field direction at the sheet)
function showOrientation(deg, on = true) {
  $("view-magnet-g").setAttribute("transform", `rotate(${-deg})`);
  $("view-magnet").classList.toggle("off", !on);
  const what = state.source === "magnet" ? "magnet pole" : `field ${state.bmag.toFixed(1)} mT`;
  $("view-magnet-text").textContent = on ? `${what} at ${wrap180(deg).toFixed(0)}°` : "field off";
}

function render() {
  showOrientation(applied[dialKey()] ?? state[dialKey()], state.source === "magnet" || applied.bmag > 0);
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
    wall: traversal ? WALL.map((v) => v * 1e3) : null,
  });

  $("sim-status").textContent = lifted
    ? "Lift-off: no resting state at this setting (the pull exceeds the weight). Showing the last resting shape; move the magnet away."
    : note;
  $("sim-status").classList.toggle("info", !lifted);
  const peak = Math.max(...mm.map((p) => p[1])) - (sheet.t * 1e3) / 2;
  const span = Math.hypot(mm.at(-1)[0] - mm[0][0], mm.at(-1)[1] - mm[0][1]);
  const pull = -d.Fmag[1] / d.weight;
  const rows = [
    ["Field at the sheet", `${(Math.hypot(Bx, By) * 1e3).toFixed(1)} mT at ${((Math.atan2(By, Bx) * 180) / Math.PI).toFixed(0)}°`],
    ["Peak height", `${Math.max(peak, 0).toFixed(2)} mm`],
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
const dialKey = () => (state.source === "magnet" ? "pole" : "bdir");

function syncControls() {
  const direction = state[dialKey()];
  $("dial-magnet").setAttribute("transform", `rotate(${-direction})`);
  $("dial").setAttribute("aria-valuenow", direction);
  $("dial-label").textContent = state.source === "magnet" ? "Pole direction" : "Field direction";
  $("dial-out").textContent = `${direction.toFixed(0)} deg`;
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
  cancelJump();
  note = "";
  state[key] = event.target.type === "range" ? Number(event.target.value) : event.target.value;
  syncControls();
  if (ACTUATION.includes(key)) {
    goToState();
  } else {        // source, side, profile or sheet change: start again from flat, without the wall
    traversal = false;
    reset();
  }
});

// square magnet control: drag to turn, or arrow keys
function setDirection(deg) {
  if (jump?.hw) return;                    // the motor stream is driving the magnet
  stopPlaying();
  if (jump && jump.mode !== "live") cancelJump();
  note = "";
  liveTurn(wrap180(Math.round(deg)));
}
{
  const dial = $("dial");
  let dragging = false;
  const pointerAngle = (e) => {
    const r = dial.getBoundingClientRect();
    return (Math.atan2(r.top + r.height / 2 - e.clientY, e.clientX - (r.left + r.width / 2)) * 180) / Math.PI;
  };
  dial.addEventListener("pointerdown", (e) => {
    dragging = true;
    dial.setPointerCapture(e.pointerId);
    setDirection(pointerAngle(e));
  });
  dial.addEventListener("pointermove", (e) => { if (dragging) setDirection(pointerAngle(e)); });
  for (const type of ["pointerup", "pointercancel"]) dial.addEventListener(type, () => { dragging = false; });
  dial.addEventListener("keydown", (e) => {
    const turn = { ArrowLeft: 1, ArrowUp: 1, ArrowRight: -1, ArrowDown: -1 }[e.key];
    if (!turn && e.key !== "Home") return;
    e.preventDefault();
    setDirection(e.key === "Home" ? 0 : state[dialKey()] + turn * (e.shiftKey ? 15 : 1));
  });
}

document.querySelectorAll("[data-preset]").forEach((button) => {
  button.addEventListener("click", () => {
    stopPlaying();
    traversal = false;
    Object.assign(state, DEFAULTS, PRESETS[button.dataset.preset]);
    syncControls();
    reset();
    view.viewRobot();
  });
});
$("reset").addEventListener("click", () => { stopPlaying(); traversal = false; reset(); view.viewRobot(); });
$("preset-jump").addEventListener("click", () => startJump({ preset: true }));
$("preset-roll").addEventListener("click", () => startRoll({ kind: "rig" }));
$("preset-roll-field").addEventListener("click", () => startRoll({ kind: "field" }));
// stand settings of the rig: magnet centre below the table top
document.querySelectorAll("[data-stand]").forEach((button) => {
  button.addEventListener("click", () => {
    stopPlaying();
    cancelJump();
    note = "";
    const changed = state.source !== "magnet" || state.side !== "below";
    Object.assign(state, { source: "magnet", side: "below", dist: Number(button.dataset.stand) });
    syncControls();
    if (changed) { traversal = false; reset(); } else goToState();
  });
});
$("flip").addEventListener("click", () => startJump({ preset: false }));
// model switch: article model (size factor 1) or refined model (calibrated size factor); restarts from a flat sheet
for (const [id, scale] of [["model-article", 1], ["model-refined", REFINED]]) {
  $(id)?.addEventListener("click", () => {
    stopPlaying();
    cancelJump();
    note = "";
    traversal = false;
    state.scale = scale;
    syncControls();
    reset();
  });
}
$("view-robot").addEventListener("click", view.viewRobot);
$("view-setup").addEventListener("click", view.viewSetup);

function togglePlay(kind, button) {
  const start = playing !== kind;
  stopPlaying();
  cancelJump();
  note = "";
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
    goToState();
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
}
$("play-distance").addEventListener("click", (e) => togglePlay("distance", e.currentTarget));
$("play-rotate").addEventListener("click", (e) => togglePlay("rotate", e.currentTarget));

// ------------------------------------------------------- jump (dynamic mode)
// Plays the dynamic model (sim.js makeDynamics) in slow motion. preset: the
// obstacle-traversal example; otherwise the field or pole is reversed
// instantly from the current resting state.
function cancelJump() {
  if (!jump) return;
  if (jump.mode === "live") { finishLive(); return; }   // keep the position the sheet has rolled to
  reset();   // the sheet may be in mid-air: start again from flat at the current settings
}

function startJump({ preset, pauseAt = null }) {
  if (jump?.mode === "live") finishLive();
  stopPlaying();
  if (jump) reset();
  note = "";
  let onUntil = Infinity;
  if (preset) {
    traversal = true;
    Object.assign(state, DEFAULTS, { source: "uniform", bmag: TRAVERSAL.bmag, bdir: TRAVERSAL.dir, N: TRAVERSAL.N, scale: 1 });
    buildSheet();
    q = flatStart();                       // the resting position: flat on the ground, no field
    onUntil = TRAVERSAL.tOff;
  } else {
    if (last.airborne || !Number.isFinite(last.energy)) return;   // no resting state to start from
    state[dialKey()] = wrap180(state[dialKey()] + 180);
  }
  const restDir = wrap180(state[dialKey()] + 180);   // direction the sheet was resting in
  syncControls();
  const terrain = makeTerrain({ K: P("ground_K"), walls: traversal ? [WALL] : [] });
  let dt = stableStep(sheet, q, terrain, 0.4, SELF_K);
  if (preset) dt = TRAVERSAL.tFly / Math.ceil(TRAVERSAL.tFly / dt);   // same step as the reference case
  const startX = meanX(q);
  const on = makeField(fieldSpec(targetOf()));
  const off = makeField({ type: "uniform", Bx: 0, By: 0 });
  jump = {
    mode: "jump", preset, pauseAt, dt, onUntil, startX, restDir, held: pauseAt !== null,
    fieldAt: (t) => (t < onUntil ? on : off),
    dyn: makeDynamics(sheet, { terrain, g: P("g"), jointDamping: 1e-4, selfK: SELF_K }),
    q: Float64Array.from(q), v: new Float64Array(sheet.N + 2),
    t: 0, peak: 0, quiet: 0, lastFrame: null, rate: LAUNCH.slow, stopped: false, holdUntil: null,
    wide: preset ? [-9, 27, 24] : null,
    restEnergy: 1e-4 * sheet.rho * sheet.A * sheet.L * P("g") * sheet.t,
    frame: [startX * 1e3 - LAUNCH.halfWidth, startX * 1e3 + LAUNCH.halfWidth, LAUNCH.height],
  };
  view.viewJump(...jump.frame);
  renderJump();
  requestAnimationFrame(jumpFrame);
}

function jumpFrame(now) {
  const J = jump;
  if (!J || J.stopped) return;
  const rolling = J.mode === "roll";
  if (J.holdUntil === null) J.holdUntil = now + (J.pauseAt === null && !rolling ? LAUNCH.hold : 0);
  if (now < J.holdUntil) {                 // show the resting shape before the field is reversed
    $("sim-status").textContent = J.preset
      ? `Resting position: flat on the ground, no field. A ${TRAVERSAL.bmag} mT field at ${TRAVERSAL.dir} degrees is about to be switched on; the launch plays in close-up first.`
      : "Resting shape. The field is about to be reversed; the launch plays in close-up first.";
    requestAnimationFrame(jumpFrame);
    return;
  }
  if (J.held === false) { J.held = true; syncControls(); }   // from here on the reversed direction is shown
  const real = J.lastFrame === null ? 16 : Math.min(now - J.lastFrame, 50);   // ms of wall-clock time
  J.lastFrame = now;
  const launching = !rolling && J.t < LAUNCH.until;
  const slow = rolling ? ROLL.slow : launching ? LAUNCH.slow : slowMotion;
  const steps = Math.max(1, Math.round(real / 1e3 / slow / J.dt));
  const began = performance.now();
  let done = 0;
  while (done < steps && !(done % 16 === 0 && performance.now() - began > 14)) {
    const info = J.dyn.step(J.q, J.v, J.fieldAt(J.t), J.dt);
    J.t += J.dt;
    J.quiet = info.T < J.restEnergy ? J.quiet + J.dt : 0;
    done += 1;
    if (launching && J.t >= LAUNCH.until) break;      // change speed and view at the end of the launch
    if (J.pauseAt !== null && J.t >= J.pauseAt) { J.stopped = true; break; }
    if (rolling && J.t * ROLL.revs >= ROLL.turns) break;
  }
  J.rate = real / 1e3 / (done * J.dt);
  const { low, cx, cy } = renderJump();
  if (!Number.isFinite(cx) || Math.abs(cx) > 55 || cy > 60) {
    J.stopped = true;
    $("sim-status").textContent = "The sheet left the simulated area. Press Reset.";
  } else if (rolling && J.t * ROLL.revs >= ROLL.turns) {
    finishRoll();
    return;
  } else if (!rolling && J.quiet > 0.01 && J.t > (J.preset ? J.onUntil : 0.005) && low < sheet.t * 1e3) {
    finishJump();
    return;
  } else if (!rolling && J.t > 0.6) {
    J.stopped = true;
    $("sim-status").textContent = "Still moving after 0.6 s of simulated time (with the field left on the sheet can keep hopping). Stopped here; press Reset.";
  } else if (J.stopped) {
    $("sim-status").textContent = `Paused at ${(J.t * 1e3).toFixed(1)} ms of simulated time.`;
  }
  if (!J.stopped) requestAnimationFrame(jumpFrame);
}

function renderJump() {
  const J = jump;
  const mm = nodePositions(sheet, J.q).map(([x, y]) => [x * 1e3, y * 1e3]);
  const rolling = J.mode === "roll";
  const turns = rolling ? Math.min(J.t * ROLL.revs, ROLL.turns) : 0;
  if (rolling) {                           // the magnet controls follow the stage motion
    if (ROLL.kind === "magnet") {
      state.offset = ROLL.offset + ROLL.perTurn * turns;
      state.pole = wrap180(ROLL.pole + ROLL.sense * 360 * turns);
    } else {
      state.bdir = wrap180(ROLL.pole + ROLL.sense * 360 * turns);
    }
    syncControls();
  }
  const fieldOn = J.t < J.onUntil;
  const spec = fieldSpec(targetOf());
  const low = Math.min(...mm.map((p) => p[1])) - (sheet.t * 1e3) / 2;
  const cx = mm.reduce((sum, p) => sum + p[0], 0) / mm.length;
  const cy = mm.reduce((sum, p) => sum + p[1], 0) / mm.length;
  J.peak = Math.max(J.peak, low);
  if (rolling && Math.abs(cx - (J.frame[0] + J.frame[1]) / 2) > 0.05) {  // camera follows the robot smoothly
    J.frame = [cx - 7, cx + 7, 6];
    view.viewJump(...J.frame);
  }
  if (J.wide && J.t >= LAUNCH.until) {       // launch over: pull back to show the wall and the flight
    J.frame = J.wide;
    J.wide = null;
    view.viewJump(...J.frame);
  }
  if (!rolling && (!J.preset || J.t < LAUNCH.until) && (cx < J.frame[0] + 1 || cx > J.frame[1] - 1 || cy > J.frame[2] * 0.85)) {
    J.frame = [Math.min(J.frame[0], cx - 5), Math.max(J.frame[1], cx + 5), Math.max(J.frame[2], cy * 1.4)];
    view.viewJump(...J.frame);
  }
  // during the hold before a jump, show the direction the sheet is resting in, then the reversed one
  const shown = !rolling && J.held === false ? J.restDir : state[dialKey()];
  const fieldShown = fieldOn && !(J.preset && J.held === false);   // the traversal starts with no field
  showOrientation(shown, state.source === "magnet" || fieldShown);
  view.update({
    nodes: mm, width: sheet.w * 1e3, thickness: sheet.t * 1e3,
    mAngles: Array.from(sheet.phiMid, (phi, i) => phi + J.q[2 + i]),
    showM: $("show-m").checked,
    magnet: state.source === "magnet"
      ? { x: spec.x * 1e3, y: spec.y * 1e3, angle: rolling ? spec.angle : rad(shown), side: P("magnet_side") * 1e3 } : null,
    uniform: state.source === "uniform" && fieldShown && state.bmag > 0 ? { angle: rad(shown) } : null,
    wall: traversal ? WALL.map((v) => v * 1e3) : null,
    startX: J.startX * 1e3,
  });
  $("sim-status").textContent = rolling
    ? (ROLL.kind === "magnet"
      ? `Rolling: the stage turns ${ROLL.revs} times per second of simulated time (about 10 times faster than the recording), shown ${ROLL.slow} times slower than that.`
      : `Rolling: a uniform ${ROLL.bmag} mT field turning ${ROLL.revs} times per second of simulated time, shown ${ROLL.slow} times slower than that.`)
    : J.t < LAUNCH.until
      ? `Launch in close-up: the first ${(LAUNCH.until * 1e3).toFixed(0)} ms, slowed down further.` : "";
  $("sim-status").classList.add("info");
  const travelNow = cx - J.startX * 1e3;
  const rows = rolling ? [
    ["Simulated time", `${(J.t * 1e3).toFixed(0)} ms`],
    ["Playback", `${J.rate.toFixed(0)} × slower than simulated time`],
    [ROLL.kind === "magnet" ? "Magnet turns" : "Field turns", turns.toFixed(2)],
    ...(ROLL.kind === "magnet" ? [["Magnet travel", `${(ROLL.perTurn * turns).toFixed(2)} mm (${ROLL.perTurn} mm per turn)`]] : []),
    ["Robot travel", `${travelNow.toFixed(2)} mm`],
    ["Robot travel per turn", turns > 0.25 ? `${(travelNow / turns).toFixed(2)} mm` : "..."],
    ...(ROLL.kind === "magnet"
      ? [["Robot minus magnet", `${(cx - state.offset).toFixed(2)} mm (${(-ROLL.offset).toFixed(1)} at the start)`]] : []),
    ["Sheet", `${(sheet.L * 1e3).toFixed(2)} mm long, ${(sheet.t * 1e3).toFixed(3)} mm thick (size scale ${state.scale})`],
  ] : [
    ["Simulated time", `${(J.t * 1e3).toFixed(1)} ms`],
    ["Playback", `${J.rate.toFixed(0)} × slower than real time`],
    ["Field", state.source === "uniform"
      ? (fieldOn ? `${state.bmag.toFixed(1)} mT uniform at ${state.bdir.toFixed(0)}°` : "off (pulse ended)")
      : `cube magnet, pole at ${state.pole.toFixed(0)}°`],
    ["Lowest point above the ground", `${Math.max(low, 0).toFixed(2)} mm`],
    ["Peak clearance so far", `${J.peak.toFixed(2)} mm`],
    ["Horizontal travel", `${(cx - J.startX * 1e3).toFixed(2)} mm`],
  ];
  if (traversal) {
    rows.push(["Wall height h", `${(WALL[2] * 1e3).toFixed(0)} mm = ${(WALL[2] / sheet.t).toFixed(0)} t (t = ${(sheet.t * 1e3).toFixed(3)} mm)`]);
  }
  rows.push(["State", "dynamic model, in motion"]);
  $("readout").replaceChildren(...rows.flatMap(([k, v]) => {
    const dt = document.createElement("dt");
    dt.textContent = k;
    const dd = document.createElement("dd");
    dd.textContent = v;
    return [dt, dd];
  }));
  return { low, cx, cy };
}

// ------------------------------------------- turning the square magnet by hand (dynamic model)
// `deg` is the new direction on the control; `extraTurns` adds whole turns (used by ?demo=dial).
function liveTurn(deg, extraTurns = 0) {
  const key = dialKey();
  if (!jump) {
    if (last.airborne || !Number.isFinite(last.energy)) {    // no resting state to start from
      state[key] = deg;
      syncControls();
      goToState();
      return;
    }
    startLive();
  }
  const J = jump;
  J.target += wrap180(deg - wrap180(J.target)) + 360 * extraTurns;   // the short way round, turns add up
  state[key] = deg;
  syncControls();
}

function startLive() {
  const key = dialKey();
  {
    const terrain = makeTerrain({ K: P("ground_K"), walls: traversal ? [WALL] : [] });
    const startX = meanX(q);
    jump = {
      mode: "live", key, startX, lastX: startX * 1e3, angle: applied[key], target: applied[key],
      // as on the rig, the stage slides while the magnet turns (RIG.perTurn mm per turn)
      offset0: state.offset, angle0: applied[key],
      dt: stableStep(sheet, q, terrain, 0.4, SELF_K),
      dyn: makeDynamics(sheet, { terrain, g: P("g"), jointDamping: LIVE.damping, selfK: SELF_K }),
      q: Float64Array.from(q), v: new Float64Array(sheet.N + 2),
      t: 0, quiet: 0, lastFrame: null, rate: LIVE.slow, stopped: false,
      restEnergy: 1e-4 * sheet.rho * sheet.A * sheet.L * P("g") * sheet.t,
    };
    requestAnimationFrame(liveFrame);
  }
}

// ------------------------------------------------------------ live motor stream (see serial.js)
let stream = null;        // { kind, stop(), rows, skipped, latest }

function setStreamStatus(text) {
  if ($("live-status")) $("live-status").textContent = text;
  else if (text) { $("sim-status").textContent = text; $("sim-status").classList.add("info"); }
}

async function startStream(kind) {
  stopStream();
  stopPlaying();
  jump = null;
  note = "";
  traversal = false;
  Object.assign(state, DEFAULTS, { source: "magnet", side: "below", dist: HW.depth, offset: HW.offset, pole: HW.pole,
    N: HW.N, scale: HW.scale });
  syncControls();
  reset();
  const S = { kind, rows: 0, skipped: 0, latest: null, stop: () => {} };
  const split = makeLineSplitter();
  const tracker = makeMagnetTracker({ rpmScale: Number($("live-rpm-scale")?.value) || 1 });
  let columns = null;
  const feed = (text) => {
    if (stream !== S) return;
    for (const line of split(text)) {
      const parsed = parseLine(line, columns);
      if (!parsed) { S.skipped += 1; continue; }
      if (parsed.header) { columns = parsed.header; continue; }
      S.latest = tracker(parsed.row);
      S.rows += 1;
    }
    if (!jump && S.latest) {             // first data: start the dynamic model from the resting shape
      startLive();
      jump.hw = { offset0: state.offset, pole0: state.pole, offset: state.offset };
    } else if (S.latest && !jump?.hw) {
      stopStream("Stopped: another control was used.");   // the user took over
    }
  };
  if (kind === "fake") {
    const began = performance.now();
    let sent = 0;
    const timer = setInterval(() => {
      const elapsed = performance.now() - began;
      feed(fakeStreamText(sent, elapsed));
      sent = elapsed;
    }, 50);
    S.stop = () => clearInterval(timer);
    stream = S;
    setStreamStatus("Test stream running (made-up data, no hardware).");
    return;
  }
  if (!("serial" in navigator)) {
    setStreamStatus("This browser cannot read USB serial ports. Use Chrome or Edge on a laptop or desktop.");
    return;
  }
  try {
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: BAUD });
    const reader = port.readable.pipeThrough(new TextDecoderStream()).getReader();
    let open = true;
    S.stop = () => { open = false; reader.cancel().catch(() => {}).then(() => port.close()).catch(() => {}); };
    stream = S;
    setStreamStatus(`Connected at ${BAUD} baud, waiting for the header line (time_ms,x_mm,...). Reset the Arduino if nothing arrives.`);
    while (open) {
      const { value, done } = await reader.read();
      if (done) break;
      feed(value);
    }
  } catch (error) {
    setStreamStatus(`Could not read the port: ${error.message} (is the Arduino Serial Monitor still open?)`);
  }
  if (stream === S) stopStream("The port closed.");
}

function stopStream(message = "Not connected.") {
  if (!stream) return;
  const S = stream;
  stream = null;
  S.stop();
  if (jump?.hw) finishLive();
  setStreamStatus(message);
}
// the live Arduino panel was taken off the page; the stream still runs from ?demo=stream
$("live-connect")?.addEventListener("click", () => startStream("serial"));
$("live-fake")?.addEventListener("click", () => startStream("fake"));
$("live-stop")?.addEventListener("click", () => stopStream());

function liveFrame(now) {
  const J = jump;
  if (!J || J.mode !== "live" || J.stopped) return;
  const real = J.lastFrame === null ? 16 : Math.min(now - J.lastFrame, 50);
  J.lastFrame = now;
  const steps = Math.max(1, Math.round(real / 1e3 / (J.hw ? HW.compress : LIVE.slow) / J.dt));
  const began = performance.now();
  const base = targetOf();
  let done = 0;
  // motor stream: the magnet moves evenly, over this frame, to the newest logged position and angle
  const latest = J.hw && stream?.latest;
  const dAngle = latest ? (J.hw.pole0 + latest.angleDeg - J.angle) / steps : 0;
  const dOffset = latest ? (J.hw.offset0 + latest.xMm - J.hw.offset) / steps : 0;
  while (done < steps && !(done % 16 === 0 && performance.now() - began > 14)) {
    if (J.hw) {
      J.angle += dAngle;
      J.target = J.angle;
      base.offset = J.hw.offset += dOffset;
    }
    J.angle = turnToward(J.angle, J.target, LIVE.revs * 360 * J.dt);
    if (!J.hw && state.source === "magnet") {
      base.offset = state.offset = slideWithSpin(J.offset0, J.angle0, J.angle, RIG.perTurn);
    }
    const info = J.dyn.step(J.q, J.v, makeField(fieldSpec({ ...base, [J.key]: J.angle })), J.dt);
    J.t += J.dt;
    J.quiet = info.T < J.restEnergy && J.angle === J.target ? J.quiet + J.dt : 0;
    done += 1;
  }
  J.rate = real / 1e3 / (done * J.dt);
  if (J.hw) {
    state.offset = J.hw.offset;
    state.pole = wrap180(Math.round(J.angle));
    syncControls();
    J.quiet = 0;                           // runs until the stream is stopped
  }
  const cx = renderLive();
  if (!Number.isFinite(cx) || Math.abs(cx) > 55) {
    J.stopped = true;
    $("sim-status").textContent = "The sheet left the simulated area. Press Reset.";
  } else if (J.quiet > 0.01) {
    finishLive();
  } else {
    requestAnimationFrame(liveFrame);
  }
}

function renderLive() {
  const J = jump;
  const mm = nodePositions(sheet, J.q).map(([x, y]) => [x * 1e3, y * 1e3]);
  const cx = mm.reduce((sum, p) => sum + p[0], 0) / mm.length;
  const spec = fieldSpec({ ...targetOf(), [J.key]: J.angle });
  if (Number.isFinite(cx)) view.pan(cx - J.lastX);       // the camera moves with the robot, keeping its angle
  J.lastX = cx;
  showOrientation(wrap180(J.angle), state.source === "magnet" || state.bmag > 0);
  view.update({
    nodes: mm, width: sheet.w * 1e3, thickness: sheet.t * 1e3,
    mAngles: Array.from(sheet.phiMid, (phi, i) => phi + J.q[2 + i]),
    showM: $("show-m").checked,
    magnet: state.source === "magnet"
      ? { x: spec.x * 1e3, y: spec.y * 1e3, angle: spec.angle, side: P("magnet_side") * 1e3 } : null,
    uniform: state.source === "uniform" && state.bmag > 0 ? { angle: rad(J.angle) } : null,
    wall: traversal ? WALL.map((v) => v * 1e3) : null,
    startX: J.startX * 1e3,
  });
  const behind = Math.abs(J.target - J.angle);
  if (J.hw) {
    const L = stream?.latest;
    $("sim-status").textContent = stream?.kind === "fake"
      ? "Test stream (made-up motor data, no hardware): the magnet follows the stream and the model responds."
      : "Live from the Arduino: the magnet follows the motor log and the model responds.";
    $("sim-status").classList.add("info");
    const rows = [
      ["Lines read", `${stream?.rows ?? 0} (${stream?.skipped ?? 0} skipped)`],
      ["Log time", L ? `${(L.tMs / 1e3).toFixed(1)} s` : "..."],
      ["Stage travel (log)", L ? `${L.xMm.toFixed(2)} mm` : "..."],
      ["Magnet rotation (log)", L ? `${(L.angleDeg / 360).toFixed(2)} turns, from the ${L.angleSource === "encoder" ? "encoder angle" : "logged speed"}` : "..."],
      ["Event", L?.event || "none"],
      ["Simulated robot travel", `${(cx - J.startX * 1e3).toFixed(2)} mm`],
      ["Robot minus magnet", `${(cx - J.hw.offset).toFixed(2)} mm`],
      ["Model time per real second", `${(1e3 / J.rate).toFixed(0)} ms (target ${(1e3 / HW.compress).toFixed(0)})`],
      ["State", "dynamic model, driven by the stream"],
    ];
    $("readout").replaceChildren(...rows.flatMap(([k, v]) => {
      const dt = document.createElement("dt");
      dt.textContent = k;
      const dd = document.createElement("dd");
      dd.textContent = v;
      return [dt, dd];
    }));
    return cx;
  }
  $("sim-status").textContent = `Dynamic model: the ${state.source === "magnet" ? "pole" : "field"} follows the square magnet at up to `
    + `${LIVE.revs} turns per second of simulated time, shown about ${LIVE.slow} times slower. Keep turning it to roll the sheet.`
    + (state.source === "magnet" ? ` As on the rig, the stage slides ${RIG.perTurn} mm per magnet turn.` : "");
  $("sim-status").classList.add("info");
  const rows = [
    ["Simulated time", `${(J.t * 1e3).toFixed(0)} ms`],
    ["Playback", `${J.rate.toFixed(0)} × slower than simulated time`],
    [state.source === "magnet" ? "Pole direction now" : "Field direction now",
      `${wrap180(J.angle).toFixed(0)}°${behind > 0.5 ? ` (${behind.toFixed(0)}° still to turn)` : ""}`],
    ["Robot travel since the start line", `${(cx - J.startX * 1e3).toFixed(2)} mm`],
    ...(state.source === "magnet" ? [["Magnet position", `${state.offset.toFixed(2)} mm (slides ${RIG.perTurn} mm per turn)`]] : []),
    ["State", "dynamic model, in motion"],
  ];
  $("readout").replaceChildren(...rows.flatMap(([k, v]) => {
    const dt = document.createElement("dt");
    dt.textContent = k;
    const dd = document.createElement("dd");
    dd.textContent = v;
    return [dt, dd];
  }));
  return cx;
}

// the sheet has come to rest (or another control was used): hand its position back to the slow mode
function finishLive() {
  const J = jump;
  jump = null;
  const end = Float64Array.from(J.q);
  const travel = (meanX(end) - J.startX) * 1e3;
  state[J.key] = wrap180(Math.round(J.angle));
  if (state.source === "magnet" && !J.hw) state.offset = slideWithSpin(J.offset0, J.angle0, J.angle, RIG.perTurn);
  syncControls();
  q = end;
  OPTIONS.holdCentroidX = meanX(end);
  applied = targetOf();
  if (!solveAt(targetOf())) {
    q = end;
    applied = targetOf();
  }
  note = Math.abs(travel) > 0.05 ? `At rest. The robot travelled ${travel.toFixed(1)} mm while the square magnet was turned.` : "";
  render();
}

// Rolling under the rotating, travelling magnet (dynamic model, time-compressed stage motion).
function startRoll({ pauseAt = null, kind = "field" } = {}) {
  ROLL = ROLLS[kind];
  stopPlaying();
  jump = null;
  note = "";
  traversal = false;
  Object.assign(state, DEFAULTS, ROLL.kind === "magnet"
    ? { source: "magnet", side: "below", dist: ROLL.dist, offset: ROLL.offset, pole: wrap180(ROLL.pole) }
    : { source: "uniform", bmag: ROLL.bmag, bdir: wrap180(ROLL.pole) }, { scale: ROLL.scale, N: ROLL.N });
  syncControls();
  buildSheet();
  const terrain = makeTerrain({ K: P("ground_K") });
  const R = ROLL;
  const magnet = (turns, strength = 1) => {
    const angle = rad(R.pole + R.sense * 360 * turns);
    return R.kind === "magnet"
      ? makeField({ type: "dipole", x: (R.offset + R.perTurn * turns) * 1e-3, y: -R.dist * 1e-3,
        moment: MOMENT * strength, angle })
      : makeField({ type: "uniform", Bx: R.bmag * 1e-3 * strength * Math.cos(angle), By: R.bmag * 1e-3 * strength * Math.sin(angle) });
  };
  // bring the magnet's pull on over tRamp and let the sheet settle with friction
  const rest = simulate(sheet, (t) => magnet(0, Math.min(1, t / ROLL.tRamp)), flatStart(), ROLL.tRest,
    { terrain, g: P("g"), jointDamping: ROLL.damping, recordDt: 1e-2, selfK: SELF_K });
  q = rest.q.at(-1);
  q[0] -= meanX(q);                        // start the roll at x = 0 so the ruler reads travel directly
  const startX = meanX(q);
  jump = {
    mode: "roll", preset: false, pauseAt, startX, onUntil: Infinity,
    dt: stableStep(sheet, q, terrain, 0.4, SELF_K),
    fieldAt: (t) => magnet(Math.min(t * ROLL.revs, ROLL.turns)),
    dyn: makeDynamics(sheet, { terrain, g: P("g"), jointDamping: ROLL.damping, selfK: SELF_K }),
    q: Float64Array.from(q), v: new Float64Array(sheet.N + 2),
    t: 0, peak: 0, quiet: 0, lastFrame: null, rate: ROLL.slow, stopped: false, holdUntil: null, wide: null,
    frame: [startX * 1e3 - 7, startX * 1e3 + 7, 6],
  };
  view.viewJump(...jump.frame);
  renderJump();
  requestAnimationFrame(jumpFrame);
}

function finishRoll() {
  const J = jump;
  jump = null;
  const end = Float64Array.from(J.q);
  const travel = (meanX(end) - J.startX) * 1e3;
  syncControls();
  q = end;
  OPTIONS.holdCentroidX = meanX(end);
  applied = targetOf();
  if (!solveAt(targetOf())) {
    q = end;
    applied = targetOf();
  }
  note = `Rolling finished after ${ROLL.turns} turns: the robot travelled ${travel.toFixed(1)} mm `
    + `(${(travel / ROLL.turns).toFixed(2)} mm per turn)`
    + (ROLL.kind === "magnet" ? `, the magnet ${(ROLL.perTurn * ROLL.turns).toFixed(1)} mm (${ROLL.perTurn} mm per turn)` : "")
    + ". Back in the slow mode at the new position.";
  render();
}

// the sheet has come to rest: hand its position back to the slow mode
function finishJump() {
  const J = jump;
  jump = null;
  const landed = Float64Array.from(J.q);
  const travel = (meanX(landed) - J.startX) * 1e3;
  if (J.preset) state.bmag = 0;   // the field pulse has ended
  syncControls();
  q = landed;
  OPTIONS.holdCentroidX = meanX(landed);
  if (!solveAt(targetOf())) {
    q = landed;
    applied = targetOf();
  }
  const cleared = traversal && Math.min(...nodePositions(sheet, q).map((p) => p[0])) > WALL[1];
  note = `Jump finished after ${(J.t * 1e3).toFixed(0)} ms: peak clearance ${J.peak.toFixed(1)} mm, travel ${travel.toFixed(1)} mm`
    + `${cleared ? `, at rest beyond the ${(WALL[2] * 1e3).toFixed(0)} mm wall` : ""}. Back in the slow mode at the new position.`;
  render();
}

syncControls();
reset();
{
  // reproducible links: ?demo=roll (rolling example), ?demo=jump (traversal example), ?demo=flip (Flip field from the default
  // state); optional slow=<factor> (default 40) and pause=<ms of simulated time>
  const query = new URLSearchParams(location.search);
  const demo = query.get("demo");
  const slow = Number(query.get("slow"));
  const pause = Number(query.get("pause"));
  if (slow >= 1) slowMotion = slow;
  // for checking: launchslow=<factor> for the close-up phase, turns=<magnet turns> for the rolling example
  if (Number(query.get("launchslow")) >= 1) LAUNCH.slow = Number(query.get("launchslow"));
  if (Number(query.get("turns")) > 0) for (const r of Object.values(ROLLS)) r.turns = Number(query.get("turns"));
  const pauseAt = pause > 0 ? pause / 1e3 : null;
  if (demo === "jump" || demo === "flip") startJump({ preset: demo === "jump", pauseAt });
  if (demo === "roll") startRoll({ pauseAt, kind: "rig" });
  if (demo === "rollfield") startRoll({ pauseAt, kind: "field" });
  // for checking: turn the square magnet by `turns` turns (default 2) with the uniform field
  if (demo === "dial") {
    if (query.get("source") === "uniform") Object.assign(state, PRESETS.cshape);
    syncControls();
    reset();
    liveTurn(state[dialKey()], -(Number(query.get("turns")) || 2));
  }
  if (demo === "stream") startStream("fake");            // the built-in test stream
  if (demo === "rotate") togglePlay("rotate", $("play-rotate"));   // the slow Rotate pole animation
  if (demo) $("sim").scrollIntoView();
}
