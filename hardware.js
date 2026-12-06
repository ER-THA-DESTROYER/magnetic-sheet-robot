// Experiments section: hardware recording with the tracked magnet stage and robot drawn on top.
// Data: data/hardware_tracking.json, written by sim/tools/export_site_tracking.py.
// Pixel values are in the 1920 x 1080 frame of the video.
const $ = (id) => document.getElementById(id);
const d = await (await fetch("data/hardware_tracking.json")).json();
// Simulation driven by the tracked magnet: data/hardware_sim.json, written by sim/tools/simulate_video.py.
// Shapes are in mm in the plate frame (x from the robot's parked start, y up from the plate surface).
const sim = await (await fetch("data/hardware_sim.json")).json();
const video = $("hw-video");
const canvas = $("hw-overlay");
const ctx = canvas.getContext("2d");
const scrub = $("hw-scrub");
const zoom = $("hw-zoom");
const MAGNET = "#22d3ee";
const ROBOT = "#fb923c";
const SIM = "#e879f9";
const ZOOM = { setup: 1, stage: 2.5, robot: 7 };
const n = d.t.length;
scrub.max = n - 1;

// index of the sample closest to a video time (samples are sorted in time)
export function sampleAt(times, t) {
  let lo = 0, hi = times.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid; else hi = mid;
  }
  return t - times[lo] <= times[hi] - t ? lo : hi;
}

const fmt = (v, digits, unit) => (v === null ? "not found" : `${v.toFixed(digits)} ${unit}`);

function show(i) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const haveRobot = d.robot_left[i] !== null;
  if ($("hw-show").checked) {
    ctx.lineWidth = 3;
    ctx.strokeStyle = MAGNET;
    const [w, h] = d.template_wh;
    ctx.strokeRect(d.car_x[i], d.car_y[i], w, h);
    if (d.edge_x[i] !== null) {
      // edge direction is stored with y up; the canvas has y down
      const a = (d.edge_deg[i] * Math.PI) / 180;
      const ux = (Math.cos(a) * d.edge_len[i]) / 2, uy = (-Math.sin(a) * d.edge_len[i]) / 2;
      ctx.beginPath();
      ctx.moveTo(d.edge_x[i] - ux, d.edge_y[i] - uy);
      ctx.lineTo(d.edge_x[i] + ux, d.edge_y[i] + uy);
      ctx.stroke();
    }
    if (haveRobot) {
      ctx.strokeStyle = ROBOT;
      ctx.lineWidth = 1.5;
      const pad = 4;
      ctx.strokeRect(d.robot_left[i] - pad, d.robot_top[i] - pad,
        d.robot_right[i] - d.robot_left[i] + 2 * pad, d.ground[i] - d.robot_top[i] + pad);
      ctx.beginPath();
      ctx.moveTo(d.robot_left[i] - 40, d.ground[i]);
      ctx.lineTo(d.robot_right[i] + 40, d.ground[i]);
      ctx.stroke();
    }
  }
  const j = sampleAt(sim.t, d.t[i]);
  const simNodes = sim.nodes_mm[j];
  if ($("hw-sim").checked && d.plate_x0[i] !== null) {
    ctx.strokeStyle = SIM;
    ctx.lineWidth = Math.max(1.5, sim.thickness_mm * d.px_per_mm);
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    simNodes.forEach(([x, y], k) => {
      const px = d.plate_x0[i] + x * d.px_per_mm, py = d.ground[i] - y * d.px_per_mm;
      if (k) ctx.lineTo(px, py); else ctx.moveTo(px, py);
    });
    ctx.stroke();
  }
  const level = $("hw-zoom-level").value;
  if (level !== "setup" && haveRobot) {
    const cx = (d.robot_left[i] + d.robot_right[i]) / 2 / d.frame_px[0];
    // "stage" keeps the magnet in view below the robot; "robot" centres on the robot itself
    const cy = (d.ground[i] + (level === "stage" ? 120 : -8)) / d.frame_px[1];
    zoom.style.transformOrigin = `${(cx * 100).toFixed(2)}% ${(cy * 100).toFixed(2)}%`;
    zoom.style.transform = `scale(${ZOOM[level]})`;
  } else {
    zoom.style.transform = "";
  }
  scrub.value = i;
  const rows = [
    ["Time", `${d.t[i].toFixed(2)} s`],
    ["Magnet position (video)", fmt(d.magnet_x_mm[i], 2, "mm")],
    ["Magnet position (log)", fmt(d.log_x_mm[i], 2, "mm")],
    ["Magnet rotation (video)", fmt(d.magnet_angle_deg[i], 0, "deg")],
    ["Robot position", fmt(d.robot_x_mm[i], 2, "mm")],
    ["Robot outline height", fmt(d.robot_height_mm[i], 2, "mm")],
    ["Simulated robot position", fmt(sim.x_sim_mm[j], 2, "mm")],
    ["Simulation minus video", fmt(d.robot_x_mm[i] === null ? null : sim.x_sim_mm[j] - d.robot_x_mm[i], 2, "mm")],
    ["Simulated height", fmt(sim.height_sim_mm[j], 2, "mm")],
  ];
  $("hw-readout").replaceChildren(...rows.map(([k, v]) => {
    const div = document.createElement("div");
    const dt = document.createElement("dt");
    dt.textContent = k;
    const dd = document.createElement("dd");
    dd.textContent = v;
    div.append(dt, dd);
    return div;
  }));
}

let current = 0;
function loop() {
  if (!video.paused) {
    current = sampleAt(d.t, video.currentTime);
    show(current);
  }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

$("hw-play").addEventListener("click", () => {
  if (video.paused) video.play(); else video.pause();
});
video.addEventListener("play", () => { $("hw-play").textContent = "Pause"; });
video.addEventListener("pause", () => { $("hw-play").textContent = "Play"; });
scrub.addEventListener("input", () => {
  video.pause();
  current = Number(scrub.value);
  video.currentTime = d.t[current];
  show(current);
});
for (const id of ["hw-show", "hw-sim", "hw-zoom-level"]) $(id).addEventListener("change", () => show(current));

// metrics table in the Comparison section
const m = sim.metrics;
const rowsM = [
  ["Robot position, RMS error over the run", `${m.rms_x_mm.toFixed(2)} mm`],
  ["Robot position, largest error", `${m.max_abs_x_error_mm.toFixed(2)} mm`],
  ["Robot position at the end, simulation minus video", `${m.final_x_error_mm.toFixed(2)} mm`],
  ["Travel range, video", `${m.travel_range_video_mm[0].toFixed(1)} to ${m.travel_range_video_mm[1].toFixed(1)} mm`],
  ["Travel range, simulation", `${m.travel_range_sim_mm[0].toFixed(1)} to ${m.travel_range_sim_mm[1].toFixed(1)} mm`],
  ["Robot travel per magnet turn, video / simulation", `${m.travel_per_magnet_turn_video_mm.toFixed(2)} / ${m.travel_per_magnet_turn_sim_mm.toFixed(2)} mm`],
  ["Outline height while parked, video / simulation", `${m.parked_height_video_mm.toFixed(2)} / ${m.parked_height_sim_mm.toFixed(2)} mm`],
  ["Outline width while parked, video / simulation", `${m.parked_width_video_mm.toFixed(2)} / ${m.parked_width_sim_mm.toFixed(2)} mm`],
  ["Mean outline height while moving, video / simulation", `${m.mean_height_video_mm.toFixed(2)} / ${m.mean_height_sim_mm.toFixed(2)} mm`],
];
document.querySelector("#hw-metrics tbody").replaceChildren(...rowsM.map(([k, v]) => {
  const tr = document.createElement("tr");
  const a = document.createElement("td");
  a.textContent = k;
  const b = document.createElement("td");
  b.className = "num";
  b.textContent = v;
  tr.append(a, b);
  return tr;
}));
$("hw-calibrated").textContent = `sheet placed "${sim.calibrated.placement}", pole at ${sim.calibrated.pole_at_start_deg} deg at the start`;
show(0);
