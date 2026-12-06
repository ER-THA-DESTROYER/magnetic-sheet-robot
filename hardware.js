// Experiments section: hardware recording with the tracked magnet stage and robot drawn on top.
// Data: data/hardware_tracking.json, written by sim/tools/export_site_tracking.py.
// Pixel values are in the 1920 x 1080 frame of the video.
const $ = (id) => document.getElementById(id);
const d = await (await fetch("data/hardware_tracking.json")).json();
const video = $("hw-video");
const canvas = $("hw-overlay");
const ctx = canvas.getContext("2d");
const scrub = $("hw-scrub");
const zoom = $("hw-zoom");
const MAGNET = "#22d3ee";
const ROBOT = "#fb923c";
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
  if ($("hw-follow").checked && haveRobot) {
    const cx = (d.robot_left[i] + d.robot_right[i]) / 2 / d.frame_px[0];
    const cy = (d.ground[i] + 120) / d.frame_px[1];        // keep the magnet stage in view below
    zoom.style.transformOrigin = `${(cx * 100).toFixed(2)}% ${(cy * 100).toFixed(2)}%`;
    zoom.style.transform = "scale(2.5)";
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
for (const id of ["hw-show", "hw-follow"]) $(id).addEventListener("change", () => show(current));
show(0);
