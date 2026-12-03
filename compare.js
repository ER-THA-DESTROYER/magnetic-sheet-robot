// Comparison section: overlays the tracked centerline and the simulated shape
// on the video, frame by frame, and shows the error metrics.
// Data: data/comparison.json, written by sim/tools/compare_video.py.
const $ = (id) => document.getElementById(id);
const data = await (await fetch("data/comparison.json")).json();
const video = $("cmp-video");
const canvas = $("cmp-overlay");
const ctx = canvas.getContext("2d");
const scrub = $("cmp-scrub");
const byFrame = new Map(data.frames.map((f) => [f.frame, f]));
const lastFrame = data.frames.at(-1).frame;

$("cmp-dummy-note").hidden = !data.is_dummy;
scrub.max = lastFrame;

const toPx = ([x, y]) => [data.origin_px[0] + x * data.px_per_mm, data.origin_px[1] - y * data.px_per_mm];

function drawLine(points, color, dash) {
  ctx.beginPath();
  points.map(toPx).forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  ctx.strokeStyle = color;
  ctx.lineWidth = 2.5;
  ctx.setLineDash(dash);
  ctx.stroke();
}

// ------------------------------------------------------------------- chart
const chart = $("cmp-chart");
const box = { x0: 44, x1: 310, y0: 12, y1: 132 };
const dMax = Math.max(...data.frames.map((f) => f.distance_mm));
const dMin = Math.min(...data.frames.map((f) => f.distance_mm));
const eMax = Math.max(...data.frames.map((f) => f.rms_pct_L)) * 1.15;
const cx = (d) => box.x0 + ((dMax - d) / (dMax - dMin)) * (box.x1 - box.x0); // far to near
const cy = (e) => box.y1 - (e / eMax) * (box.y1 - box.y0);
const svg = (tag, attrs, text) => {
  const el = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  chart.appendChild(el);
  return el;
};
svg("path", { d: `M${box.x0},${box.y0}V${box.y1}H${box.x1}`, fill: "none", stroke: "#5b6776" });
svg("path", {
  d: data.frames.map((f, i) => `${i ? "L" : "M"}${cx(f.distance_mm).toFixed(1)},${cy(f.rms_pct_L).toFixed(1)}`).join(""),
  fill: "none", stroke: "#0b6e99", "stroke-width": 2,
});
for (const d of [dMax, (dMax + dMin) / 2, dMin]) {
  svg("text", { x: cx(d), y: box.y1 + 14, "text-anchor": "middle", "font-size": 10, fill: "#5b6776" }, d.toFixed(0));
}
for (const e of [0, eMax / 2, eMax]) {
  svg("text", { x: box.x0 - 5, y: cy(e) + 3, "text-anchor": "end", "font-size": 10, fill: "#5b6776" }, e.toFixed(1));
}
svg("text", { x: (box.x0 + box.x1) / 2, y: 164, "text-anchor": "middle", "font-size": 11, fill: "#1b2430" }, "magnet distance (mm)");
svg("text", { x: 12, y: (box.y0 + box.y1) / 2, "text-anchor": "middle", "font-size": 11, fill: "#1b2430", transform: `rotate(-90 12 ${(box.y0 + box.y1) / 2})` }, "RMS error (% of L)");
const marker = svg("circle", { r: 4.5, fill: "#c2410c" });

// ------------------------------------------------------------------- frame
function show(frameIndex) {
  const frame = byFrame.get(Math.min(Math.max(frameIndex, data.frames[0].frame), lastFrame));
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!frame) return;
  drawLine(frame.exp, "#22d3ee", []);
  drawLine(frame.sim, "#fb923c", [7, 5]);
  marker.setAttribute("cx", cx(frame.distance_mm));
  marker.setAttribute("cy", cy(frame.rms_pct_L));
  scrub.value = frame.frame;
  const rows = [
    ["Time", `${frame.t.toFixed(2)} s`],
    ["Magnet distance", `${frame.distance_mm.toFixed(1)} mm`],
    ["RMS shape error", `${frame.rms_mm.toFixed(3)} mm (${frame.rms_pct_L.toFixed(1)}% of L)`],
    ["Tip position error", `${frame.tip_mm.toFixed(3)} mm`],
    ["Tip angle error", `${frame.tip_angle_deg.toFixed(1)}°`],
  ];
  $("cmp-readout").replaceChildren(...rows.flatMap(([k, v]) => {
    const dt = document.createElement("dt");
    dt.textContent = k;
    const dd = document.createElement("dd");
    dd.textContent = v;
    return [dt, dd];
  }));
}

function loop() {
  if (!video.paused) show(Math.round(video.currentTime * data.fps));
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

$("cmp-play").addEventListener("click", () => {
  if (video.paused) video.play(); else video.pause();
});
video.addEventListener("play", () => { $("cmp-play").textContent = "Pause"; });
video.addEventListener("pause", () => { $("cmp-play").textContent = "Play"; });
scrub.addEventListener("input", () => {
  video.pause();
  const frame = Number(scrub.value);
  video.currentTime = (frame + 0.5) / data.fps;
  show(frame);
});

// ------------------------------------------------------------------- table
const tbody = document.querySelector("#cmp-table tbody");
for (const c of data.conditions) {
  const tr = document.createElement("tr");
  [c.distance_mm.toFixed(0), c.rms_mm.toFixed(3), c.rms_pct_L.toFixed(1), c.max_mm.toFixed(3),
    c.tip_mm.toFixed(3), c.tip_angle_deg.toFixed(1)].forEach((text) => {
    const td = document.createElement("td");
    td.className = "num";
    td.textContent = text;
    tr.appendChild(td);
  });
  tbody.appendChild(tr);
}
// start on the middle reported condition, with the video on the same frame
const startFrame = data.conditions[1]?.frame ?? data.frames[0].frame;
const seekToStart = () => { video.currentTime = (startFrame + 0.5) / data.fps; };
if (video.readyState >= 1) seekToStart(); else video.addEventListener("loadedmetadata", seekToStart, { once: true });
show(startFrame);
