// Live motor stream from the Arduino: text lines in the format of docs/motor_log_instructions.md
//   time_ms,x_mm,y_mm,spin_cmd,spin_rpm,spin_dir,event      (optionally with an angle_deg column)
// No DOM here, so node can test it (tests/serial.test.mjs). The page reads the port with Web Serial.

export const BAUD = 115200;
export const SAMPLE_MS = 20;

// returns a function: feed it text chunks as they arrive, get back the complete lines
export function makeLineSplitter() {
  let rest = "";
  return (chunk) => {
    const parts = (rest + chunk).split("\n");
    rest = parts.pop();
    return parts.map((line) => line.replace(/\r$/, "")).filter((line) => line.length > 0);
  };
}

// One line -> { header: [names] } for a header line, { row: {...} } for a data line, or null for
// anything else (boot messages, cut lines). Without `columns` only a header can be recognised.
export function parseLine(line, columns = null) {
  const cells = line.trim().split(",").map((c) => c.trim());
  if (cells[0] === "time_ms") return { header: cells };
  if (!columns || cells.length < Math.min(columns.length, 3) || cells[0] === "") return null;
  const row = {};
  for (let i = 0; i < columns.length; i++) {
    const name = columns[i];
    if (name === "event") { row.event = cells[i] ?? ""; continue; }
    if (cells[i] === undefined || cells[i] === "") { if (i < 3) return null; continue; }
    const value = Number(cells[i]);
    if (!Number.isFinite(value)) return null;
    row[name] = value;
  }
  return row.time_ms === undefined || row.x_mm === undefined ? null : { row };
}

// Follows the magnet through the rows. Returns, for each row, the stage travel and the magnet
// rotation since the first row: { tMs, xMm, angleDeg (unwrapped, turns add up), angleSource, event }.
// With an angle_deg column (encoder) the angle is read directly; otherwise it is integrated from
// spin_rpm * spin_dir * rpmScale (rpmScale = measured speed / logged speed, from the calibration).
export function makeMagnetTracker({ rpmScale = 1 } = {}) {
  let first = null, last = null, angle = 0;
  return (row) => {
    if (!first) first = row;
    const encoder = row.angle_deg !== undefined;
    if (last) {
      if (encoder) {
        let d = (row.angle_deg - last.angle_deg) % 360;
        if (d > 180) d -= 360;
        if (d < -180) d += 360;
        angle += d;
      } else {
        const dt = (row.time_ms - last.time_ms) / 60000;   // minutes
        angle += (last.spin_rpm ?? 0) * (last.spin_dir ?? 0) * rpmScale * 360 * dt;
      }
    }
    last = row;
    return {
      tMs: row.time_ms - first.time_ms, xMm: row.x_mm - first.x_mm, angleDeg: angle,
      angleSource: encoder ? "encoder" : "speed", event: row.event ?? "",
    };
  };
}

// ---------------------------------------------------------------- test stream (no hardware)
// A made-up run in the same format, with an encoder column: 2 s still, 10 s rolling forward at
// 39 rpm with the stage moving 4.57 mm per magnet turn (the values seen in the 12/3 video), 2 s
// still, 10 s back, then still. Repeats every FAKE_PERIOD_MS.
export const FAKE_PERIOD_MS = 30000;
const FAKE = { rpm: 39, mmPerTurn: 4.57, header: "time_ms,x_mm,y_mm,spin_cmd,spin_rpm,spin_dir,angle_deg,event" };

function fakeRow(ms) {
  const t = (ms % FAKE_PERIOD_MS) / 1000;
  const phase = t < 2 ? 0 : t < 12 ? 1 : t < 14 ? 0 : t < 24 ? -1 : 0;
  const rolled = t < 2 ? 0 : t < 12 ? t - 2 : t < 14 ? 10 : t < 24 ? 24 - t : 0;   // seconds of net forward rolling
  const turns = (rolled * FAKE.rpm) / 60;
  const event = { 0: "start", 2000: "roll_begin", 12000: "roll_end", 14000: "reverse", 24000: "roll_end" }[ms % FAKE_PERIOD_MS] ?? "";
  const angle = (((turns * 360) % 360) + 360) % 360;
  return [ms, (turns * FAKE.mmPerTurn).toFixed(2), "0.00", 1500 + 120 * phase, (FAKE.rpm * Math.abs(phase)).toFixed(1), phase,
    angle.toFixed(1), event].join(",");
}

// the text the fake Arduino prints for sample times in [fromMs, toMs)
export function fakeStreamText(fromMs, toMs) {
  let text = "";
  for (let ms = Math.ceil(fromMs / SAMPLE_MS) * SAMPLE_MS; ms < toMs; ms += SAMPLE_MS) {
    if (ms === 0) text += `${FAKE.header}\r\n`;
    text += `${fakeRow(ms)}\r\n`;
  }
  return text;
}
