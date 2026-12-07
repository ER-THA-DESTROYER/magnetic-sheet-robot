// Live motor stream: line splitting, parsing and the magnet state it gives. Run with `node --test`.
import assert from "node:assert/strict";
import { test } from "node:test";
import { fakeStreamText, makeLineSplitter, makeMagnetTracker, parseLine } from "../serial.js";

const HEADER = "time_ms,x_mm,y_mm,spin_cmd,spin_rpm,spin_dir,event";

test("splitter joins chunks cut in the middle of a line", () => {
  const split = makeLineSplitter();
  assert.deepEqual(split("0,1.0,0"), []);
  assert.deepEqual(split(",5\r\n20,1.1"), ["0,1.0,0,5"]);
  assert.deepEqual(split(",0,6\n\n"), ["20,1.1,0,6"]);
});

test("parseLine reads a data line by the header's column names", () => {
  const columns = parseLine(HEADER).header;
  assert.deepEqual(columns, HEADER.split(","));
  const row = parseLine("40,0.12,0.00,1620,61.0,1,roll_begin", columns).row;
  assert.equal(row.time_ms, 40);
  assert.equal(row.x_mm, 0.12);
  assert.equal(row.spin_rpm, 61);
  assert.equal(row.spin_dir, 1);
  assert.equal(row.event, "roll_begin");
});

test("parseLine rejects boot noise and short lines", () => {
  const columns = HEADER.split(",");
  assert.equal(parseLine("ets Jun  8 2016 00:22:57", columns), null);
  assert.equal(parseLine("40,0.12", columns), null);
  assert.equal(parseLine("", columns), null);
  assert.equal(parseLine("40,abc,0,1620,61,1,", columns), null);
});

test("tracker without an angle column integrates the calibrated speed", () => {
  const tracker = makeMagnetTracker({ rpmScale: 0.5 });
  const columns = HEADER.split(",");
  let state;
  for (let ms = 0; ms <= 1000; ms += 20) state = tracker(parseLine(`${ms},${(ms / 1000) * 3},0,1620,60,-1,`, columns).row);
  assert.ok(Math.abs(state.angleDeg - -180) < 1e-9, `angle ${state.angleDeg}`);   // 60 rpm x 0.5 for 1 s, reversed
  assert.ok(Math.abs(state.xMm - 3) < 1e-9);
  assert.equal(state.angleSource, "speed");
});

test("tracker with an encoder angle unwraps it and measures from the first sample", () => {
  const tracker = makeMagnetTracker();
  const columns = ["time_ms", "x_mm", "angle_deg"];
  let state;
  for (const [ms, a] of [[0, 350], [20, 10], [40, 30], [60, 200], [80, 20]]) state = tracker(parseLine(`${ms},5,${a}`, columns).row);
  assert.equal(state.angleDeg, 30);        // 350 -> 10 -> 30 -> 200 -> 20(+360): the short way each time
  assert.equal(state.xMm, 0);
  assert.equal(state.angleSource, "encoder");
});

test("the test stream is valid: header first, then rows that roll forward and come back", () => {
  const split = makeLineSplitter();
  const lines = split(fakeStreamText(0, 30000));
  let columns = null, state = null, far = 0;
  const tracker = makeMagnetTracker();
  for (const line of lines) {
    const parsed = parseLine(line, columns);
    assert.ok(parsed, `unparsable line: ${line}`);
    if (parsed.header) { columns = parsed.header; continue; }
    state = tracker(parsed.row);
    far = Math.max(far, state.xMm);
  }
  assert.ok(columns.includes("angle_deg"));
  assert.ok(far > 10, `stage travels forward (${far.toFixed(1)} mm)`);
  assert.ok(Math.abs(state.xMm) < 0.5 && Math.abs(state.angleDeg) < 5, "ends where it started");
  // asking for the stream in pieces gives the same text
  assert.equal(fakeStreamText(0, 1234) + fakeStreamText(1234, 30000), fakeStreamText(0, 30000));
});
