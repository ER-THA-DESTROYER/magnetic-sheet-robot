# Motor log for the simulation: what to record on the Arduino

Goal: the simulation should run straight from the motor log, with no video tracking needed as input.
For that the log has to say, at every moment, where the magnet is and which way its pole points.
The log from 12/3 already has most of this. Three things are missing or unreliable, marked NEW below.

## 1. What to print (one line per sample)

Print one comma-separated line every 20 ms (50 lines per second) for the whole run, including the
parts where nothing moves.

| Column | Unit | What it is |
|---|---|---|
| `time_ms` | ms | `millis()` at the moment the line is printed |
| `x_mm` | mm | stage position along the travel direction (as in the 12/3 log) |
| `y_mm` | mm | second stage axis, if it moves (as in the 12/3 log); 0 if unused |
| `spin_cmd` | NEW, raw | the exact value sent to the rotation servo (`writeMicroseconds()` or `write()` value) |
| `spin_rpm` | rpm | your estimate of the rotation speed (as in the 12/3 log) |
| `spin_dir` | +1 / -1 / 0 | rotation direction, 0 when stopped |
| `event` | NEW, text | blank normally; a short word when something happens (see section 3) |

Example lines:

```
time_ms,x_mm,y_mm,spin_cmd,spin_rpm,spin_dir,event
0,0.00,0.00,1500,0.0,0,start
20,0.00,0.00,1500,0.0,0,
40,0.12,0.00,1620,61.0,1,roll_begin
60,0.24,0.00,1620,61.0,1,
```

Minimal Arduino code for the print (adapt the variable names to your sketch):

```cpp
unsigned long lastLog = 0;

void logLine(const char *event) {
  Serial.print(millis());      Serial.print(',');
  Serial.print(xMm, 2);        Serial.print(',');
  Serial.print(yMm, 2);        Serial.print(',');
  Serial.print(spinCmd);       Serial.print(',');   // value last sent to the rotation servo
  Serial.print(spinRpm, 1);    Serial.print(',');
  Serial.print(spinDir);       Serial.print(',');
  Serial.println(event);
}

void setup() {
  Serial.begin(115200);
  Serial.println("time_ms,x_mm,y_mm,spin_cmd,spin_rpm,spin_dir,event");
  logLine("start");
}

void loop() {
  // ... your motion code ...
  if (millis() - lastLog >= 20) {
    lastLog = millis();
    logLine("");
  }
}
```

Use 115200 baud. At 9600 baud, 50 lines per second can slow the motion loop down.

## 2. Rotation speed calibration (NEW, needed once per speed setting)

Why: in the 12/3 run the log said 61 rpm, but the video shows the magnet turning at about 39 rpm
(0.635 times the logged value). The rotation servo has no position feedback, so the logged rpm is
only an estimate. The simulation needs the real speed.

For every `spin_cmd` value you use in a run, in both directions:

1. Put a mark on the magnet holder that you can see from the side.
2. Run the servo at that command with the stage not moving.
3. Time 20 full turns with a stopwatch (or film it with a phone and count turns).
4. Write down: `spin_cmd`, direction, number of turns, seconds.

Send this as a small table. Example:

| spin_cmd | direction | turns | seconds |
|---|---|---|---|
| 1620 | +1 | 20 | 30.8 |
| 1380 | -1 | 20 | 31.4 |

If the servo speed changes with battery or supply voltage, redo this on the day of the run.

## 3. Events to mark (NEW)

Put a word in the `event` column on the line where each of these happens:

- `start`: first line after the Arduino boots or the run begins.
- `roll_begin`, `roll_end`: rotation starts or stops.
- `reverse`: rotation or travel direction changes.
- `reset`: the code resets its position to centre. In the 12/3 log the code assumed a 3.22 mm move
  at the reset but the carriage moved 2.45 mm, so please also check that the position after a
  reset is right, or avoid resets during a recorded run.
- `sync`: see section 5.

## 4. Starting state: write down once per run

The simulation needs to know how the run starts. A photo from the side plus these numbers is enough:

- Which face of the cube magnet is north, and which way north points at `start`
  (up, down, toward +x, toward -x).
- Which way +x is in the side view (left or right), and which way `spin_dir = +1` turns the magnet
  when seen from the camera side (clockwise or counter-clockwise).
- Where the robot sits at `start` relative to the magnet centre along x (mm, with sign).
- Which way the robot is lying: which end points toward +x, and which face is up. A mark on one
  end of the robot, visible in the photo, is the easiest way.

## 5. If you also film the run (only needed to check the simulation)

- At the start, with the camera already recording, do something sharp that is visible in the video
  and mark it in the log with `sync`. A single quick stage jog of 2 mm and back works.
- Put a ruler or any object of known length in the plane of the robot.
- Say the frame rate.

## 6. Measurements needed once (not per run)

- Robot length, width, thickness in mm, and how they were measured.
- Magnet: confirm it is the 19.05 mm (3/4 inch) cube.
- Distance from the centre of the magnet (the servo axis) up to the surface the robot sits on, in mm.
- What the robot sits on (material).
- How `x_mm` is computed in the code (steps per mm, or servo angle to mm), and whether it has been
  checked against a ruler.

## 7. How to save and send

- Arduino IDE Serial Monitor: turn the timestamp option off, select all, copy, paste into a text
  file. Or use any serial logger (PuTTY, CoolTerm, `screen -L`) that writes straight to a file.
- One file per run, named `YYYYMMDD_description_NN.csv`, for example `20261208_roll-forward_01.csv`.
  Use the same name for the video and the photo of the start.
- Do not edit the file. If a run goes wrong, send it anyway and say what happened.

## 8. Watching the simulation live on the website (optional)

The website can read this log straight from the Arduino while it runs and move the simulated magnet
the same way.

- If the rotation axis has an encoder, add a column `angle_deg` (magnet angle in degrees, 0 to 360 is
  fine) before `event`, and add `angle_deg` to the header line. Without it the page uses `spin_rpm`
  times a correction factor from the calibration in section 2.
- Use Chrome or Edge on the computer the Arduino is plugged into. Close the Arduino Serial Monitor.
- On the website, in the simulator, press "Connect Arduino (USB)", pick the port, then reset the
  Arduino so the header line is sent again.
- "Play test stream (no hardware)" shows what it looks like with made-up data.

## Checklist per run

- [ ] Log file with the header line and the 7 columns
- [ ] `start` and other events marked
- [ ] Photo of the starting state from the side
- [ ] Starting-state notes (section 4)
- [ ] Speed calibration table for the `spin_cmd` values used (section 2), if not sent already
- [ ] Video with `sync` and a ruler, if filmed
