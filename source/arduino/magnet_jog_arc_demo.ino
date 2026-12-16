// Magnet jig controller (Arduino Nano) - up / down / left / right driving
//
// Push the stick UP, DOWN, LEFT or RIGHT (it picks whichever direction you push most):
//   1. The plate quickly turns so the rail points that way (0 deg for left/right, +/-90 deg for up/down).
//   2. Then the rack slowly slides the magnet that way, and the cube spins so the robot rolls with it.
//      Push harder = faster slide and faster spin.
// Let go: everything stops where it is.
//
// Joystick button (press the stick down):
//   1 tap        = automatic run: RIGHT for AUTO_TURNS cube turns, pause, LEFT for AUTO_TURNS turns, stop.
//                  Each half acts exactly like holding the stick right (or left) at AUTO_PUSH:
//                  the plate turns to 0 deg, the rack slides and the cube spins at the matching speed.
//                  (It starts after DOUBLE_TAP_MS, once it is clear no second tap is coming.)
//   2 quick taps = stop everything and go back to the center (plate 0 deg, rack 0 mm), fast.
//   hold 1 s     = steering demo (start it from the center): the magnet drives straight for ARC_STRAIGHT_MS,
//                  then keeps driving while the plate turns, so the path bends into a long curve
//                  (about 100 deg of turn). It ends near the end of the rack (ARC_MAX_R).
//   During a run or the demo: tap or touch the stick to stop. It also stops at the end of the rack.
//
// Serial log (115200 baud): time_ms,x_mm,y_mm,spin_rpm,spin_dir,spin_cmd   (spin_cmd = pulse in us)
 
#include <Servo.h>
 
// ----- Pins -----
const int TURNTABLE_PIN = 9;
const int RACK_PIN      = 10;
const int SPIN_PIN      = 11;
const int JOY_X_PIN     = A0;
const int JOY_Y_PIN     = A1;
const int BUTTON_PIN    = 2;    // joystick button (SW)
 
// ----- Settings you might change -----
int   TURNTABLE_DIR = 1;      // set to -1 if the plate turns the wrong way
int   RACK_DIR      = 1;      // set to -1 if the rack moves the wrong way
int   SPIN_STOP     = 1487;   // pulse (us) where the spin servo stops: 1487 measured 12/8 (makes both directions the same speed); use 1500 if it creeps
float TURN_SPEED    = 180;    // degrees per second when the plate snaps to a new direction
float RACK_SPEED    = 3;      // mm per second at full stick (slow so the small robot keeps up)
float SPIN_MAX_RPM  = 30;     // cube speed at full push (rpm): about 15 rpm measured at half push on 12/8
int   SPIN_CW       = 1;      // 1 if a pulse above SPIN_STOP spins the cube clockwise (seen from above), -1 if not
float AUTO_PUSH     = 0.5;    // how hard a tap "pushes": 0.5 = half (rack 1.5 mm/s, cube about 15 rpm)
float AUTO_TURNS    = 2;      // cube turns each way in the automatic run
unsigned long AUTO_PAUSE_MS = 2000;   // stop between the two directions
unsigned long DOUBLE_TAP_MS = 400;    // two taps closer than this = go back to the center
float HOME_RACK_SPEED = 20;   // mm per second when going back to the center (fast)
unsigned long ARC_STRAIGHT_MS = 4000;  // steering demo: drive straight this long first (ms)
float ARC_SPEED     = 2.8;    // magnet speed along its path during the whole demo, mm/s (spin is matched: about 28 rpm)
float ARC_LEAN      = 37;     // while turning, how far the path leans off the rail (deg). Bigger = sharper curve,
                              // but above about 40 the cube can't roll the robot sideways and it gets dragged
int   ARC_DIR       = 1;      // 1 or -1: which way it curves
float ARC_MAX_R     = 44;     // demo ends when the rack gets here (mm); hard stop is 47
float ARC_SPIN_BOOST = 1.0;   // extra spin: 1.0 = matched to the magnet's speed, 1.2 = 20% more
int   ROLL_DIR      = 1;      // 1 or -1: flip if the robot rolls the wrong way
 
// ----- Fixed numbers from the CAD -----
const float MAX_RACK      = 45;    // mm each way (hard stop is 47)
const float MAX_TURN      = 135;   // degrees each way
const float PINION_RADIUS = 20;    // mm (1 radian of pinion = 20 mm of rack)
const int   DEADZONE      = 40;    // stick wiggle to ignore
 
Servo turntable, rack, spin;
 
float joyCenterX, joyCenterY;  // stick resting values, read at startup
float turnAngle = 0;           // plate angle now (degrees)
float rackPos = 0;             // rack position now (mm along the rail)
int   autoDir = 0;             // auto drive now: 1 = right, -1 = left, 0 = off
int   seqStep = 0;             // automatic run: 0 = off, 1 = right, 2 = pause, 3 = left
unsigned long stepStart = 0;   // when the current step began (ms)
bool  tapPending = false;      // one tap seen, waiting to see if a second one comes
bool  tapWasStop = false;      // that first tap stopped a run (so no new run starts after it)
unsigned long tapTime = 0;     // when that first tap was released
bool  arcOn = false;           // steering demo running (hold 1 s)
bool  arcTurning = false;      // demo has reached its turning part
unsigned long turnStart = 0;   // when the turning part began (ms)
unsigned long arcStart = 0;    // when the demo began (ms)
float arcR0 = 0, arcA0 = 0;    // rack position and plate angle when the demo began
bool  homing = false;          // true after a 1 s hold
 
unsigned long lastTime = 0, lastPrint = 0, pressStart = 0;
bool wasPressed = false, didHold = false;
char moveDir = '-';            // U, D, L, R or - (which way you're pushing)
 
 
// Turn a stick reading into -1 ... 1 (0 when inside the deadzone)
float readStick(int pin, float center) {
  float v = analogRead(pin) - center;
  if (abs(v) < DEADZONE) return 0;
  return constrain(v / 450.0, -1, 1);
}
 
// Send a 270 degree servo to an angle (0 to 270)
void moveServo(Servo &s, float angle) {
  angle = constrain(angle, 0, 270);
  s.writeMicroseconds(500 + angle / 270.0 * 2000);   // 500 us = 0 deg, 2500 us = 270 deg
}
 
// Move "now" toward "goal", but no more than "maxStep"
float stepToward(float now, float goal, float maxStep) {
  return now + constrain(goal - now, -maxStep, maxStep);
}
 
 
void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
 
  // Read where the stick rests (don't touch it while powering on)
  joyCenterX = analogRead(JOY_X_PIN);
  joyCenterY = analogRead(JOY_Y_PIN);
 
  // Start everything at home: servos at the middle, spin stopped
  turntable.attach(TURNTABLE_PIN);
  rack.attach(RACK_PIN);
  spin.attach(SPIN_PIN);
  moveServo(turntable, 135);
  moveServo(rack, 135);
  spin.writeMicroseconds(SPIN_STOP);
 
  Serial.println("time_ms,x_mm,y_mm,spin_rpm,spin_dir,spin_cmd");
}
 
 
void loop() {
  // Run 50 times a second
  if (millis() - lastTime < 20) return;
  float dt = (millis() - lastTime) / 1000.0;   // seconds since last run
  lastTime = millis();
 
  // ----- Button -----
  bool pressed = digitalRead(BUTTON_PIN) == LOW;
  if (pressed && !wasPressed) { pressStart = millis(); didHold = false; }
  if (pressed && !didHold && millis() - pressStart > 1000) {   // held 1 s: steering demo
    didHold = true; seqStep = 0; tapPending = false; homing = false;
    arcOn = true; arcTurning = false; arcStart = millis(); arcR0 = rackPos; arcA0 = turnAngle;
    Serial.println("# arc demo start (straight)");
  }
  if (!pressed && wasPressed && !didHold && millis() - pressStart > 30) {   // a tap
    if (tapPending && millis() - tapTime < DOUBLE_TAP_MS) {                 // second quick tap: go home fast
      tapPending = false; seqStep = 0; arcOn = false; homing = true;
      Serial.println("# reset to center");
    }
    else if (seqStep != 0 || arcOn) {                                       // tap while moving = stop
      seqStep = 0; arcOn = false; tapPending = true; tapWasStop = true; tapTime = millis();
      Serial.println("# stop");
    }
    else { tapPending = true; tapWasStop = false; tapTime = millis(); }     // first tap: wait for a second
  }
  if (tapPending && millis() - tapTime >= DOUBLE_TAP_MS) {                  // no second tap
    tapPending = false;
    if (!tapWasStop) { homing = false; seqStep = 1; stepStart = millis(); Serial.println("# auto right"); }
  }

  // ----- Automatic run: right N turns, pause, left N turns -----
  unsigned long runMs = AUTO_TURNS / (SPIN_MAX_RPM * AUTO_PUSH / 60.0) * 1000;   // time for N turns
  if (seqStep == 1 && millis() - stepStart >= runMs)        { seqStep = 2; stepStart = millis(); Serial.println("# auto pause"); }
  if (seqStep == 2 && millis() - stepStart >= AUTO_PAUSE_MS) { seqStep = 3; stepStart = millis(); Serial.println("# auto left"); }
  if (seqStep == 3 && millis() - stepStart >= runMs)        { seqStep = 0; Serial.println("# auto stop"); }
  if (arcOn && !arcTurning && millis() - arcStart >= ARC_STRAIGHT_MS) { arcTurning = true; turnStart = millis(); Serial.println("# arc demo turning"); }
  if (arcOn && millis() - arcStart >= 30000)                          { arcOn = false; Serial.println("# arc demo end (time)"); }
  autoDir = (seqStep == 1) ? 1 : (seqStep == 3) ? -1 : 0;
  wasPressed = pressed;
 
  // ----- Joystick -----
  float jx = -readStick(JOY_X_PIN, joyCenterX);
  float jy = readStick(JOY_Y_PIN, joyCenterY);   // minus: up on the stick = up on the plate
 
  float goalAngle = turnAngle;   // where the plate should point
  float push = 0;                // how hard we push along the chosen direction (0 ... 1)
  int   sign = 0;                // +1 / -1: which way along that direction
  moveDir = '-';
 
  if (jx != 0 || jy != 0) {                      // touching the stick cancels auto drive
    if (seqStep != 0 || arcOn) Serial.println("# stop");
    seqStep = 0; autoDir = 0; tapPending = false; arcOn = false;
  }
  if (autoDir != 0) jx = autoDir * AUTO_PUSH;    // auto drive = holding the stick left/right

  if (jx != 0 || jy != 0) {
    homing = false;                              // touching the stick cancels a reset
    if (abs(jx) >= abs(jy)) {                    // LEFT / RIGHT: rail along x (plate at 0 deg)
      goalAngle = 0;
      push = abs(jx);
      sign = (jx > 0) ? 1 : -1;
      moveDir = (jx > 0) ? 'R' : 'L';
    } else {                                     // UP / DOWN: rail along y (plate at +90 or -90 deg)
      goalAngle = (turnAngle >= 0) ? 90 : -90;   // whichever is closer, so it never swings far
      push = abs(jy);
      sign = (jy > 0) ? 1 : -1;
      if (goalAngle < 0) sign = -sign;           // at -90 deg the rail points the other way
      moveDir = (jy > 0) ? 'U' : 'D';
    }
  }
  if (homing) goalAngle = 0;
  int spinPulse = SPIN_STOP;

  if (arcOn) {
    // ----- Steering demo -----
    // Straight part: slide along the rail at ARC_SPEED.
    // Turning part: the path leans ARC_LEAN off the rail. Part of the speed slides the rack outward,
    // the rest swings the plate around (swing speed = rack position x turn rate). Keeping the lean
    // fixed bends the path into a long curve while the robot can still roll (it rolls along the rail).
    float lean = 0;
    if (arcTurning) lean = ARC_LEAN * min((millis() - turnStart) / 1500.0, 1.0);   // ease in over 1.5 s
    float leanRad = lean * PI / 180.0;
    float r = rackPos; if (r < 1) r = 1;                                            // avoid dividing by 0
    rackPos   += ARC_SPEED * cos(leanRad) * dt;                                     // slide outward
    turnAngle += ARC_DIR * (ARC_SPEED * sin(leanRad) / r) * 180.0 / PI * dt;        // swing the plate
    turnAngle  = constrain(turnAngle, -MAX_TURN, MAX_TURN);
    float spinPush = constrain(ARC_SPEED / RACK_SPEED * ARC_SPIN_BOOST, 0.0, 1.0);   // same spin-to-slide ratio as driving
    if (rackPos < ARC_MAX_R) spinPulse = SPIN_STOP + ROLL_DIR * spinPush * 400;    // roll forward
    else { arcOn = false; Serial.println("# arc demo end (end of rack)"); }
  } else {
 
  // 1) Turn the plate quickly toward the chosen direction
  turnAngle = stepToward(turnAngle, goalAngle, TURN_SPEED * dt);
  turnAngle = constrain(turnAngle, -MAX_TURN, MAX_TURN);
  bool aligned = abs(turnAngle - goalAngle) < 1.0;
 
  // 2) Once lined up, slide the rack slowly (and spin the cube so the robot rolls along)
  if (homing) {
    rackPos = stepToward(rackPos, 0, HOME_RACK_SPEED * dt);   // fast return to the center
    if (rackPos == 0 && aligned) homing = false;
  } else if (aligned && push > 0) {
    rackPos += sign * push * RACK_SPEED * dt;
    rackPos = constrain(rackPos, -MAX_RACK, MAX_RACK);
    if (abs(rackPos) < MAX_RACK)                 // don't spin once the rack is at its end
      spinPulse = SPIN_STOP + ROLL_DIR * sign * push * 400;   // 1100 to 1900 us
    else if (autoDir != 0) {                     // auto drive reached the end: stop
      autoDir = 0; seqStep = 0;
      Serial.println("# auto stop (end of rack)");
    }
  }
  }
 
  // Send to the servos (135 deg = middle of each servo)
  moveServo(turntable, 135 + TURNTABLE_DIR * turnAngle);
  moveServo(rack, 135 + RACK_DIR * (rackPos / PINION_RADIUS) * 180 / PI);
  spin.writeMicroseconds(spinPulse);
 
  // ----- Print a log line 10 times a second -----
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    float rad = turnAngle * PI / 180;
    float spinRPM = (spinPulse - SPIN_STOP) / 400.0 * SPIN_MAX_RPM * SPIN_CW;   // + = CW, - = CCW
    Serial.print(millis());                 Serial.print(",");
    Serial.print(rackPos * cos(rad));       Serial.print(",");
    Serial.print(rackPos * sin(rad));       Serial.print(",");
    Serial.print(abs(spinRPM));             Serial.print(",");
    Serial.print(spinRPM > 0 ? 1 : spinRPM < 0 ? -1 : 0);   Serial.print(",");   // 1 = CW, -1 = CCW, 0 = stop
    Serial.println(spinPulse);
  }
}