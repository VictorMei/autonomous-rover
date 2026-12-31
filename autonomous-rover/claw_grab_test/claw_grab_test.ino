// ============================================================
//  Claw grab test - NO gyro needed
//  Finds the cylinder in front of the rover, lines up on it using the
//  two front sensors, drives up, and grabs it with the claw.
//
//  Setup: cylinder 10-25 in in front of the rover (roughly ahead),
//         nothing else within TEST_RANGE. Laptop on USB, battery on.
//  Serial Monitor 115200. Press reset to run again.
// ============================================================
#include <Servo.h>

// ---------------- settings ----------------
const float TEST_RANGE   = 30.0;  // only things closer than this count as the cylinder
const float ALIGN_DIST   = 10.0;  // closer than this the sensors lose it: finish by counting pulses
const float CLAW_DIST    = 3.0;   // front-sensor distance to the cylinder when it's in the claw
const float CENTER_TOL   = 0.8;   // FrontL and FrontR must agree within this to be "centered"

const int CLAW_PIN        = 30;
const int CLAW_OPEN_DEG   = 60;
const int CLAW_CLOSED_DEG = 0;    // raise to 5-10 if the servo buzzes while holding

const int TURN_SPEED      = 160;  // spin power (lowest that still turns on your floor)
const int TURN_PULSE_MS   = 40;   // one small turn while searching
const int CENTER_PULSE_MS = 30;   // one tiny turn while centering
const int FWD_SPEED       = 135;  // forward power for the approach
const int FWD_PULSE_MS    = 150;  // one small forward move

// After grabbing: turn left and drag the cylinder this far
const float DRAG_IN       = 18.0; // a foot and a half
const int   TURN_90_MS    = 700;  // spin time for ~90 deg (no gyro): TUNE THIS
const bool  RELEASE_AFTER = true; // open the claw and back away at the end

// ---------------- motors (same as rover_course) ----------------
struct Motor { int en, in1, in2; bool reversed; };
Motor motors[4] = {
  {2,  7,  8,  true },   // M1 Front-Right
  {3,  9,  10, true },   // M2 Front-Left
  {4,  11, 12, false},   // M3 Back-Right
  {5,  13, 14, true }    // M4 Back-Left
};
int LEFT[2]  = {1, 3};
int RIGHT[2] = {0, 2};

// ---------------- front sensors ----------------
const int TRIG_FL = 22, ECHO_FL = 19;
const int TRIG_FR = 27, ECHO_FR = 25;

Servo claw;
float inPerPulse = 0;

// ============================================================
void setMotor(Motor &m, int s) {
  s = constrain(s, -255, 255);
  if (m.reversed) s = -s;
  digitalWrite(m.in1, s > 0);
  digitalWrite(m.in2, s < 0);
  analogWrite(m.en, abs(s));
}
void drive(int l, int r) {
  for (int i : LEFT)  setMotor(motors[i], l);
  for (int i : RIGHT) setMotor(motors[i], r);
}
void stopAll() { drive(0, 0); }

float readIn(int trig, int echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t = pulseIn(echo, HIGH, 8000UL);     // up to ~54 in
  float d = t / 148.1;
  return (t == 0 || d < 0.8) ? -1 : d;
}

float median3(int trig, int echo) {
  float a = readIn(trig, echo); delay(10);
  float b = readIn(trig, echo); delay(10);
  float c = readIn(trig, echo);
  if (a < 0 || b < 0 || c < 0) {
    float s = 0; int n = 0;
    if (a > 0) { s += a; n++; } if (b > 0) { s += b; n++; } if (c > 0) { s += c; n++; }
    return (n >= 2) ? s / n : -1;
  }
  return max(min(a, b), min(max(a, b), c));
}

void readFront(float &fl, float &fr) {
  fl = median3(TRIG_FL, ECHO_FL); delay(10);
  fr = median3(TRIG_FR, ECHO_FR);
}

float minValid(float a, float b) { if (a < 0) return b; if (b < 0) return a; return min(a, b); }

void turnPulse(int dir, int ms) {          // dir +1 = left, -1 = right
  if (dir > 0) drive(-TURN_SPEED, TURN_SPEED); else drive(TURN_SPEED, -TURN_SPEED);
  delay(ms);
  stopAll();
  delay(150);
}

void forwardPulse() {
  drive(FWD_SPEED, FWD_SPEED);
  delay(FWD_PULSE_MS);
  stopAll();
  delay(200);
}

void backUp(int ms) {
  drive(-FWD_SPEED, -FWD_SPEED);
  delay(ms);
  stopAll();
  delay(200);
}

// ------------------------------------------------------------
// 1) SEARCH: sweep right, then left, in small pulses until something
//    within TEST_RANGE shows up on either front sensor.
// ------------------------------------------------------------
bool search() {
  float fl, fr; readFront(fl, fr);
  if (minValid(fl, fr) > 0 && minValid(fl, fr) < TEST_RANGE) return true;   // already in view

  const int SIDE_PULSES = 18;                 // how far to look each way
  int dirs[3]  = {-1, 1, -1};                 // right, then all the way left, then back to start
  int count[3] = {SIDE_PULSES, SIDE_PULSES * 2, SIDE_PULSES};
  for (int s = 0; s < 3; s++) {
    for (int k = 0; k < count[s]; k++) {
      turnPulse(dirs[s], TURN_PULSE_MS);
      readFront(fl, fr);
      float d = minValid(fl, fr);
      if (d > 0 && d < TEST_RANGE) {
        Serial.print("found something at "); Serial.print(d, 1); Serial.println(" in");
        return true;
      }
    }
  }
  return false;
}

// ------------------------------------------------------------
// 2) CENTER: turn in tiny pulses until FrontL and FrontR read the same
// ------------------------------------------------------------
float center(float expectD) {
  for (int k = 0; k < 20; k++) {
    float fl, fr; readFront(fl, fr);
    bool seeL = fl > 0 && fl < expectD + 6;
    bool seeR = fr > 0 && fr < expectD + 6;
    if (!seeL && !seeR) { Serial.println("center: lost it"); return -1; }
    if (seeL && seeR) {
      expectD = (fl + fr) / 2;
      float diff = fl - fr;                   // >0: target nearer the right sensor
      Serial.print("  FrontL "); Serial.print(fl, 1); Serial.print("  FrontR "); Serial.println(fr, 1);
      if (abs(diff) <= CENTER_TOL) { Serial.println("  centered"); return expectD; }
      turnPulse(diff > 0 ? -1 : 1, abs(diff) > 3 ? CENTER_PULSE_MS * 2 : CENTER_PULSE_MS);
    } else {
      expectD = seeL ? fl : fr;
      Serial.print("  only "); Serial.print(seeL ? "FrontL" : "FrontR"); Serial.println(" sees it");
      turnPulse(seeL ? 1 : -1, CENTER_PULSE_MS * 2);
    }
  }
  float fl, fr; readFront(fl, fr);
  return minValid(fl, fr);
}

// ------------------------------------------------------------
// 3) APPROACH: center, pulse forward, repeat. Learns inches per pulse.
// ------------------------------------------------------------
float approachTo(float stopAt, float d) {
  for (int k = 0; k < 40 && d > stopAt; k++) {
    float before = d;
    forwardPulse();
    float fl, fr; readFront(fl, fr);
    float after = minValid(fl, fr);
    if (after > 0 && before - after > 0.2 && before - after < 4) {
      float m = before - after;
      inPerPulse = (inPerPulse > 0) ? 0.6 * inPerPulse + 0.4 * m : m;
    }
    if (after > 0 && abs(after - d) < 6) d = after;
    else if (inPerPulse > 0) d -= inPerPulse;
    Serial.print("  now "); Serial.print(d, 1); Serial.println(" in away");
    if (k % 3 == 2 && d > ALIGN_DIST) { float c = center(d); if (c > 0) d = c; }   // re-center every 3 pulses
  }
  return d;
}

// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.println("\nBOOT - claw grab test (no gyro)");
  for (auto &m : motors) { pinMode(m.en, OUTPUT); pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT); }
  stopAll();
  pinMode(TRIG_FL, OUTPUT); pinMode(ECHO_FL, INPUT);
  pinMode(TRIG_FR, OUTPUT); pinMode(ECHO_FR, INPUT);
  claw.attach(CLAW_PIN, 500, 2500);
  claw.write(CLAW_CLOSED_DEG);
  Serial.println("Starting in 3 s...");
  delay(3000);

  // 1) find it
  Serial.println("SEARCH");
  if (!search()) { Serial.println("Nothing found within TEST_RANGE. Move the cylinder closer and reset."); return; }

  // 2) line up
  Serial.println("CENTER");
  float fl, fr; readFront(fl, fr);
  float d = center(minValid(fl, fr));
  if (d < 0) { Serial.println("Lost the cylinder. Reset to try again."); return; }

  // 3) close in while the sensors can still see it
  Serial.println("APPROACH");
  d = approachTo(ALIGN_DIST, d);
  float c = center(d);
  if (c > 0) d = c;

  // 4) open the claw and go the last bit
  Serial.println("CLAW OPEN");
  claw.write(CLAW_OPEN_DEG);
  delay(600);
  d = approachTo(CLAW_DIST, d);
  if (d > CLAW_DIST && inPerPulse > 0.2) {
    int n = (int)((d - CLAW_DIST) / inPerPulse + 0.5);
    Serial.print("blind: "); Serial.print(n); Serial.print(" more pulses (");
    Serial.print(inPerPulse, 2); Serial.println(" in each)");
    for (int k = 0; k < n && k < 15; k++) forwardPulse();
  }

  // 5) grab and check
  Serial.println("CLAW CLOSE");
  claw.write(CLAW_CLOSED_DEG);
  delay(800);
  backUp(400);
  readFront(fl, fr);
  Serial.print("after backing up: FrontL "); Serial.print(fl, 1); Serial.print("  FrontR "); Serial.println(fr, 1);

  // 6) drag it: turn left ~90 deg, then pulse forward DRAG_IN inches
  Serial.println("DRAG: turning left");
  drive(-TURN_SPEED - 20, TURN_SPEED + 20);        // a bit more power: it's pushing the cylinder too
  delay(TURN_90_MS);
  stopAll();
  delay(300);
  float perPulse = (inPerPulse > 0.3) ? inPerPulse : 1.5;   // learned during the approach
  int n = (int)(DRAG_IN / perPulse + 0.5);
  Serial.print("DRAG: "); Serial.print(n); Serial.print(" pulses of ~");
  Serial.print(perPulse, 2); Serial.println(" in");
  for (int k = 0; k < n; k++) forwardPulse();

  // 7) let go
  if (RELEASE_AFTER) {
    Serial.println("RELEASE");
    claw.write(CLAW_OPEN_DEG);
    delay(600);
    backUp(600);
    claw.write(CLAW_CLOSED_DEG);
  }
  Serial.println("DONE");
}

void loop() {}
