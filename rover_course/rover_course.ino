// ============================================================================
//  ENGR 96A Autonomous Rover - competition run (1st place, Fall 2026)
//
//  Mission:
//    1. Straightaway: drive the 13 ft lane, sidestepping obstacles on 4 lines
//    2. Search area: drive to the center, sweep with the front sensors, find the cylinder
//    3. Approach + grab: center on the cylinder in small pulses, close the claw
//    4. Delivery: carry it to the drop zone (measured off the walls) and release
//    Logs pose + all 6 sensors to SD (if present) and Serial for mapping.
//
//  COURSE COORDINATES (inches)  -- use these for the drop zone at 3:00 PM
//
//          y=69 +-----------+
//               |  SEARCH   |
//          y=45 |   AREA    +-------------------------------------------+
//               |           |    :        :        :                    |
//               |           |    :        :        :         [START]    |  y
//               |           |    :        :        :          (24,22.5) |  ^
//          y=0  |           +-------------------------------------------+  |
//               |           |   x=156   x=120    x=84   x=48           x=0 |
//         y=-24 +-----------+                                    x <-------+
//             x=201       x=156
//
//    x = distance from the START-end wall, toward the search area
//    y = distance from the RIGHT wall of the straightaway (rover facing the search area)
//    heading 0 = facing the search area (+x), positive heading = turned LEFT
//    Obstacle lines (dotted) at x = 48, 84, 120, 156
//
//  Serial Monitor: 115200. Runs by itself after power-up (no laptop needed).
// ============================================================================
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#define USE_SERVO_LIB 1
#if USE_SERVO_LIB
#include <Servo.h>
#endif

// ======================= SETTINGS YOU WILL TUNE ===========================
// Drop zone center: hardcode the location given at 3:00 PM (course coordinates above)
// DROP ZONE: measure on the course with a tape measure, to the CENTER of the drop circle:
//   DROP_FROM_FAR_WALL  = from the search area's FAR wall (the one straight ahead as you drive in)
//   DROP_FROM_LEFT_WALL = from the search area's LEFT wall (on your left as you drive in)
const float DROP_FROM_FAR_WALL  = 23.0;
const float DROP_FROM_LEFT_WALL = 37.0;
float DROP_X = 201.0 - DROP_FROM_FAR_WALL;    // (course coordinates, worked out from the above)
float DROP_Y = 69.0 - DROP_FROM_LEFT_WALL;
const float GOTO_STOP = 7.0;
const float CARRY_IGNORE = 9.0;   // while carrying: front readings this close are our own cylinder/claw
const float CARRY_STOP   = 12.0;  // while carrying: stop if a wall is closer than this    // goTo stops if EITHER front sensor sees something this close
const float DIST_SCALE = 1.0;   // if goTo stops SHORT, raise this (e.g. 1.3 = it was only going ~75% of the way)
const bool HAVE_CLAW        = true;   // true once the claw servo is mounted and wired
const bool GO_TO_DROP_ZONE  = true;   // drive to the drop zone after securing the target
const bool TEST_TARGET_ONLY = false;  // TEST MODE: skip the straightaway; find + approach the
                                      // closest object within TEST_RANGE of where the rover sits
const bool START_IN_SEARCH = false;  // PRACTICE: skip the straightaway. Place the rover in the
                                      // MIDDLE of the search area facing the far wall (as if it just
                                      // drove in): center ~22 in from the far wall, centered left-right
                                      // in line with the straightaway. Then it scans, grabs, drops.
const float TEST_RANGE      = 30.0;   // test mode: only things closer than this count as the target
// TARGET ZONE: the 4-box area where the cylinder can be (course coordinates, inches).
// At the competition it's always on the RIGHT side of the search area.
const float TZ_X0 = 156.0, TZ_X1 = 201.0;   // from the search-area entrance to its far wall
const float TZ_Y0 = -24.0, TZ_Y1 = 22.5;    // right edge of the search area to the middle of the lane
const unsigned long SEARCH_TIME_MS = 240000;
const float WALL_END_WINDOW = 18.0;
const float SEARCH_MID_X = 178.5;     // drive here (middle of the 45 in deep search area) before the first sweep  // only trust 'lane walls ended' within this many inches of the entrance // keep searching up to 4 minutes
const float BLOB_JUMP       = 4.0;    // a cylinder edge = distance jumps by at least this much
const float BLOB_MAX_DEG    = 45.0;   // a cylinder looks at most this wide during the scan (walls look wider)

// Claw / approach (inches are FRONT SENSOR readings)
const float ALIGN_DIST  = 10.0;   // inside this, the sensors lose the cylinder: finish by distance
const float APPROACH_STEP = 4.0;  // forward step size while closing in
const int   LOOK_PULSE_MS = 45;   // turning pulse length while looking (shorter = finer)
const int   CENTER_PULSE_MS = 40; // tiny turn used to center on the target (longer because turns are slower now)
const int   FWD_PULSE_MS  = 180;  // tiny forward move during the approach (longer because speed is lower)
const float CLAW_DIST   = 3.0;    // front-sensor reading when the cylinder sits inside the claw (measure once built)
const float CLAW_TOL    = 1.5;    // how far past CLAW_DIST still counts as in the claw
const float CLAW_AIM_RIGHT_IN = 1.0;  // claw grabs LEFT of the cylinder -> raise (1.5, 2); grabs RIGHT -> lower / negative
const float CENTER_TOL  = 0.8;    // FrontL and FrontR must agree within this to count as centered
const int   FINAL_SPEED = 115;    // PWM for the approach pulses (slow = precise)
const int   CLAW_PIN        = 30; // claw servo signal pin (servo powered from its own 5-6 V regulator)
const int   CLAW_OPEN_DEG   = 60;  // open
const int   CLAW_CLOSED_DEG = 0;   // closed: if it BUZZES while holding the cylinder, raise to 5-10
const int   CLAW_MOVE_MS    = 600;

// Speeds (PWM 0-255)
const int CRUISE      = 115;   // straightaway speed (slower = straighter, more reaction time)
const int SLOW        = 115;   // drive to search spots / drop zone, backing up
const int TURN_SPEED  = 170;   // max spin speed (lower = less overshoot)
const int TURN_MIN    = 145;   // lowest spin speed that still turns on the floor (raise if turns stall)

// Behaviour distances (inches)
const float OBST_STOP     = 11.7;   // stop when an obstacle is this close to the front sensors (earlier = more room)
const float OBST_CLEAR    = 18.0;   // lane counts as clear if nothing closer than this (must be > OBST_STOP)
const float ROVER_HALF_W  = 6.4;    // half the rover's width INCLUDING wheels (measure: full width / 2)
const float WALL_GAP      = 3.5;    // never sidestep closer than this to a side wall (rover side to wall)
const float SIDE_SAFE     = 2.5; 
const float SIDE_MIN_VALID = 5.5;  // side/back readings below this are the rover seeing itself - ignored  // side readings below this are the rover seeing itself - ignored   // straightaway: if a side sensor reads closer than this, steer away from that wall
const float COAST_IN      = 1.0;    // how far it rolls after stopping a sidestep
const float STEP_COAST    = 0.3;    // roll-on after a small step (they're slow, so very little)
const int   STEP_SPEED    = 135;    // PWM for small steps: enough to break free every time
const float SENSOR_SPAN   = 8.5;    // distance between FrontL and FrontR (and BackL/BackR), inches
const float STEP_IN       = 4.0;    // sideways step size when going around an obstacle
const int   MAX_STEPS     = 15;
const float WHEEL_MARGIN  = 2.5;    // extra room past the wheels when squeezing past an obstacle
const float X_SEARCH_ENTRY = 170.0; // straightaway is done once rover center passes this

// Gyro
const int   GYRO_SIGN = 1;      // same value that worked in the troubleshoot sketch
// MIRROR FIX: on the new chassis the rover drives straight fine but turns the OPPOSITE way
// to what the code asks (it sweeps LEFT when told to sweep right). That happens when the
// left/right motor groups AND the gyro sign are both flipped. true flips both back.
// If it now sweeps the wrong way again, set this back to false.
const bool  SWAP_SIDES = false;  // <-- if the startup check turns LEFT, set this to true
const bool  DIRECTION_CHECK = true;   // at startup: turn RIGHT 30 deg and back, so you can see which way it turns
const int   GYRO_DIR = SWAP_SIDES ? -GYRO_SIGN : GYRO_SIGN;
const float KP_HEADING = 5.0;   // heading-hold strength
const float K_LANE     = 1.5;   // deg of heading per inch of lane error (lane keeping)
const float LEFT_SCALE  = 0.95;  // DRIFT TRIM: rover drifts RIGHT -> left side is stronger, so scale it down.
const float RIGHT_SCALE = 1.00;  //   Still drifts right: lower LEFT_SCALE (0.90). Now drifts left: raise it (0.97).
// SPIN TRIM: when turning in place, the side running BACKWARD is scaled by this.
//   Left turns drift BACKWARD -> lower SPIN_LEFT_BACK_SCALE (0.80). Drift FORWARD -> raise it.
//   Same idea for right turns with SPIN_RIGHT_BACK_SCALE.
const float SPIN_LEFT_BACK_SCALE  = 0.85;
const float SPIN_RIGHT_BACK_SCALE = 1.00;
const float TURN_EARLY = 12.0;  // stop spinning this many degrees early (coasting). Raise if it overshoots

// Speed estimate (inches/second at CRUISE). Measured automatically in the clear first 4 ft.
float IPS = 12.0;

// Sensor mounting, measured from the CENTER of the rover (inches).
// x = forward, y = left. MEASURE THESE ON YOUR ROVER.
const float FRONT_X  = 6.95;  // front sensors are this far ahead of center
const float FRONT_LY = 4.25;  // FrontL is this far left of center
const float FRONT_RY = -4.25; // FrontR is this far right of center (negative)
const float BACK_X   = -6.95; // back sensors are this far behind center (negative)
const float SIDE_Y   = 4.25;  // side sensors are this far left/right of center
const float SIDE_X   = 0.0;   // side sensors are this far AHEAD of center (negative if behind)

// ======================= COURSE GEOMETRY (from the handout) ===============
const float COURSE_W   = 45.0;   // straightaway inside width (set to your practice lane's real width when testing)
const float Y_MIN = ROVER_HALF_W + WALL_GAP;              // lowest allowed lane (rover center)
const float Y_MAX = COURSE_W - ROVER_HALF_W - WALL_GAP;   // highest allowed lane
const float STRAIGHT_L = 156.0;  // 13 ft
const float SEARCH_X1  = 201.0;  // far wall of search area (156 + 45)
const float SEARCH_Y0  = -24.0;  // search area is 93 in tall, centered on the straightaway
const float SEARCH_Y1  = 69.0;
const float LINES[4]   = {48.0, 84.0, 120.0, 156.0};

// ======================= PINS ==============================================
struct Motor { int en, in1, in2; bool reversed; };
Motor motors[4] = {
  {2,  7,  8,  true },   // M1 Front-Right
  {3,  9,  10, true },   // M2 Front-Left
  {4,  11, 12, false},   // M3 Back-Right
  {5,  13, 14, true }    // M4 Back-Left
};
int LEFT[2]  = {1, 3};
int RIGHT[2] = {0, 2};
// (swapped at startup if SWAP_SIDES is true)

const int NUM_S = 6;
enum { BACK_L = 0, LEFT_S = 1, FRONT_L = 2, BACK_R = 3, FRONT_R = 4, RIGHT_S = 5 };
const int TRIG[NUM_S] = {16, 18, 22, 24, 27, 29};
const int ECHO[NUM_S] = {15, 17, 19, 23, 25, 28};
const char* SNAME[NUM_S] = {"BackL", "Left", "FrontL", "BackR", "FrontR", "Right"};

const uint8_t MPU = 0x68;   // SDA 20, SCL 21
const int SD_CS = 53;       // SD module: CS 53, MOSI 51, MISO 50, SCK 52

// ======================= STATE =============================================
float x = 24.0, y = 22.5, heading = 0;   // rover pose (center), course coords
float gzBias = 0;
unsigned long lastPoseUs = 0;
int curL = 0, curR = 0;                  // last motor commands
float lastIn[NUM_S] = {-1, -1, -1, -1, -1, -1};
float laneY = 22.5;
float holdH = 0;                         // heading to hold during forward pulses (approach)

bool sdOK = false;
File logFile;
unsigned long lastLog = 0, lastFlush = 0, runStart = 0;

struct Obst { float x, y; int n; };
Obst obst[10]; int nObst = 0;
struct Obj { float x, y; int n; };
struct Look { float bearing, dist; bool ok; };   // result of looking for the target (defined up here for the Arduino IDE)
Obj objs[4]; int nObjs = 0;
int targetIdx = -1;

// ============================================================================
//  Small helpers
// ============================================================================
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
float rad(float d) { return d * PI / 180.0; }

// ---------- logging: everything goes to Serial and (if present) the SD card ----------
template <typename T> void lp(T v) { Serial.print(v); if (sdOK) logFile.print(v); }
void lpf(float v) { Serial.print(v, 1); if (sdOK) logFile.print(v, 1); }
void lend() {
  Serial.println();
  if (sdOK) {
    logFile.println();
    if (millis() - lastFlush > 1000) { logFile.flush(); lastFlush = millis(); }
  }
}

void logStr(const String &s) { lp(s.c_str()); lend(); }

// Pose row for MATLAB: P,t_ms,x,y,heading,BackL,Left,FrontL,BackR,FrontR,Right  (inches, deg)
// (printed piece by piece, no String, so memory doesn't fragment on long runs)
void logPose() {
  lp("P,"); lp(millis() - runStart);
  lp(","); lpf(x); lp(","); lpf(y); lp(","); lpf(heading);
  for (int i = 0; i < NUM_S; i++) { lp(","); lpf(lastIn[i]); }
  lend();
  lastLog = millis();
}

void logEvent(const char* tag, float a, float b) {
  logStr(String(tag) + "," + String(a, 1) + "," + String(b, 1));
}

// ============================================================================
//  Motors
// ============================================================================
void setMotor(Motor &m, int s) {
  s = constrain(s, -255, 255);
  if (m.reversed) s = -s;
  digitalWrite(m.in1, s > 0);
  digitalWrite(m.in2, s < 0);
  analogWrite(m.en, abs(s));
}

void drive(int l, int r) {
  l = constrain(l, -255, 255); r = constrain(r, -255, 255);
  curL = l; curR = r;                              // (untrimmed, for dead reckoning)
  int lt = l, rt = r;
  if ((l > 0 && r > 0) || (l < 0 && r < 0)) {     // drift trim only when driving, not when spinning
    lt = (int)(l * LEFT_SCALE); rt = (int)(r * RIGHT_SCALE);
  } else if (l < 0 && r > 0) {                     // spinning LEFT: left side runs backward
    lt = (int)(l * SPIN_LEFT_BACK_SCALE);          //   weaker backward push = no backward drift
  } else if (l > 0 && r < 0) {                     // spinning RIGHT: right side runs backward
    rt = (int)(r * SPIN_RIGHT_BACK_SCALE);
  }
  for (int i : LEFT)  setMotor(motors[i], lt);
  for (int i : RIGHT) setMotor(motors[i], rt);
}

void stopAll() { drive(0, 0); }

// ============================================================================
//  MPU-6050 + pose (gyro heading + dead reckoning)
// ============================================================================
int16_t mpuRead16(uint8_t reg) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)2);
  return (Wire.read() << 8) | Wire.read();
}

bool mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission();
  delay(100);
  float sum = 0;
  for (int i = 0; i < 500; i++) { sum += mpuRead16(0x47) / 131.0; delay(3); }
  gzBias = sum / 500;
  return true;
}

// Call often. Integrates heading, and moves x,y by the estimated forward speed.
void updatePose() {
  unsigned long now = micros();
  float dt = (now - lastPoseUs) / 1e6;
  lastPoseUs = now;
  if (dt <= 0 || dt > 0.2) return;
  float gz = GYRO_DIR * (mpuRead16(0x47) / 131.0 - gzBias);
  float hMid = heading + gz * dt / 2;
  heading = wrap180(heading + gz * dt);
  float fwd = (curL + curR) / 2.0;             // spinning in place -> ~0
  float v = (abs(fwd) < 60) ? 0 : IPS * fwd / CRUISE;
  x += v * dt * cos(rad(hMid));
  y += v * dt * sin(rad(hMid));
}

void waitUpdating(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { updatePose(); delay(4); }
}

void rampDrive(int l, int r) {
  for (int k = 1; k <= 10; k++) { drive(l * k / 10, r * k / 10); waitUpdating(20); }
}

// One step of driving forward while holding a heading (call in a loop)
void driveHeadingStep(float targetH, int spd) {
  float err = wrap180(targetH - heading);       // + means we need to turn left
  int corr = (int)(KP_HEADING * err);
  corr = constrain(corr, -80, 80);
  drive(spd - corr, spd + corr);
}

// Spin in place to an ABSOLUTE heading (0 = facing search area, +90 = facing left wall)
void turnTo(float target) {
  float err = wrap180(target - heading);
  if (abs(err) > 10) logStr(String("E,TURN ") + (err > 0 ? "LEFT " : "RIGHT ") + String(abs(err), 0) + " deg");
  if (abs(err) > 30) rampDrive(err > 0 ? -TURN_MIN : TURN_MIN, err > 0 ? TURN_MIN : -TURN_MIN);
  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    updatePose();
    err = wrap180(target - heading);
    if (abs(err) < TURN_EARLY) break;
    int s = constrain((int)(TURN_MIN + 1.0 * abs(err)), TURN_MIN, TURN_SPEED);   // slows down as it gets close
    if (err > 0) drive(-s, s); else drive(s, -s);
    delay(4);
  }
  stopAll();
  waitUpdating(300);                            // keep integrating while it coasts
  // small correction nudges
  for (int k = 0; k < 6; k++) {                    // more, finer corrections
    err = wrap180(target - heading);
    if (abs(err) < 2) break;
    if (err > 0) drive(-TURN_MIN, TURN_MIN); else drive(TURN_MIN, -TURN_MIN);
    waitUpdating(constrain((int)(abs(err) * 6), 40, 150));
    stopAll();
    waitUpdating(250);
  }
}

// ============================================================================
//  Ultrasonic sensors (inches, -1 = no echo)
// ============================================================================
float readIn(int i, float maxIn) {
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long t = pulseIn(ECHO[i], HIGH, (unsigned long)(maxIn * 148.1));
  float d = t / 148.1;                          // us -> inches (round trip)
  float r = (t == 0 || d < 0.8) ? -1 : d;
  lastIn[i] = r;
  return r;
}

float minValid(float a, float b) {
  if (a < 0) return b;
  if (b < 0) return a;
  return min(a, b);
}

// Distance to the start wall from the back sensors (average if they agree)
float readBack(float maxIn) {
  float bl = readIn(BACK_L, maxIn); delay(30);
  float br = readIn(BACK_R, maxIn);
  if (bl > 0 && bl < 5.5) bl = -1;                 // the rover seeing itself (wires, battery...)
  if (br > 0 && br < 5.5) br = -1;
  if (bl > 0 && br > 0 && abs(bl - br) < 3) return (bl + br) / 2;
  return minValid(bl, br);
}

// World position of a sensor reading: sensor at (ox, oy) on the rover, pointing at angle (rover heading + dirDeg)
void sensorPoint(float ox, float oy, float dirDeg, float d, float &px, float &py) {
  float h = rad(heading);
  float sx = x + ox * cos(h) - oy * sin(h);
  float sy = y + ox * sin(h) + oy * cos(h);
  float a = rad(heading + dirDeg);
  px = sx + d * cos(a);
  py = sy + d * sin(a);
}

// ============================================================================
//  Obstacle bookkeeping (for the map table)
// ============================================================================
void recordObstacle(float ox, float oy) {
  // obstacles only sit on the 4 dotted lines inside the straightaway
  int best = -1; float bestD = 99;
  for (int i = 0; i < 4; i++) { float d = abs(ox - LINES[i]); if (d < bestD) { bestD = d; best = i; } }
  if (best < 0 || bestD > 9 || oy < 0 || oy > COURSE_W) return;
  float lx = LINES[best];
  for (int i = 0; i < nObst; i++) {
    if (obst[i].x == lx && abs(obst[i].y - oy) < 8) {
      obst[i].y = (obst[i].y * obst[i].n + oy) / (obst[i].n + 1);
      obst[i].n++;
      return;
    }
  }
  if (nObst < 10) {
    obst[nObst++] = {lx, oy, 1};
    logEvent("O", lx, oy);
  }
}

// Obstacle seen by the front sensors (rover facing ~0)
void recordFrontHits(float fl, float fr) {
  float px, py;
  if (fl > 0 && fl < 24) { sensorPoint(FRONT_X, FRONT_LY, 0, fl, px, py); recordObstacle(px + 0.75, py); }
  if (fr > 0 && fr < 24) { sensorPoint(FRONT_X, FRONT_RY, 0, fr, px, py); recordObstacle(px + 0.75, py); }
}

// ============================================================================
//  Position fixes from walls (keeps dead reckoning honest)
// ============================================================================
int fixPhase = 0;
float ipsRefB = -1; unsigned long ipsRefT = 0;   // speed learning from the back sensors
int closeL = 0, closeR = 0; // consecutive too-close-to-wall checks
int openCount = 0;        // how many side-sensor checks in a row saw NO lane walls (= we're in the search area)

void sensorFix() {
  if (abs(heading) > 12) return;                // only trust wall math when facing ~forward
  float c = cos(rad(heading));
  if (fixPhase == 0) {
    // ---- y from side walls ----
    float l = readIn(LEFT_S, 50); delay(6);
    float r = readIn(RIGHT_S, 50);
    updatePose();
    // Readings under SIDE_MIN_VALID are the sensor seeing the rover itself (wheel, wire, claw),
    // not a wall: the log showed the Right sensor flicking to 1-4 in between normal ~24 in readings.
    if (l > 0 && l < SIDE_MIN_VALID) l = -1;
    if (r > 0 && r < SIDE_MIN_VALID) r = -1;
    float yR = (r > 0) ? (r + SIDE_Y) * c : -99;               // distance from right wall
    float yL = (l > 0) ? COURSE_W - (l + SIDE_Y) * c : -99;
    bool okR = (r > 0 && abs(yR - y) < 5);
    bool okL = (l > 0 && abs(yL - y) < 5);
    if (okR && okL)      y = 0.5 * y + 0.5 * (yR + yL) / 2;
    else if (okR)        y = 0.6 * y + 0.4 * yR;
    else if (okL)        y = 0.6 * y + 0.4 * yL;
    // a side reading much shorter than the wall = obstacle beside us
    float px, py;
    if (r > 0 && yR < y - 5) { sensorPoint(SIDE_X, -SIDE_Y, -90, r, px, py); recordObstacle(px, py - 4); }
    // In the search area the lane walls end and both sides open up (much farther or no echo)
    bool openL = (l < 0) || (l + SIDE_Y > (COURSE_W - y) + 8);
    bool openR = (r < 0) || (r + SIDE_Y > y + 8);
    // Both sides open = search area. Once the position estimate says we're at the entrance,
    // one open side is enough (in case one side sensor is unreliable).
    if (openL && openR) openCount++;                    // both lane walls gone
    else openCount = max(0, openCount - 1);             // one blocked reading doesn't wipe the count
    // SAFETY: too close to a side wall -> move the lane away from it right now
    float sideGapL = (l > 0) ? l + SIDE_Y - ROVER_HALF_W : 99;   // rover side to left wall
    float sideGapR = (r > 0) ? r + SIDE_Y - ROVER_HALF_W : 99;   // rover side to right wall
    // need 2 checks in a row before reacting, so one bad echo can't push the rover across the lane
    closeL = (sideGapL < SIDE_SAFE) ? closeL + 1 : 0;
    closeR = (sideGapR < SIDE_SAFE) ? closeR + 1 : 0;
    if (closeL >= 2) { laneY = min(laneY, y - 2); logStr("E,too close to LEFT wall - steering right"); }
    if (closeR >= 2) { laneY = max(laneY, y + 2); logStr("E,too close to RIGHT wall - steering left"); }
    if (l > 0 && yL > y + 5) { sensorPoint(SIDE_X,  SIDE_Y,  90, l, px, py); recordObstacle(px, py + 4); }
  } else {
    // ---- x from the start wall behind us ----
    float bl = readIn(BACK_L, 120); delay(6);
    float br = readIn(BACK_R, 120);
    updatePose();
    if (bl > 0 && bl < 5.5) bl = -1;               // the rover seeing itself
    if (br > 0 && br < 5.5) br = -1;
    if (bl > 0 && br > 0 && abs(bl - br) < 3) {
      float b = (bl + br) / 2 * c;
      float xb = b - BACK_X;
      if (xb > x - 3 && xb < x + 15) x = 0.4 * x + 0.6 * xb;   // never pull x BACK: passed obstacles behind us read short
      // learn the true cruise speed from how fast the start wall falls behind
      unsigned long now = millis();
      if (ipsRefB < 0 || b < ipsRefB) { ipsRefB = b; ipsRefT = now; }     // (re)start the measurement
      else if (now - ipsRefT > 1000) {
        float v = (b - ipsRefB) / ((now - ipsRefT) / 1000.0);
        if (v > 2 && v < 40 && abs(curL - curR) < 60) {
          IPS = 0.6 * IPS + 0.4 * v;
          logStr("E,speed check: " + String(v, 1) + " in/s -> IPS " + String(IPS, 1));
        }
        ipsRefB = b; ipsRefT = now;
      }
    } else ipsRefB = -1;
  }
  fixPhase ^= 1;
}

// x from the far wall of the search area when the lane ahead is clear
void frontWallFix(float fl, float fr) {
  if (x < 100 || abs(heading) > 8 || fl < 0 || fr < 0 || abs(fl - fr) > 3) return;
  float xf = SEARCH_X1 - FRONT_X - (fl + fr) / 2 * cos(rad(heading));
  if (abs(xf - x) < 12) x = 0.5 * x + 0.5 * xf;
}

// ============================================================================
//  Straightaway
// ============================================================================
// ---------------------------------------------------------------------------
//  Obstacle avoidance in SMALL STEPS:
//    turn 90 toward the chosen side -> move STEP_IN inches -> turn back -> look again.
//    Repeat until both front sensors are clear. If the wall gets too close on that
//    side, switch to the other side.
// ---------------------------------------------------------------------------

// Room (inches) between the rover's side and the wall on side dir (+1 left, -1 right), from the side sensor.
// Returns 99 if the side sensor can't see a wall.
float roomOnSide(int dir) {
  float d = readIn(dir > 0 ? LEFT_S : RIGHT_S, 50);
  if (d < 0) return 99;
  return (d + SIDE_Y) - ROVER_HALF_W;
}

// Median of 3 readings (throws away one bad echo)
float readMedian(int i, float maxIn) {
  float a = readIn(i, maxIn); delay(8);
  float b = readIn(i, maxIn); delay(8);
  float c = readIn(i, maxIn);
  if (a < 0 || b < 0 || c < 0) {                 // if any failed, use the valid ones
    float s = 0; int n = 0;
    if (a > 0) { s += a; n++; } if (b > 0) { s += b; n++; } if (c > 0) { s += c; n++; }
    return (n >= 2) ? s / n : -1;
  }
  return max(min(a, b), min(max(a, b), c));
}

// Distance from the front sensors to the wall we are facing. Both sensors must agree
// (which also means we're square to the wall); otherwise -1.
float frontWall(bool careful) {
  float fl = careful ? readMedian(FRONT_L, 50) : readIn(FRONT_L, 50);
  delay(6);
  float fr = careful ? readMedian(FRONT_R, 50) : readIn(FRONT_R, 50);
  if (fl > 0 && fr > 0 && abs(fl - fr) < 3) return (fl + fr) / 2;
  return -1;
}

// Facing a wall straight on, FrontL and FrontR read the same. If they differ, the rover is
// crooked: correct the gyro heading from the difference and turn again to square up.
void squareToWall(float wallHeading) {
  for (int k = 0; k < 2; k++) {
    float fl = readMedian(FRONT_L, 50); delay(6);
    float fr = readMedian(FRONT_R, 50);
    if (fl < 0 || fr < 0) return;
    float s = (fl - fr) / SENSOR_SPAN;
    if (abs(s) > 0.34) return;                     // > 20 deg: probably not looking at a flat wall
    float delta = asin(s) * 180 / PI;              // + means we're rotated left of square
    heading = wrap180(wallHeading + delta);
    if (abs(delta) < 3) return;
    turnTo(wallHeading);
  }
}

// One small sideways move of 'step' inches, measured against the side wall we turn to face.
void sideStep(int dir, float step) {
  turnTo(dir * 90);
  waitUpdating(150);
  squareToWall(dir * 90);                          // fix heading using the wall, re-turn if crooked
  float w0 = frontWall(true);                      // careful starting measurement
  float target = (w0 > 0) ? w0 - step : -1;
  logStr("E,  wall " + String(w0, 1) + " -> target " + String(target, 1));

  float y0 = y;
  float vSlow = max(IPS * SLOW / CRUISE, 3.0f);
  unsigned long maxMs = (unsigned long)(3000.0 * step / vSlow) + 1500;   // safety cap only
  int hits = 0;
  drive(STEP_SPEED, STEP_SPEED);                   // no ramp: small steps need the full push
  unsigned long t0 = millis();
  while (millis() - t0 < maxMs) {
    updatePose();
    int sc = constrain((int)(KP_HEADING * wrap180(dir * 90 - heading)), -20, 20);   // gentle heading hold
    drive(STEP_SPEED - sc, STEP_SPEED + sc);
    float w = frontWall(false);
    if (target > 0) {
      // need two readings in a row at/under the target so one bad echo can't stop it early
      if (w > 0 && w <= target + STEP_COAST) { if (++hits >= 2) break; } else hits = 0;
    } else if (abs(y - y0) >= step) break;         // no wall reading: fall back to dead reckoning
    float fs = minValid(lastIn[FRONT_L], lastIn[FRONT_R]);
    if (fs > 0 && fs <= 4.0) break;                // safety
  }
  stopAll();
  waitUpdating(250);
  float w = frontWall(true);
  if (w > 0) y = (dir > 0) ? COURSE_W - FRONT_X - w : FRONT_X + w;       // y from the wall we face
  logStr("E,  moved " + String((w0 > 0 && w > 0) ? w0 - w : abs(y - y0), 1) + " in");
  logPose();
  turnTo(0);
}


// Returns false if it gave up
bool avoidObstacle(float fl, float fr) {
  // pick a side: away from the sensor that sees the obstacle closer, else toward more room
  int dir;
  if (fl > 0 && (fr < 0 || fl < fr - 2))      dir = -1;   // obstacle on our left -> go right
  else if (fr > 0 && (fl < 0 || fr < fl - 2)) dir = 1;    // obstacle on our right -> go left
  else dir = (roomOnSide(1) >= roomOnSide(-1)) ? 1 : -1;
  bool switched = false;

  for (int i = 0; i < MAX_STEPS; i++) {
    float room = roomOnSide(dir) - WALL_GAP;
    float step = STEP_IN;
    if (room < step) {
      if (room >= 2.0) step = room;                        // squeeze the last bit
      else if (!switched) {                                // wall: try the other side
        dir = -dir; switched = true;
        logStr("E,wall reached - switching side");
        continue;
      } else { logStr("E,no room either side"); return false; }
    }
    logStr("E,step " + String(dir > 0 ? "LEFT " : "RIGHT ") + String(step, 1) + " in");
    sideStep(dir, step);

    fl = readIn(FRONT_L, 40); delay(6);
    fr = readIn(FRONT_R, 40);
    bool blocked = (fl > 0 && fl < OBST_CLEAR) || (fr > 0 && fr < OBST_CLEAR);
    if (!blocked) {
      // The sensors only see two lines FRONT_LY/FRONT_RY from center, but the rover (with
      // wheels) is wider. Keep stepping the same way until the WHEELS clear the obstacle too.
      float extra = ROVER_HALF_W - abs(dir > 0 ? FRONT_RY : FRONT_LY) + WHEEL_MARGIN;
      if (extra > 0.5) {
        float roomNow = roomOnSide(dir) - WALL_GAP;
        float e = min(extra, max(roomNow, 0.0f));
        if (e < extra - 0.5) logStr("E,not enough room to clear the wheels this way");
        if (e >= 0.5) {
          logStr("E,lane clear for sensors - " + String(e, 1) + " in more for the wheels");
          sideStep(dir, e);
        }
        if (e < extra - 0.5 && !switched) {          // can't fit on this side: try the other side
          dir = -dir; switched = true;
          continue;
        }
      }
      logStr("E,lane clear");
      laneY = constrain(y, Y_MIN, Y_MAX);
      return true;
    }
    recordFrontHits(fl, fr);
  }
  logStr("E,gave up after max steps");
  return false;
}


// x from the far wall of the search area: both front sensors read about the same distance.
// Returns -1 if they don't agree.
float farWallX() {
  float fl = readIn(FRONT_L, 120); delay(6);
  float fr = readIn(FRONT_R, 120);
  // must be at least 18 in away: an obstacle on the entrance line is closer than that when we see it
  if (fl > 0 && fr > 0 && abs(fl - fr) < 3 && (fl + fr) / 2 >= 18) return SEARCH_X1 - FRONT_X - (fl + fr) / 2 * cos(rad(heading));
  return -1;
}

void runStraightaway() {
  logStr("E,STRAIGHTAWAY start");
  laneY = constrain(y, Y_MIN, Y_MAX);
  rampDrive(CRUISE, CRUISE);
  unsigned long t0 = millis();
  bool wallsEnded = false;
  // The straightaway is ONLY done when the rover is really in the search area:
  //   - BOTH side sensors see open space (lane walls gone) several checks in a row, AND
  //   - both front sensors see the search area's far wall at about the right distance
  //     (or, if the far wall can't be read, the position estimate is well past the entrance).
  // While it's still among the obstacles, the lane walls are on both sides, so this can't trigger.
  while (true) {
    if (openCount >= 3) {
      // Both lane walls are gone beside the rover's center, so its center is past the lane's
      // end (x = STRAIGHT_L). That alone means we're in the search area - no need to wait.
      // Sanity check so a few dropped echoes mid-lane can't end it early: the far wall (if
      // both front sensors agree on it) or the estimate must say we're near the end.
      float xfw = farWallX();
      if (xfw >= STRAIGHT_L - 8 && xfw < SEARCH_X1) {
        logStr("E,in the search area: sides open + far wall says x=" + String(xfw, 1) + " (estimate was " + String(x, 1) + ")");
        x = max(xfw, STRAIGHT_L + 2); wallsEnded = true;
        break;
      }
      if (xfw < 0 && x >= STRAIGHT_L - 20) {
        // far wall not readable (e.g. the cylinder is in front of one sensor): trust the open sides
        logStr("E,in the search area: sides open, estimate x=" + String(x, 1) + " -> set to lane end");
        x = max(x, STRAIGHT_L + 2); wallsEnded = true;
        break;
      }
      if (millis() - lastLog > 200) logStr("E,sides open but not near the end yet (x=" + String(x, 1) + ", far wall x=" + String(xfw, 1) + ")");
    }
    if (millis() - t0 > 60000) { logStr("E,straightaway TIMEOUT"); break; }

    float fl = readIn(FRONT_L, 120); delay(6);
    float fr = readIn(FRONT_R, 120);
    updatePose();
    float f = minValid(fl, fr);

    if (f > 0 && f < OBST_STOP) {
      stopAll();
      waitUpdating(250);
      fl = readIn(FRONT_L, 40); delay(6);       // confirm while stopped
      fr = readIn(FRONT_R, 40);
      f = minValid(fl, fr);
      // Is this "obstacle" really the search area's far wall? (both sensors equal + sides open)
      // Only if BOTH sides are open right now (lane walls gone). At the 4th obstacle line the
      // lane walls are still there, so an obstacle there can't be mistaken for the far wall.
      float sl_ = readMedian(LEFT_S, 50);  delay(6);
      float sr_ = readMedian(RIGHT_S, 50);
      if (sl_ > 0 && sl_ < SIDE_MIN_VALID) sl_ = -1;
      if (sr_ > 0 && sr_ < SIDE_MIN_VALID) sr_ = -1;
      bool openL_ = (sl_ < 0) || (sl_ + SIDE_Y > (COURSE_W - y) + 8);
      bool openR_ = (sr_ < 0) || (sr_ + SIDE_Y > y + 8);
      logStr("E,stopped: FrontL " + String(fl, 1) + " FrontR " + String(fr, 1) + " Left " + String(sl_, 1) +
             " Right " + String(sr_, 1) + " sidesOpen=" + String(openL_ && openR_) + " x=" + String(x, 1));
      if (openL_ && openR_ && (x >= STRAIGHT_L - 30 || openCount >= 1)) {
        // Lane walls gone on both sides = we're out of the straightaway. Whatever is ahead
        // (far wall, the cylinder, a box) is in the search area - stop the straightaway here.
        float xfw = (fl > 0 && fr > 0 && abs(fl - fr) < 3) ? SEARCH_X1 - FRONT_X - (fl + fr) / 2 : -1;
        x = (xfw > STRAIGHT_L) ? xfw : max(x, STRAIGHT_L + 2);
        logStr("E,sides open at a stop - straightaway done (x=" + String(x, 1) + ")");
        wallsEnded = true;
        break;
      }
      if (f > 0 && f < OBST_CLEAR) {
        logStr("E,obstacle ahead");
        recordFrontHits(fl, fr);
        logPose();
        if (!avoidObstacle(fl, fr)) { logStr("E,could not get around obstacle"); break; }
        ipsRefB = -1;
      }
      rampDrive(CRUISE, CRUISE);
      continue;
    }

    frontWallFix(fl, fr);
    // once the way ahead is clear, ease the lane back toward the middle of the straightaway
    if ((fl < 0 || fl > OBST_CLEAR + 10) && (fr < 0 || fr > OBST_CLEAR + 10))
      laneY += constrain(COURSE_W / 2 - laneY, -0.15f, 0.15f);
    float targetH = constrain(K_LANE * (laneY - y), -8.0f, 8.0f);   // lane keeping
    driveHeadingStep(targetH, CRUISE);
    sensorFix();
    if (millis() - lastLog > 200) logPose();
  }
  stopAll();
  waitUpdating(200);
  logStr("E,STRAIGHTAWAY done");
  logPose();
}

// ============================================================================
//  Search area: scan for the target cylinder
// ============================================================================
// Expected distance from point (px,py) along angle a to a search-area wall. 999 = looks out the opening.
float expectedWall(float px, float py, float aDeg) {
  float dx = cos(rad(aDeg)), dy = sin(rad(aDeg));
  float t = 999;
  if (dx > 0.01) t = min(t, (SEARCH_X1 - px) / dx);
  if (dy > 0.01) t = min(t, (SEARCH_Y1 - py) / dy);
  if (dy < -0.01) t = min(t, (SEARCH_Y0 - py) / dy);
  if (dx < -0.01) {
    float tx = (STRAIGHT_L - px) / dx;            // the x=156 wall, open between y=0 and 45
    float yHit = py + tx * dy;
    if (tx > 0 && (yHit < 0 || yHit > COURSE_W)) t = min(t, tx);
  }
  return t;
}

// ---------------------------------------------------------------------------
//  Finding the cylinder: WALL vs CYLINDER
//  While spinning, a wall shows up as a long, smooth run of distances. A small object
//  (the 3 in cylinder) shows up as a short "dip": the distance suddenly DROPS, stays
//  short for a narrow angle, then suddenly JUMPS back up. Each front sensor is checked
//  on its own (the cylinder can slip between their beams), readings are cleaned first
//  (a curved cylinder gives patchy echoes), and dips must be:
//    - edged by a jump of >= BLOB_JUMP inches on both sides,
//    - no wider than BLOB_MAX_DEG degrees,
//    - (course mode) inside the search area and clearly in front of the known walls.
// ---------------------------------------------------------------------------
const int MAXS = 180;
float sh[MAXS], sl[MAXS], sr[MAXS]; int ns = 0;  // heading, FrontL, FrontR (999 = no echo)
int nc = 0;

// Spin from heading fromH to toH, sampling both front sensors.
//   toH < fromH: spins RIGHT (e.g. 15 -> -140 looks ahead first, then sweeps to the right)
//   toH > fromH: spins LEFT  (e.g. -175 -> 175 is a full circle)
void scanArea(float fromH, float toH) {
  logStr("E,SCAN " + String(fromH, 0) + " -> " + String(toH, 0));
  ns = 0;
  if (abs(wrap180(fromH - heading)) > 3) turnTo(fromH);   // only turn first if not already there
  int sdir = (toH > fromH) ? 1 : -1;              // +1 left, -1 right
  logStr(sdir > 0 ? "E,  sweeping LEFT (counter-clockwise seen from above)" : "E,  sweeping RIGHT (clockwise seen from above)");
  float span = abs(toH - fromH);
  float startH = heading, prev = heading, turned = 0;
  unsigned long t0 = millis();
  if (sdir > 0) drive(-TURN_MIN, TURN_MIN); else drive(TURN_MIN, -TURN_MIN);
  while (abs(turned) < span && millis() - t0 < 15000) {
    float fl = readIn(FRONT_L, 70); delay(6);
    float fr = readIn(FRONT_R, 70);
    updatePose();
    turned += wrap180(heading - prev); prev = heading;    // unwrapped, so a full circle works
    // store at most one sample per 'stepDeg' so the buffer always covers the WHOLE sweep
    float stepDeg = span / (MAXS - 10);
    if (ns < MAXS && (ns == 0 || abs((startH + turned) - sh[ns - 1]) >= stepDeg)) {
      sh[ns] = startH + turned; sl[ns] = (fl > 0) ? fl : 999; sr[ns] = (fr > 0) ? fr : 999; ns++;
    }
    if (millis() - lastLog > 100) logPose();
    delay(8);
  }
  stopAll();
  waitUpdating(300);
  logStr("E,SCAN done, samples=" + String(ns));
  // raw scan for debugging / MATLAB: A,heading,FrontL,FrontR
  for (int i = 0; i < ns; i++) {
    lp("A,"); lpf(sh[i]); lp(","); lpf(sl[i] > 900 ? -1 : sl[i]); lp(","); lpf(sr[i] > 900 ? -1 : sr[i]); lend();
  }
}

// Clean one sensor's sequence: fill 1-2 sample dropouts inside a steady stretch, then median-of-3
void cleanSeq(float *s) {
  for (int k = 1; k < ns - 1; k++)
    if (s[k] > 900 && s[k - 1] < 900) {
      int e = k; while (e < ns && e <= k + 1 && s[e] > 900) e++;    // up to 2 missing
      if (e < ns && s[e] < 900 && abs(s[e] - s[k - 1]) < 4)
        for (int m = k; m < e; m++) s[m] = (s[k - 1] + s[e]) / 2;
    }
  float prev = s[0];
  for (int k = 1; k < ns - 1; k++) {
    float a = prev, b = s[k], c = s[k + 1];
    prev = s[k];
    s[k] = max(min(a, b), min(max(a, b), c));
  }
}

void addObject(float px, float py, float d) {
  for (int k = 0; k < nObjs; k++)                 // same object seen by the other sensor: merge
    if (hypot(objs[k].x - px, objs[k].y - py) < 10) {   // same cylinder (other sensor, or split dip)
      objs[k].x = (objs[k].x + px) / 2; objs[k].y = (objs[k].y + py) / 2; objs[k].n++;
      return;
    }
  if (nObjs < 4) { objs[nObjs] = {px, py, 1}; nObjs++; }
}

// Backup list: cylinder-shaped dips that failed the zone/wall position check. If the strict
// check finds nothing (e.g. the rover's position estimate is a few inches off), use these.
Obj loose[6]; int nLoose = 0;
void addLoose(float px, float py) {
  for (int k = 0; k < nLoose; k++)
    if (hypot(loose[k].x - px, loose[k].y - py) < 6) {
      loose[k].x = (loose[k].x + px) / 2; loose[k].y = (loose[k].y + py) / 2; loose[k].n++;
      return;
    }
  if (nLoose < 6) { loose[nLoose] = {px, py, 1}; nLoose++; }
}

// Find dips in one sensor's cleaned readings. lat = that sensor's left/right offset.
void findDips(float *s, float lat, const char* name) {
  int i = 1;
  while (i < ns - 1) {
    if (s[i] < 900 && s[i - 1] - s[i] >= BLOB_JUMP) {          // falling edge
      int start = i; float minD = s[i]; int j = i + 1;
      while (j < ns && s[j] < 900 && abs(s[j] - minD) < BLOB_JUMP) { minD = min(minD, s[j]); j++; }
      bool rise = (j < ns) && (s[j] - minD >= BLOB_JUMP);      // rising edge
      float width = abs(wrap180(sh[j - 1] - sh[start]));
      if (rise && width <= BLOB_MAX_DEG) {
        float hc = (sh[start] + sh[j - 1]) / 2;
        float a = rad(hc);
        float sxp = x + FRONT_X * cos(a) - lat * sin(a);         // that sensor's position
        float syp = y + FRONT_X * sin(a) + lat * cos(a);
        float px = sxp + (minD + 1.5) * cos(a), py = syp + (minD + 1.5) * sin(a);
        bool ok;
        if (TEST_TARGET_ONLY) ok = minD <= TEST_RANGE;
        else {
          bool inside = px > TZ_X0 + 2 && px < TZ_X1 - 2 && py > TZ_Y0 + 2 && py < TZ_Y1 - 2;   // in the target zone
          ok = inside && minD < expectedWall(sxp, syp, hc) - 4;
        }
        logStr(String("E,") + name + " dip at " + String(hc, 0) + " deg, " + String(minD, 1) + " in, " +
               String(width, 0) + " deg wide, at (" + String(px, 0) + "," + String(py, 0) + ") -> " + (ok ? "OBJECT" : "not in zone"));
        if (ok) addObject(px, py, minD);
        else if (minD <= 48 && px > STRAIGHT_L - 2 && px < SEARCH_X1 - 2 &&
                 py > SEARCH_Y0 + 2 && py < SEARCH_Y1 - 2) addLoose(px, py);   // inside the search area only
      }
      i = j;
    } else i++;
  }
}

void clusterObjects() {
  nObjs = 0; targetIdx = -1; nLoose = 0;
  cleanSeq(sl); cleanSeq(sr);
  findDips(sl, FRONT_LY, "FrontL");
  findDips(sr, FRONT_RY, "FrontR");
  // Objects inside the target zone count even if seen once (the zone check is already strict)
  float best = 999;
  for (int k = 0; k < nObjs; k++) {
    float d = hypot(objs[k].x - x, objs[k].y - y);
    logEvent("C", objs[k].x, objs[k].y);
    if (d < best) { best = d; targetIdx = k; }     // closest object = target
  }
  if (targetIdx < 0 && nLoose > 0 && !TEST_TARGET_ONLY) {
    // nothing passed the strict zone check: take the closest cylinder-shaped dip anyway
    int bestK = -1; float bd = 999;
    for (int pass = 0; pass < 2 && bestK < 0; pass++)        // prefer ones seen twice
      for (int k = 0; k < nLoose; k++) {
        if (pass == 0 && loose[k].n < 2) continue;
        float d = hypot(loose[k].x - x, loose[k].y - y);
        if (d < bd) { bd = d; bestK = k; }
      }
    objs[0] = loose[bestK]; nObjs = 1; targetIdx = 0;
    logStr("E,no object inside the zone - using the closest cylinder-shaped one at (" +
           String(objs[0].x, 0) + "," + String(objs[0].y, 0) + ")");
    logEvent("C", objs[0].x, objs[0].y);
  }
  if (targetIdx < 0) logStr("E,no cylinder-shaped object found (walls are ignored)");
}


// Drive (no obstacle logic needed in the open search area) to a point, stopping early if blocked
// Drive to a point. Distance travelled is measured with the BACK sensors (distance to whatever
// is behind us grows as we drive away from it) when they give a steady reading, which is more
// accurate than speed x time (the rover is slower than predicted at low speed and when carrying).
void readFront(float &fl, float &fr, float maxIn);   // defined further down
void goTo(float gx, float gy, float stopShort, bool carrying = false) {
  float bearing = atan2(gy - y, gx - x) * 180 / PI;
  turnTo(bearing);
  float dist = hypot(gx - x, gy - y) - stopShort;
  if (dist <= 0) return;
  float sx = x, sy = y;
  float b0 = readBack(120);                        // distance to whatever is behind us now
  // If we're carrying, note what each front sensor sees of our OWN cylinder right now,
  // so only that exact reading is ignored - a wall or obstacle still stops us.
  float baseL = -1, baseR = -1;
  if (carrying) { readFront(baseL, baseR, 20); }
  logStr("E,goTo " + String(gx, 0) + "," + String(gy, 0) + ": " + String(dist, 1) + " in, back wall " + String(b0, 1));
  rampDrive(SLOW, SLOW);
  unsigned long t0 = millis();
  const char* why = "timeout";
  float moved = 0;
  int k = 0;
  while (millis() - t0 < 20000) {
    float fl = readIn(FRONT_L, 30); delay(5);
    float fr = readIn(FRONT_R, 30);
    updatePose();
    float f = minValid(fl, fr);
    if (carrying) {
      // The held cylinder and claw show up on the front sensors at short range (where exactly
      // depends on how it sits in the claw) - that kept stopping the drive right away, so the
      // cylinder got dropped where it was picked up. While carrying, ignore everything closer
      // than CARRY_IGNORE and only stop for something a bit farther out (a real wall).
      if (fl > 0 && fl <= CARRY_IGNORE) fl = -1;
      if (fr > 0 && fr <= CARRY_IGNORE) fr = -1;
      f = minValid(fl, fr);
      if (f > 0 && f < CARRY_STOP) { why = "wall in front (carrying)"; break; }
    } else if (f > 0 && f < GOTO_STOP) { why = "something in front"; break; }   // either sensor counts

    float dr = hypot(x - sx, y - sy) / DIST_SCALE;          // dead reckoning (DIST_SCALE > 1 = goes further)
    moved = dr;
    if (b0 > 0 && (++k % 3 == 0)) {                          // every few loops, check the back sensors
      float bl = readIn(BACK_L, 120); delay(5);
      float br = readIn(BACK_R, 120);
      float b = (bl > 0 && br > 0 && abs(bl - br) < 4) ? (bl + br) / 2 : minValid(bl, br);
      if (b > 0 && b > b0 && abs((b - b0) - dr) < 12) moved = b - b0;   // trust it if it's sensible
    }
    if (moved >= dist) { why = "arrived"; break; }
    driveHeadingStep(bearing, SLOW);
    if (millis() - lastLog > 200) logPose();
  }
  stopAll();
  waitUpdating(200);
  logStr("E,goTo stop: " + String(why) + ", moved " + String(moved, 1) + " of " + String(dist, 1) + " in");
}

// ============================================================================
//  Target approach + claw (claw hardware optional: HAVE_CLAW)
// ============================================================================
#if USE_SERVO_LIB
Servo clawServo;
#endif

void clawWrite(int deg) {
#if USE_SERVO_LIB
  if (HAVE_CLAW) { clawServo.write(deg); }
#endif
}
void openClaw()  { logStr("E,claw OPEN");  clawWrite(CLAW_OPEN_DEG);  if (HAVE_CLAW) waitUpdating(CLAW_MOVE_MS); }
void closeClaw() { logStr("E,claw CLOSE"); clawWrite(CLAW_CLOSED_DEG); if (HAVE_CLAW) waitUpdating(CLAW_MOVE_MS); }

// Read both front sensors carefully (median of 3)
void readFront(float &fl, float &fr, float maxIn) {
  fl = readMedian(FRONT_L, maxIn); delay(6);
  fr = readMedian(FRONT_R, maxIn);
}

// ---------------------------------------------------------------------------
//  Approach in careful steps (same idea as the obstacle steps):
//    LOOK: turn in small pulses across +/- span, stopping each time to take careful
//          readings, and work out exactly which direction the cylinder is in.
//    TURN to it, MOVE a few inches, LOOK again ... until it is ALIGN_DIST away,
//    then a final measured creep into the claw position (up close the 3 in cylinder
//    sits between the two front beams, so the last bit is done by distance).
// ---------------------------------------------------------------------------

// Rotate a few degrees at a time and record careful readings
Look lookFor(float expectD, float span) {
  const int MAXL = 40;
  float lh[MAXL], ll[MAXL], lr[MAXL]; int n = 0;
  float c = heading;
  logStr("E,look: fine aim around the target (" + String(span, 0) + " deg each side)");
  turnTo(c - span);                                          // first a little RIGHT of the target...
  while (n < MAXL) {
    float fl, fr; readFront(fl, fr, 50);
    lh[n] = heading; ll[n] = fl; lr[n] = fr; n++;
    if (wrap180(heading - (c + span)) >= 0) break;
    drive(-TURN_MIN, TURN_MIN); waitUpdating(LOOK_PULSE_MS);   // ...then small steps back across it
    stopAll(); waitUpdating(150);
  }
  float lo = expectD - 5, hi = expectD + 5;
  float cen[2] = {0, 0}, mins[2] = {999, 999}; bool seen[2] = {false, false};
  for (int s = 0; s < 2; s++) {
    float *v = (s == 0) ? ll : lr;
    // the reading closest to where we EXPECT the cylinder (ignores nearer/farther clutter)
    int best = -1; float bestErr = 999;
    for (int k = 0; k < n; k++)
      if (v[k] > lo && v[k] < hi && abs(v[k] - expectD) < bestErr) { bestErr = abs(v[k] - expectD); best = k; }
    if (best < 0) continue;
    // the stretch of headings around it where the reading stays about the same
    float ref = v[best];
    int a = best, b = best;
    while (a > 0 && v[a - 1] > 0 && abs(v[a - 1] - ref) <= 2.5) a--;
    while (b < n - 1 && v[b + 1] > 0 && abs(v[b + 1] - ref) <= 2.5) b++;
    for (int k = a; k <= b; k++) mins[s] = min(mins[s], v[k]);
    cen[s] = (lh[a] + lh[b]) / 2;
    seen[s] = true;
  }
  Look r; r.ok = seen[0] || seen[1];
  if (!r.ok) { turnTo(c); logStr("E,look: target not seen"); r.bearing = c; r.dist = -1; return r; }
  r.dist = min(mins[0], mins[1]);
  if (seen[0] && seen[1]) r.bearing = (cen[0] + cen[1]) / 2;            // offsets cancel out
  else if (seen[0])       r.bearing = cen[0] + atan2(FRONT_LY, mins[0] + FRONT_X + 1.5) * 180 / PI;
  else                    r.bearing = cen[1] + atan2(FRONT_RY, mins[1] + FRONT_X + 1.5) * 180 / PI;
  logStr("E,look: bearing " + String(r.bearing, 1) + " dist " + String(r.dist, 1) +
         (seen[0] && seen[1] ? " (both sensors)" : " (one sensor)"));
  turnTo(r.bearing);
  holdH = r.bearing;
  return r;
}

float frontMin(float maxIn) { float fl, fr; readFront(fl, fr, maxIn); return minValid(fl, fr); }

// Tiny turn: positive = left
void turnPulse(int dir, int ms) {
  if (dir > 0) drive(-TURN_MIN, TURN_MIN); else drive(TURN_MIN, -TURN_MIN);
  waitUpdating(ms);
  stopAll();
  waitUpdating(150);
}

// Tiny forward move (fixed time, so every pulse moves about the same distance).
// Holds the heading the rover was aimed at (holdH) with the gyro, so it doesn't drift.
void forwardPulse() {
  if (abs(wrap180(holdH - heading)) > 4) turnTo(holdH);   // drifted between pulses: re-aim first
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)FWD_PULSE_MS) {
    updatePose();
    int c = constrain((int)(KP_HEADING * wrap180(holdH - heading)), -25, 25);
    drive(FINAL_SPEED - c, FINAL_SPEED + c);
    delay(4);
  }
  stopAll();
  waitUpdating(200);
}

// Rotate in tiny pulses until FrontL and FrontR read the SAME distance to the target:
// that means it's dead center. Only readings near expectD count (walls/clutter ignored).
// Returns the distance, or -1 if the target isn't visible to either sensor.
float centerOnTarget(float expectD) {
  float lo = expectD - 5, hi = expectD + 5;
  for (int k = 0; k < 14; k++) {
    float fl, fr; readFront(fl, fr, 50);
    bool seeL = fl > lo && fl < hi, seeR = fr > lo && fr < hi;
    if (!seeL && !seeR) { logStr("E,center: target not visible"); return -1; }
    if (seeL && seeR) {
      float diff = fl - fr;                          // >0: target nearer the RIGHT sensor
      expectD = (fl + fr) / 2; lo = expectD - 5; hi = expectD + 5;
      if (abs(diff) <= CENTER_TOL) {
        holdH = heading;                              // this is the direction to drive
        logStr("E,centered: FrontL " + String(fl, 1) + " FrontR " + String(fr, 1));
        return expectD;
      }
      turnPulse(diff > 0 ? -1 : 1, abs(diff) > 3 ? CENTER_PULSE_MS * 2 : CENTER_PULSE_MS);
    } else {
      // only one sensor sees it: it's off to that side, turn toward it
      expectD = seeL ? fl : fr; lo = expectD - 5; hi = expectD + 5;
      turnPulse(seeL ? 1 : -1, CENTER_PULSE_MS * 2);
    }
  }
  float d = frontMin(50);
  logStr("E,center: best effort");
  holdH = heading;
  return (d > lo && d < hi) ? d : expectD;
}

// Forward in pulses until the target is 'stopAt' away (front sensors). Learns inches/pulse.
float inPerPulse = 0;
float pulseForwardTo(float stopAt, float expectD, int maxPulses) {
  float d = expectD;
  for (int k = 0; k < maxPulses; k++) {
    float before = frontMin(50);
    forwardPulse();
    float after = frontMin(50);
    if (before > 0 && after > 0 && before - after > 0.2 && before - after < 4) {
      float m = before - after;                       // learn how far one pulse goes
      inPerPulse = (inPerPulse > 0) ? 0.6 * inPerPulse + 0.4 * m : m;
    }
    if (after > 0 && abs(after - d) < 6) d = after;
    else if (inPerPulse > 0) d -= inPerPulse;
    if (d <= stopAt) break;
  }
  return d;
}


// Back straight up a few inches
void backUp(float inches) {
  float vSlow = max(IPS * SLOW / CRUISE, 3.0f);
  float h = heading;
  rampDrive(-SLOW, -SLOW);
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)(1000.0 * inches / vSlow)) {
    updatePose();
    float err = wrap180(h - heading);
    int corr = constrain((int)(KP_HEADING * err), -40, 40);
    drive(-SLOW - corr, -SLOW + corr);
    delay(5);
  }
  stopAll();
  waitUpdating(200);
}

// Is the target sitting in the claw opening?
//  2 = yes (both front sensors see it close and equal)
//  1 = can't tell (sensors are blind this close - the 3 in cylinder sits between their beams)
//  0 = no (something seen, but not centered / not close)
int targetInClaw() {
  float fl, fr; readFront(fl, fr, 20);
  int r;
  if (fl > 0 && fr > 0 && max(fl, fr) <= CLAW_DIST + CLAW_TOL && abs(fl - fr) <= CENTER_TOL) r = 2;
  else if ((fl < 0 || fl > 10) && (fr < 0 || fr > 10)) r = 1;
  else r = 0;
  logStr("E,in-claw check: FrontL " + String(fl, 1) + " FrontR " + String(fr, 1) +
         (r == 2 ? " -> YES" : r == 1 ? " -> can't see (too close / between beams)" : " -> no"));
  return r;
}

bool approachTarget(float tx, float ty) {
  logStr("E,APPROACH target at " + String(tx, 1) + "," + String(ty, 1));
  turnTo(atan2(ty - y, tx - x) * 180 / PI);
  float expectD = hypot(tx - x, ty - y) - FRONT_X - 1.5;

  // 1) coarse look (wide sweep) to get pointed roughly right
  Look L = lookFor(expectD, 30);
  if (!L.ok) { L = lookFor(expectD, 45); if (!L.ok) { logStr("E,lost the target"); return false; } }
  float d = L.dist;

  // 2) center + pulse forward, repeat, until ALIGN_DIST
  for (int it = 0; it < 12 && d > ALIGN_DIST; it++) {
    float c = centerOnTarget(d);
    if (c < 0) { Look L2 = lookFor(d, 30); if (!L2.ok) { logStr("E,lost the target"); return false; } c = L2.dist; }
    d = pulseForwardTo(max(c - APPROACH_STEP, ALIGN_DIST), c, 12);
    logStr("E,now " + String(d, 1) + " in away");
  }

  // 3) last center while it can still see it, then pulse in while visible
  float c = centerOnTarget(d);
  if (c > 0) d = c;
  // Aim correction: the claw ends up LEFT of the cylinder (drift on the last blind inches,
  // or the claw sits off-center from the two sensors). Aim CLAW_AIM_RIGHT_IN to the right.
  if (CLAW_AIM_RIGHT_IN != 0) {
    float aimDeg = atan2(CLAW_AIM_RIGHT_IN, d + FRONT_X) * 180 / PI;
    holdH = wrap180(heading - aimDeg);
    logStr("E,aim correction: " + String(aimDeg, 1) + " deg to the right");
    turnTo(holdH);
    if (abs(wrap180(holdH - heading)) > 2) {       // small turns can fall inside turnTo's early stop: nudge
      turnPulse(wrap180(holdH - heading) > 0 ? 1 : -1, CENTER_PULSE_MS);
    }
  }
  if (HAVE_CLAW) openClaw();
  d = pulseForwardTo(CLAW_DIST, d, 20);

  // 4) any remaining distance blind (cylinder between the beams), counting pulses
  if (d > CLAW_DIST && inPerPulse > 0.2) {
    int n = (int)((d - CLAW_DIST) / inPerPulse + 0.5);
    logStr("E,blind: " + String(n) + " more pulses (" + String(inPerPulse, 2) + " in each)");
    for (int k = 0; k < n && k < 15; k++) forwardPulse();
  }
  logPose();
  int r = targetInClaw();
  logStr(r == 0 ? "E,ended near target but not centered" : "E,TARGET LOCATED - in claw position");
  return true;
}


// Close the claw and check the target actually comes with us
bool secureTarget() {
  if (!HAVE_CLAW) { logStr("E,secureTarget(): no claw yet - skipped"); return false; }
  closeClaw();
  backUp(4);                                         // if it's held, it moves with us
  // Only call it a miss if the sensors clearly see the cylinder LEFT BEHIND: about
  // CLAW_DIST + 4 in away (where it was before we backed up). Anything else = held.
  float fl, fr; readFront(fl, fr, 20);
  float behind = CLAW_DIST + 4;
  bool leftBehind = (fl > 0 && abs(fl - behind) < 2) && (fr > 0 && abs(fr - behind) < 2);
  logStr("E,grab check: FrontL " + String(fl, 1) + " FrontR " + String(fr, 1) +
         (leftBehind ? " -> cylinder left behind" : " -> holding it"));
  bool held = !leftBehind;
  logStr(held ? "E,TARGET SECURED" : "E,target NOT held");
  return held;
}

void releaseTarget() {
  if (!HAVE_CLAW) { logStr("E,releaseTarget(): no claw yet - skipped"); return; }
  openClaw();
  backUp(8);                                         // leave it in the drop zone
  closeClaw();
}


// ============================================================================
//  Final map table
// ============================================================================
void printSummary() {
  logStr("E,===== MAP SUMMARY (inches, course coordinates) =====");
  logStr("E,type,x,y,hits");
  for (int i = 0; i < nObst; i++)
    logStr("S,obstacle," + String(obst[i].x, 1) + "," + String(obst[i].y, 1) + "," + String(obst[i].n));
  for (int i = 0; i < nObjs; i++)
    logStr(String("S,") + (i == targetIdx ? "target," : "object,") + String(objs[i].x, 1) + "," +
           String(objs[i].y, 1) + "," + String(objs[i].n));
  logStr("S,dropzone," + String(DROP_X, 1) + "," + String(DROP_Y, 1) + ",0");
  logStr("E,run time s = " + String((millis() - runStart) / 1000.0, 1));
}

// ============================================================================
//  Setup / start
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.println(F("\nBOOT - rover_course"));

  for (auto &m : motors) { pinMode(m.en, OUTPUT); pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT); }
  if (SWAP_SIDES) {                                // see MIRROR FIX near the top
    for (int k = 0; k < 2; k++) { int t = LEFT[k]; LEFT[k] = RIGHT[k]; RIGHT[k] = t; }
    Serial.println(F("SWAP_SIDES on: left/right motor groups and gyro sign flipped"));
  }
  stopAll();
  for (int i = 0; i < NUM_S; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }

#if USE_SERVO_LIB
  if (HAVE_CLAW) { clawServo.attach(CLAW_PIN, 500, 2500); clawServo.write(CLAW_CLOSED_DEG); }   // same wide range as claw_servo_test
#endif
  Serial.println(F("Calibrating gyro - DON'T TOUCH THE ROVER"));
  if (!mpuInit()) {
    Serial.println(F("MPU-6050 NOT FOUND - check SDA 20 / SCL 21. Stopping."));
    while (1) {}
  }

  sdOK = SD.begin(SD_CS);
  if (sdOK) {
    char name[13];
    for (int i = 0; i < 100; i++) {               // RUN00.CSV, RUN01.CSV, ...
      sprintf(name, "RUN%02d.CSV", i);
      if (!SD.exists(name)) break;
    }
    logFile = SD.open(name, FILE_WRITE);
    sdOK = (bool)logFile;
    Serial.print(F("SD logging to ")); Serial.println(sdOK ? name : "FAILED");
  } else {
    Serial.println(F("No SD card - logging to Serial only"));
  }

  // ---- starting pose from walls (rover placed in the start box facing the search area) ----
  lastPoseUs = micros();
  float b  = readBack(60);        delay(30);
  float l  = readIn(LEFT_S, 50);  delay(30);
  float r  = readIn(RIGHT_S, 50); delay(30);
  if (b > 0) x = b - BACK_X;
  if (l > 0 && r > 0) y = ((r + SIDE_Y) + (COURSE_W - l - SIDE_Y)) / 2;
  else if (r > 0)     y = r + SIDE_Y;
  else if (l > 0)     y = COURSE_W - l - SIDE_Y;
  heading = 0;
  // If the rover was placed a bit crooked, BackL and BackR read different distances
  // to the back wall. Use that to set the true starting heading, then square up.
  {
    float bL = readMedian(BACK_L, 60); delay(10);
    float bR = readMedian(BACK_R, 60);
    if (bL > 0 && bR > 0 && abs(bR - bL) / SENSOR_SPAN < 0.34) {
      heading = asin((bR - bL) / SENSOR_SPAN) * 180 / PI;   // + = rotated left
      Serial.print(F("Start angle from back wall: ")); Serial.println(heading, 1);
    }
  }

  Serial.println(F("Starting in 3 s..."));
  waitUpdating(3000);
  runStart = millis();
  if (DIRECTION_CHECK) {                           // watch the rover: this MUST be a RIGHT (clockwise) turn
    logStr("E,DIRECTION CHECK: turning RIGHT 30 deg now");
    turnTo(-30);
    waitUpdating(500);
    turnTo(0);
  }
  if (abs(heading) > 3) turnTo(0);                 // square up with the course before driving
  logStr("E,start pose x=" + String(x, 1) + " y=" + String(y, 1) + " heading=" + String(heading, 1));
  logStr("H,t_ms,x,y,heading,BackL,Left,FrontL,BackR,FrontR,Right");
  logPose();

  if (START_IN_SEARCH) { heading = 0; logStr("E,START_IN_SEARCH mode"); return; }
  if (TEST_TARGET_ONLY) {                           // test mode: rover sits anywhere, no course
    x = 0; y = 0; heading = 0;
    logStr("E,TEST MODE: target approach only");
    return;
  }

  // ---- speed calibration in the clear first 4 ft (obstacles start at x = 48) ----
  float x0 = x;
  float b0 = readBack(60);
  rampDrive(CRUISE, CRUISE);
  unsigned long t0 = millis();
  while (millis() - t0 < 700) {
    float fl = readIn(FRONT_L, 40); delay(6);
    float fr = readIn(FRONT_R, 40);
    float f = minValid(fl, fr);
    if (f > 0 && f < 14) break;                   // getting close to the first line: stop early
    driveHeadingStep(0, CRUISE);
    waitUpdating(5);
  }
  float cruiseS = (millis() - t0) / 1000.0;
  stopAll();
  waitUpdating(400);
  float b1 = readBack(60);
  if (b0 > 0 && b1 > 0 && cruiseS > 0.2) {
    float moved = b1 - b0;
    float est = moved / (cruiseS + 0.2);           // + ~0.2 s worth for ramp-up and coasting
    if (est > 3 && est < 40) IPS = est;
    x = x0 + moved;
  }
  logStr("E,speed calibration IPS=" + String(IPS, 1));
}

// ============================================================================
//  Mission
// ============================================================================
bool done = false;

// After the straightaway: keep going straight into the MIDDLE of the search area, measured
// with the front sensors against the far wall, so the first sweep is done from the middle.
float wallAhead();                          // defined further down
bool driveToWallDist(float h, float target);
void driveToSearchMiddle() {
  float target = SEARCH_X1 - FRONT_X - SEARCH_MID_X;     // front-sensor distance to the far wall there
  logStr("E,driving to the middle of the search area (far wall at " + String(target, 1) + " in)");
  // Measure -> drive -> stop -> measure again -> correct (forward OR back), up to 5 times,
  // so it ends at the middle even if it entered late or coasted past.
  if (driveToWallDist(0, target)) {
    float d = wallAhead();
    if (d > 0) x = SEARCH_X1 - FRONT_X - d;
  } else {
    logStr("E,far wall not visible - using the position estimate");
    goTo(SEARCH_MID_X, y, 0, false);
  }
  logStr("E,in the middle: x=" + String(x, 1) + " y=" + String(y, 1));
}

// Drive straight (forward or backward) at a fixed heading until the front sensors read
// 'target' inches to the wall ahead. Readings closer than CARRY_IGNORE (our own cylinder)
// are ignored. Returns true if it got there by measurement.
// Steady front-wall distance: median of each front sensor, ignoring the carried cylinder.
float wallAhead() {
  float fl = readMedian(FRONT_L, 90); delay(5);
  float fr = readMedian(FRONT_R, 90);
  if (fl > 0 && fl <= CARRY_IGNORE) fl = -1;
  if (fr > 0 && fr <= CARRY_IGNORE) fr = -1;
  if (fl > 0 && fr > 0 && abs(fl - fr) > 6) return min(fl, fr);   // one sees past/around: trust nearer
  return (fl > 0 && fr > 0) ? (fl + fr) / 2 : minValid(fl, fr);
}

// Face heading h and drive forward/back until the front wall is 'target' inches away.
// Measures, drives, STOPS, re-measures and corrects - up to 5 times - so it can't quit early.
bool driveToWallDist(float h, float target) {
  bool sawWall = false;
  for (int pass = 1; pass <= 5; pass++) {
    if (abs(wrap180(h - heading)) > 3) turnTo(h);
    holdH = h;
    waitUpdating(200);
    float d = wallAhead();
    logStr("E,  pass " + String(pass) + ": wall ahead " + String(d, 1) + " in, want " + String(target, 1));
    if (d < 0) { if (pass == 1) return false; else continue; }
    sawWall = true;
    if (abs(d - target) <= 1.5) break;                      // close enough
    int dir = (d > target) ? 1 : -1;                        // too far: forward, too close: back up
    int spd = SLOW;
    unsigned long t0 = millis();
    int hits = 0;
    while (millis() - t0 < 30000) {
      int c = constrain((int)(KP_HEADING * wrap180(h - heading)), -25, 25);
      drive(dir * spd - c, dir * spd + c);
      float a = readIn(FRONT_L, 90); delay(5);
      float b = readIn(FRONT_R, 90);
      updatePose();
      if (a > 0 && a <= CARRY_IGNORE) a = -1;
      if (b > 0 && b <= CARRY_IGNORE) b = -1;
      float w = (a > 0 && b > 0) ? (a + b) / 2 : minValid(a, b);
      if (w > 0 && ((dir > 0 && w <= target + COAST_IN) || (dir < 0 && w >= target - COAST_IN))) {
        if (++hits >= 3) break;
      } else hits = 0;
    }
    stopAll();
    waitUpdating(300);
  }
  return sawWall;
}

// Carry the cylinder to the drop zone using the search-area WALLS as rulers (much more
// accurate than the position estimate after all the turning and searching):
//   1) face the far wall and set the right distance from it  -> correct x
//   2) turn LEFT to face the left wall and set the distance  -> correct y
// The cylinder sits CYL_AHEAD in front of the rover's center, so that's accounted for.
void goToDropZone() {
  float CYL_AHEAD = FRONT_X + CLAW_DIST + 1.5;           // rover center -> cylinder center
  logStr("E,DROP ZONE: lining up with the far wall, then the left wall");
  // 1) x: rover center at DROP_X  (far wall is at SEARCH_X1)
  bool okX = driveToWallDist(0, SEARCH_X1 - DROP_X - FRONT_X);
  if (okX) x = DROP_X;
  // 2) y: cylinder center at DROP_Y (left wall of the search area is at SEARCH_Y1)
  bool okY = driveToWallDist(90, SEARCH_Y1 - (DROP_Y - CYL_AHEAD) - FRONT_X);
  if (okY) y = DROP_Y - CYL_AHEAD;
  if (!okX || !okY) {                                    // couldn't see a wall: use the estimate
    logStr("E,DROP ZONE: wall not visible, using position estimate");
    goTo(DROP_X, DROP_Y, CYL_AHEAD, true);
  }
  logPose();
}

// Places to search from if the first look doesn't find it (rover center, course coordinates).
// All inside the right-hand target zone, at least ~11 in from its walls.
const int NSPOTS = 4;
const float SPOT_X[NSPOTS] = {172, 187, 172, 188};
const float SPOT_Y[NSPOTS] = {6, -8, -12, 10};

void loop() {
  if (done) { updatePose(); delay(20); return; }

  if (START_IN_SEARCH) {
    // set the position from the walls: far wall ahead gives x, start as if centered in the lane
    float xfw = farWallX();
    x = (xfw > 0) ? xfw : SEARCH_MID_X;
    y = COURSE_W / 2;
    logStr("E,START IN SEARCH: x=" + String(x, 1) + " y=" + String(y, 1));
  } else if (!TEST_TARGET_ONLY) { runStraightaway(); driveToSearchMiddle(); }

  unsigned long tSearch = millis();
  int spot = -1;                 // -1 = still at the entrance
  bool finished = false;
  while (!finished && millis() - tSearch < SEARCH_TIME_MS) {
    // first look from the entrance: start straight ahead and sweep RIGHT; from search spots: full circle
    // Start every scan from where the rover is already facing (no turning first) and sweep
    // RIGHT (clockwise): from the entrance 140 deg to the right, from search spots a full circle.
    if (spot < 0 && !TEST_TARGET_ONLY) scanArea(heading, heading - 140);   // (also used for START_IN_SEARCH)
    else scanArea(heading, heading - 360);
    clusterObjects();

    if (targetIdx < 0) {
      if (TEST_TARGET_ONLY) { logStr("E,nothing yet - scanning again"); continue; }
      spot = (spot + 1) % NSPOTS;
      logStr("E,not found - moving to search spot " + String(spot + 1) + " (" +
             String(SPOT_X[spot], 0) + "," + String(SPOT_Y[spot], 0) + ")");
      goTo(SPOT_X[spot], SPOT_Y[spot], 0);
      continue;
    }

    bool inPos = approachTarget(objs[targetIdx].x, objs[targetIdx].y);
    if (!inPos) { logStr("E,lost it - searching again"); backUp(4); continue; }

    // remember where the target really is (we're facing it, CLAW_DIST from the sensors)
    float fd = minValid(lastIn[FRONT_L], lastIn[FRONT_R]);
    if (fd < 0 || fd > 10) fd = CLAW_DIST;
    float tdist = FRONT_X + fd + 1.5;
    objs[targetIdx].x = x + tdist * cos(rad(heading));
    objs[targetIdx].y = y + tdist * sin(rad(heading));
    logEvent("T", objs[targetIdx].x, objs[targetIdx].y);

    bool held = false;
    if (HAVE_CLAW) {
      held = secureTarget();
      if (!held) {                                  // one retry right away
        openClaw(); backUp(6);
        if (approachTarget(objs[targetIdx].x, objs[targetIdx].y)) held = secureTarget();
      }
      if (!held) { logStr("E,couldn't grab it - searching again"); openClaw(); backUp(6); closeClaw(); continue; }
    }
    if (GO_TO_DROP_ZONE) {
      if (held) goToDropZone(); else goTo(DROP_X, DROP_Y, 0, false);
      if (held) releaseTarget();
      logStr("E,at drop zone");
    }
    finished = true;
  }
  if (!finished) logStr("E,search time limit reached - TARGET NOT DELIVERED");

  stopAll();
  printSummary();
  if (sdOK) { logFile.flush(); logFile.close(); sdOK = false; }
  done = true;
}
