// ============================================================
//  Rover troubleshooting sketch: 4 motors + 6 HC-SR04 + MPU-6050
//  Serial Monitor: 115200 baud, any line ending
//  Type a command and press Enter. Type h for the menu.
// ============================================================
#include <Wire.h>

// ---------------- MOTORS ----------------
struct Motor { int en, in1, in2; bool reversed; const char* name; };

// Set reversed = true for any wheel that rolls BACKWARD on a forward command
Motor motors[4] = {
  {2,  7,  8,  true,  "M1 Front-Right"},
  {3,  9,  10, true,  "M2 Front-Left"},
  {4,  11, 12, false, "M3 Back-Right"},
  {5,  13, 14, true,  "M4 Back-Left"}
};

int LEFT[2]  = {1, 3};   // M2 front-left, M4 back-left
int RIGHT[2] = {0, 2};   // M1 front-right, M3 back-right

int speed = 180;          // 0-255, change with + and -
const int RUN_MS = 1500;  // how long each motor test runs

// ---------------- SENSORS ----------------
const int NUM_SENSORS = 6;
const int TRIG[NUM_SENSORS] = {16, 18, 22, 24, 27, 29};
const int ECHO[NUM_SENSORS] = {15, 17, 19, 23, 25, 28};
const char* SENSOR_NAME[NUM_SENSORS] = {"BackL", "Left", "FrontL", "BackR", "FrontR", "Right"};

// ---------------- MPU-6050 (SDA 20, SCL 21) ----------------
const uint8_t MPU = 0x68;
bool  mpuOK  = false;
float gzBias = 0;
// Set so that turning LEFT (counter-clockwise seen from above) gives a POSITIVE heading.
// Check with the 'g' command: rotate the rover left by hand. If heading goes negative, change to -1.
const int GYRO_SIGN = 1;
const float KP_STRAIGHT = 4.0;   // how hard drive-straight corrects (raise if it still drifts)
const int TURN_SPEED = 200;      // spin speed for gyro turns

// ============================================================
//  Motor functions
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

void stopAll() { for (auto &m : motors) setMotor(m, 0); }

// Soft start: ramps up instead of jumping to full current
void rampDrive(int l, int r) {
  for (int k = 1; k <= 15; k++) { drive(l * k / 15, r * k / 15); delay(20); }
}

void timedDrive(const char* label, int l, int r) {
  Serial.print(">> "); Serial.print(label);
  Serial.print("  (speed "); Serial.print(speed); Serial.println(")");
  rampDrive(l, r);
  delay(RUN_MS);
  stopAll();
  Serial.println("   stopped");
}

void testOneMotor(int i) {
  Serial.print(">> "); Serial.print(motors[i].name);
  Serial.println(" FORWARD  -> which wheel moves? does its top roll toward the front?");
  for (int k = 1; k <= 15; k++) { setMotor(motors[i], speed * k / 15); delay(20); }
  delay(RUN_MS);
  stopAll();
  Serial.println("   stopped");
}

void testAllMotorsOneByOne() {
  for (int i = 0; i < 4; i++) { testOneMotor(i); delay(1000); }
}

// ============================================================
//  Sensor functions
// ============================================================
float readCM(int i) {
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long t = pulseIn(ECHO[i], HIGH, 25000);  // ~4 m max
  float d = t * 0.0343 / 2.0;
  return (t == 0 || d < 2) ? -1 : d;
}

void sensorCheck() {
  Serial.println(">> SENSOR CHECK (point the rover at open space ~0.3-2 m away)");
  int ok = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int good = 0; float sum = 0;
    for (int k = 0; k < 5; k++) {
      float d = readCM(i);
      if (d > 0) { good++; sum += d; }
      delay(40);
    }
    Serial.print("   "); Serial.print(SENSOR_NAME[i]);
    Serial.print(" (trig "); Serial.print(TRIG[i]);
    Serial.print(", echo "); Serial.print(ECHO[i]); Serial.print("): ");
    if (good == 0) {
      Serial.println("NO ECHO  -> check VCC/GND, trig/echo swapped, or nothing in range");
    } else {
      Serial.print(sum / good, 1); Serial.print(" cm  ("); Serial.print(good);
      Serial.println(good >= 4 ? "/5 OK)" : "/5 FLAKY - check wiring)");
      if (good >= 4) ok++;
    }
  }
  Serial.print("   "); Serial.print(ok); Serial.print("/"); Serial.print(NUM_SENSORS);
  Serial.println(" sensors OK");
}

void sensorLive() {
  Serial.println(">> LIVE SENSORS (send any key to stop). Closest one is marked <<<");
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {
    float d[NUM_SENSORS]; int closest = -1;
    for (int i = 0; i < NUM_SENSORS; i++) {
      d[i] = readCM(i);
      if (d[i] > 0 && (closest < 0 || d[i] < d[closest])) closest = i;
      delay(30);
    }
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print(SENSOR_NAME[i]); Serial.print(": ");
      if (d[i] < 0) Serial.print("  --"); else Serial.print(d[i], 0);
      Serial.print(i == closest ? " <<<  " : "      ");
    }
    Serial.println();
  }
  while (Serial.available()) Serial.read();
  Serial.println("   live view stopped");
}

// ============================================================
//  MPU-6050 functions
// ============================================================
int16_t mpuRead16(uint8_t reg) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)2);
  return (Wire.read() << 8) | Wire.read();
}

// Turn rate in deg/s, positive = turning left (after GYRO_SIGN is set correctly)
float readGz() { return GYRO_SIGN * (mpuRead16(0x47) / 131.0 - gzBias); }

void mpuCalibrate() {
  Serial.println("   calibrating gyro - keep the rover STILL...");
  float sum = 0;
  for (int i = 0; i < 500; i++) { sum += mpuRead16(0x47) / 131.0; delay(3); }
  gzBias = sum / 500;
  Serial.print("   gyro bias = "); Serial.print(gzBias, 2); Serial.println(" deg/s");
}

void mpuInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // don't freeze if a wire comes loose
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU-6050 NOT FOUND -> check VCC/GND, SDA=20, SCL=21");
    mpuOK = false;
    return;
  }
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(); // wake up
  delay(100);
  mpuOK = true;
  Serial.println("MPU-6050 found at 0x68");
  mpuCalibrate();
}

bool needMPU() {
  if (!mpuOK) Serial.println("   MPU not available (it was not found at startup). Fix wiring, then press reset.");
  return mpuOK;
}

// Live gyro view: rotate the rover by hand and watch the heading
void gyroLive() {
  if (!needMPU()) return;
  Serial.println(">> LIVE GYRO (any key to stop). Turn the rover LEFT by hand: heading should go UP");
  while (Serial.available()) Serial.read();
  float heading = 0; unsigned long last = micros(), lastPrint = 0;
  while (!Serial.available()) {
    float gz = readGz();
    unsigned long now = micros();
    heading += gz * (now - last) / 1e6; last = now;
    if (millis() - lastPrint > 100) {
      lastPrint = millis();
      float az = mpuRead16(0x3F) / 16384.0;
      Serial.print("turn rate: "); Serial.print(gz, 1);
      Serial.print(" deg/s   heading: "); Serial.print(heading, 1);
      Serial.print(" deg   az: "); Serial.print(az, 2); Serial.println(" g (should be ~1.00 if mounted flat)");
    }
    delay(5);
  }
  while (Serial.available()) Serial.read();
  Serial.println("   gyro view stopped");
}

// Spin in place until the gyro says we turned 'target' degrees. dir: +1 = left, -1 = right
void gyroTurn(float target, int dir) {
  if (!needMPU()) return;
  Serial.print(">> GYRO TURN "); Serial.print(dir > 0 ? "LEFT " : "RIGHT "); Serial.print(target, 0); Serial.println(" deg");
  float heading = 0; unsigned long last = micros(), start = millis();
  rampDrive(-dir * TURN_SPEED, dir * TURN_SPEED);
  const float EARLY = 8;  // stop a little early to allow for coasting
  while (abs(heading) < target - EARLY && millis() - start < 5000) {
    float gz = readGz();
    unsigned long now = micros();
    heading += gz * (now - last) / 1e6; last = now;
    delay(5);
  }
  stopAll();
  // keep integrating while it coasts to a stop
  unsigned long coast = millis();
  while (millis() - coast < 400) {
    float gz = readGz(); unsigned long now = micros();
    heading += gz * (now - last) / 1e6; last = now; delay(5);
  }
  if (millis() - start >= 5000) Serial.println("   TIMEOUT - it didn't turn far enough (raise TURN_SPEED or check GYRO_SIGN)");
  Serial.print("   measured turn: "); Serial.print(heading, 1); Serial.println(" deg");
  if (heading * dir < 0) Serial.println("   sign is backwards -> set GYRO_SIGN = -1");
}

// Drive forward for 3 s, using the gyro to hold a straight line
void gyroStraight() {
  if (!needMPU()) return;
  Serial.println(">> GYRO DRIVE STRAIGHT (3 s)");
  float heading = 0; unsigned long last = micros(), start = millis();
  rampDrive(speed, speed);
  while (millis() - start < 3000) {
    float gz = readGz();
    unsigned long now = micros();
    heading += gz * (now - last) / 1e6; last = now;
    // heading > 0 means we drifted LEFT -> speed up left side, slow right side
    int corr = (int)(KP_STRAIGHT * heading);
    drive(speed + corr, speed - corr);
    delay(10);
  }
  stopAll();
  Serial.print("   final heading error: "); Serial.print(heading, 1);
  Serial.println(" deg  (close to 0 = good; growing = check GYRO_SIGN)");
}

// ============================================================
//  Menu
// ============================================================
void printMenu() {
  Serial.println();
  Serial.println("========== ROVER TROUBLESHOOT ==========");
  Serial.println(" MOTORS (wheels off the ground first!)");
  Serial.println("  1-4  run one motor forward (M1..M4)");
  Serial.println("  a    run all 4 motors one at a time");
  Serial.println("  f    forward      b  backward");
  Serial.println("  l    spin left    r  spin right");
  Serial.println("  +/-  speed up/down by 25");
  Serial.println("  x    STOP");
  Serial.println(" SENSORS");
  Serial.println("  c    sensor check (OK / no echo per sensor)");
  Serial.println("  s    live sensor view (any key to stop)");
  Serial.println(" GYRO (MPU-6050)");
  Serial.println("  g    live gyro / heading view (any key to stop)");
  Serial.println("  z    recalibrate gyro (keep still)");
  Serial.println("  q    gyro turn LEFT 90     e  gyro turn RIGHT 90");
  Serial.println("  d    drive straight 3 s with gyro correction");
  Serial.println(" OTHER");
  Serial.println("  h    show this menu");
  Serial.println("========================================");
}

void setup() {
  Serial.begin(115200);
  Serial.println("\nBOOT");  // if this appears again mid-run, the Arduino reset (brownout)

  for (auto &m : motors) {
    pinMode(m.en, OUTPUT); pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT);
  }
  stopAll();

  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT);
  }

  mpuInit();
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r' || c == ' ') return;

  switch (c) {
    case '1': case '2': case '3': case '4': testOneMotor(c - '1'); break;
    case 'a': testAllMotorsOneByOne(); break;
    case 'f': timedDrive("FORWARD",    speed,  speed); break;
    case 'b': timedDrive("BACKWARD",  -speed, -speed); break;
    case 'l': timedDrive("SPIN LEFT", -speed,  speed); break;
    case 'r': timedDrive("SPIN RIGHT", speed, -speed); break;
    case '+': speed = min(speed + 25, 255); Serial.print("speed = "); Serial.println(speed); break;
    case '-': speed = max(speed - 25, 0);   Serial.print("speed = "); Serial.println(speed); break;
    case 'x': stopAll(); Serial.println("STOPPED"); break;
    case 'c': sensorCheck(); break;
    case 's': sensorLive(); break;
    case 'g': gyroLive(); break;
    case 'z': if (needMPU()) mpuCalibrate(); break;
    case 'q': gyroTurn(90,  1); break;
    case 'e': gyroTurn(90, -1); break;
    case 'd': gyroStraight(); break;
    case 'h': printMenu(); break;
    default:  Serial.print("unknown command: "); Serial.println(c); break;
  }
}
