// ============================================================
//  Power bank test: runs the motors with NO laptop attached and
//  records in EEPROM whether the Arduino reset (brownout) or lost power.
//
//  1. Upload with the laptop, open Serial Monitor (115200).
//     Within 5 s, type r + Enter to zero the counters.
//  2. Unplug the laptop. Rover on a box or open floor. Battery ON.
//     Plug the power bank into the Arduino's USB port.
//     It waits 5 s, then runs 10 motor cycles (~80 s) and stops.
//  3. Unplug the power bank, plug the laptop back in, open Serial Monitor:
//     it prints what happened during the power bank run.
// ============================================================
#include <EEPROM.h>

struct Motor { int en, in1, in2; bool reversed; };
Motor motors[4] = {
  {2,  7,  8,  true },   // M1 Front-Right
  {3,  9,  10, true },   // M2 Front-Left
  {4,  11, 12, false},   // M3 Back-Right
  {5,  13, 14, true }    // M4 Back-Left
};
int LEFT[2]  = {1, 3};
int RIGHT[2] = {0, 2};

const int TRIG_FL = 22, ECHO_FL = 19;   // FrontL
const int TRIG_FR = 27, ECHO_FR = 25;   // FrontR
const int SPEED = 180;
const int CYCLES = 10;

// EEPROM layout
const int ADDR_BOOTS = 0;      // total boots since last reset of counters
const int ADDR_CYCLES = 2;     // cycles finished in the current run
const int ADDR_PREV = 4;       // cycles finished in the previous run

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
  unsigned long t = pulseIn(echo, HIGH, 6000UL);   // up to ~40 in
  float d = t / 148.1;
  return (t == 0 || d < 0.8) ? -1 : d;
}

// Soft start, run for ms, stop. Forward moves stop early if something is within 10 in.
void move(int l, int r, unsigned long ms, bool checkFront) {
  for (int k = 1; k <= 10; k++) { drive(l * k / 10, r * k / 10); delay(20); }
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (checkFront) {
      float a = readIn(TRIG_FL, ECHO_FL); delay(5);
      float b = readIn(TRIG_FR, ECHO_FR);
      if ((a > 0 && a < 10) || (b > 0 && b < 10)) break;
    }
    delay(20);
  }
  stopAll();
  delay(600);
}

void setup() {
  Serial.begin(115200);
  for (auto &m : motors) { pinMode(m.en, OUTPUT); pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT); }
  stopAll();
  pinMode(TRIG_FL, OUTPUT); pinMode(ECHO_FL, INPUT);
  pinMode(TRIG_FR, OUTPUT); pinMode(ECHO_FR, INPUT);

  int boots = 0, cycles = 0, prev = 0;
  EEPROM.get(ADDR_BOOTS, boots);
  EEPROM.get(ADDR_CYCLES, cycles);
  if (boots < 0 || boots > 1000) boots = 0;          // fresh EEPROM
  if (cycles < 0 || cycles > CYCLES) cycles = 0;

  Serial.println(F("\n===== POWER BANK TEST ====="));
  Serial.print(F("Boots since counters were zeroed (including this one): ")); Serial.println(boots + 1);
  Serial.print(F("Motor cycles finished in the PREVIOUS run: ")); Serial.print(cycles);
  Serial.print(F(" / ")); Serial.println(CYCLES);
  Serial.println(F("Type r + Enter within 5 s to zero the counters."));

  prev = cycles;
  EEPROM.put(ADDR_PREV, prev);
  EEPROM.put(ADDR_BOOTS, boots + 1);
  EEPROM.put(ADDR_CYCLES, 0);

  unsigned long t0 = millis();
  while (millis() - t0 < 5000) {
    if (Serial.available() && Serial.read() == 'r') {
      EEPROM.put(ADDR_BOOTS, 0);
      EEPROM.put(ADDR_CYCLES, 0);
      Serial.println(F("Counters zeroed. Now unplug the laptop and run on the power bank."));
      while (1) {}                                  // don't move the motors on the laptop
    }
  }

  Serial.println(F("Running motor cycles..."));
  for (int c = 1; c <= CYCLES; c++) {
    move( SPEED,  SPEED, 1500, true);    // forward
    move(-SPEED, -SPEED, 1500, false);   // backward
    move(-SPEED,  SPEED, 1000, false);   // spin left
    move( SPEED, -SPEED, 1000, false);   // spin right
    EEPROM.put(ADDR_CYCLES, c);
    Serial.print(F("cycle ")); Serial.println(c);
  }
  Serial.println(F("Done. Unplug, reconnect the laptop and read the results."));
}

void loop() {}
