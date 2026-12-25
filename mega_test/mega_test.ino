// Hardware test for the swarmly robot (Arduino Mega 2560).
// KEEP THE WHEELS OFF THE GROUND for motor tests.
// Serial: 115200. Type a letter and press Enter. Motors never run by themselves.

#include <Wire.h>

// Left motor = OUT1/OUT2, right motor = OUT3/OUT4
const byte ENA = 5, IN1 = 22, IN2 = 23;
const byte ENB = 6, IN3 = 24, IN4 = 25;
const byte LEFT_A = 2, LEFT_B = 18, RIGHT_A = 3, RIGHT_B = 19;
const byte TRIG[3] = {30, 32, 34};
const byte ECHO[3] = {31, 33, 35};
const byte MPU = 0x68;

const int TEST_SPEED = 150;             // 0-255
const unsigned long TEST_MS = 1500;
const long MIN_COUNTS = 20;             // fewer than this = "did not move"

volatile long leftCount = 0, rightCount = 0;
volatile byte leftState = 0, rightState = 0;

// Quadrature table, index = (old state << 2) | new state
const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

byte readPair(byte a, byte b) { return (digitalRead(a) << 1) | digitalRead(b); }

void leftISR() {
  byte s = readPair(LEFT_A, LEFT_B);
  leftCount += QUAD[(leftState << 2) | s];
  leftState = s;
}

void rightISR() {
  byte s = readPair(RIGHT_A, RIGHT_B);
  rightCount += QUAD[(rightState << 2) | s];
  rightState = s;
}

void getCounts(long &l, long &r) {
  noInterrupts();
  l = leftCount;
  r = rightCount;
  interrupts();
}

void resetCounts() {
  noInterrupts();
  leftCount = 0;
  rightCount = 0;
  interrupts();
}

void drive(byte en, byte inA, byte inB, int speed) {
  digitalWrite(inA, speed > 0);
  digitalWrite(inB, speed < 0);
  analogWrite(en, abs(speed));
}

void motors(int left, int right) {
  drive(ENA, IN1, IN2, left);
  drive(ENB, IN3, IN4, right);
}

// True if a key was typed (ignores the Enter that follows a command).
bool keyPressed() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n') return true;
  }
  return false;
}

void judge(const __FlashStringHelper *name, int speed, long own) {
  Serial.print(F("  "));
  Serial.print(name);
  Serial.print(F(" encoder: "));
  Serial.print(own);
  if (labs(own) < MIN_COUNTS) {
    Serial.println(F("  FAIL - no counts. Did the wheel spin? No: check 3S battery/motor wires. Yes: check encoder wires."));
  } else if ((own > 0) == (speed > 0)) {
    Serial.println(F("  OK"));
  } else {
    Serial.println(F("  REVERSED - note this down, fixable in code."));
  }
}

void motorTest(int left, int right) {
  resetCounts();
  Serial.println(F("Running... (any key + Enter stops)"));
  motors(left, right);
  unsigned long start = millis();
  bool stopped = false;
  while (millis() - start < TEST_MS) {
    if (keyPressed()) { stopped = true; break; }
  }
  motors(0, 0);
  if (stopped) { Serial.println(F("STOPPED")); return; }
  delay(300);
  long l, r;
  getCounts(l, r);
  if (left) judge(F("Left"), left, l);
  if (right) judge(F("Right"), right, r);
  if (left && !right && labs(r) >= MIN_COUNTS) Serial.println(F("  WARNING: right encoder counted too - motors or encoders may be swapped."));
  if (right && !left && labs(l) >= MIN_COUNTS) Serial.println(F("  WARNING: left encoder counted too - motors or encoders may be swapped."));
}

void encoderTest() {
  resetCounts();
  Serial.println(F("Turn ONE wheel by hand exactly 10 full turns, forward. Any key + Enter ends."));
  Serial.println(F("Counts per turn = final number / 10"));
  while (!keyPressed()) {
    long l, r;
    getCounts(l, r);
    Serial.print(F("  left "));
    Serial.print(l);
    Serial.print(F("   right "));
    Serial.println(r);
    delay(500);
  }
  Serial.println(F("Done"));
}

bool mpuWrite(byte reg, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool gyroZ(int16_t &z) {
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (byte)2) != 2) return false;
  byte hi = Wire.read();
  byte lo = Wire.read();
  z = (int16_t)((hi << 8) | lo);
  return true;
}

void mpuTest() {
  // Wake up, light filtering, +-250 deg/s (131 counts per deg/s)
  if (!mpuWrite(0x6B, 0) || !mpuWrite(0x1A, 3) || !mpuWrite(0x1B, 0)) {
    Serial.println(F("  FAIL - MPU6050 not found at 0x68. Check SDA 20, SCL 21, VCC, GND."));
    return;
  }
  Serial.println(F("Keep the robot STILL..."));
  delay(1000);
  float bias = 0;
  int16_t z;
  for (int i = 0; i < 300; i++) {
    if (!gyroZ(z)) { Serial.println(F("  FAIL - read error")); return; }
    bias += z / 300.0;
    delay(3);
  }
  Serial.println(F("Now turn the robot 90 degrees to the RIGHT by hand (10 seconds)."));
  float angle = 0;
  unsigned long start = millis(), last = micros(), shown = 0;
  while (millis() - start < 10000 && !keyPressed()) {
    if (!gyroZ(z)) { Serial.println(F("  FAIL - read error")); return; }
    unsigned long now = micros();
    angle += (z - bias) / 131.0 * (now - last) / 1000000.0;
    last = now;
    if (millis() - shown >= 500) {
      shown = millis();
      Serial.print(F("  angle "));
      Serial.println(angle, 1);
    }
    delay(3);
  }
  Serial.println(F("Done. Expect about 90 or -90; note the sign."));
}

void ultrasonicTest() {
  Serial.println(F("Move your hand in front of each sensor. Any key + Enter ends."));
  while (!keyPressed()) {
    for (byte i = 0; i < 3; i++) {
      digitalWrite(TRIG[i], LOW);
      delayMicroseconds(3);
      digitalWrite(TRIG[i], HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG[i], LOW);
      unsigned long us = pulseIn(ECHO[i], HIGH, 25000UL);
      Serial.print(F("  S"));
      Serial.print(i + 1);
      Serial.print(F(": "));
      if (us) { Serial.print(us / 58.0, 1); Serial.print(F(" cm")); }
      else Serial.print(F("no echo"));
      delay(40);
    }
    Serial.println();
    delay(300);
  }
  Serial.println(F("Done"));
}

void help() {
  Serial.println();
  Serial.println(F("=== SWARMLY HARDWARE TEST ==="));
  Serial.println(F("WHEELS OFF THE GROUND for motor tests!"));
  Serial.println(F("  e  encoders (turn wheels by hand)"));
  Serial.println(F("  g  gyro (MPU6050)"));
  Serial.println(F("  u  ultrasonic sensors"));
  Serial.println(F("  1  left motor forward     2  left motor backward"));
  Serial.println(F("  3  right motor forward    4  right motor backward"));
  Serial.println(F("  5  both motors forward"));
  Serial.println(F("  h  show this menu"));
}

void setup() {
  const byte outs[] = {ENA, IN1, IN2, ENB, IN3, IN4, TRIG[0], TRIG[1], TRIG[2]};
  for (byte p : outs) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
  for (byte p : ECHO) pinMode(p, INPUT);
  const byte enc[] = {LEFT_A, LEFT_B, RIGHT_A, RIGHT_B};
  for (byte p : enc) pinMode(p, INPUT_PULLUP);

  leftState = readPair(LEFT_A, LEFT_B);
  rightState = readPair(RIGHT_A, RIGHT_B);
  attachInterrupt(digitalPinToInterrupt(LEFT_A), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_B), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_B), rightISR, CHANGE);

  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // a loose I2C wire must not freeze the program
  help();
}

void loop() {
  if (!Serial.available()) return;
  switch (Serial.read()) {
    case 'e': encoderTest(); break;
    case 'g': mpuTest(); break;
    case 'u': ultrasonicTest(); break;
    case '1': motorTest(TEST_SPEED, 0); break;
    case '2': motorTest(-TEST_SPEED, 0); break;
    case '3': motorTest(0, TEST_SPEED); break;
    case '4': motorTest(0, -TEST_SPEED); break;
    case '5': motorTest(TEST_SPEED, TEST_SPEED); break;
    case 'h': help(); break;
    default: break;
  }
}
