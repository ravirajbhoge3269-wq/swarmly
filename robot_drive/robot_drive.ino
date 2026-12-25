// Drive firmware for the swarmly robot (Arduino Mega 2560).
//
// Serial 115200, one command per line:
//   M <cm>    drive straight (+ forward, - backward)
//   T <deg>   turn on the spot (+ right, - left)
//   S         stop now
//   P         ping
//   D <deg> <cm/s> <ms>   dance: snap to this heading (counted from the first D) while
//             driving at this speed. Answers at once; send the next D before <ms> is over.
//             After a fault D is refused until S.
//   I         info: heading, encoder counts, front distance
// M and T answer once, when finished: "OK <actual>" or "ERR <reason> <actual>".

#include <Wire.h>

const byte ENA = 5, IN1 = 22, IN2 = 23;   // left motor
const byte ENB = 6, IN3 = 24, IN4 = 25;   // right motor
const byte LEFT_A = 2, LEFT_B = 18, RIGHT_A = 3, RIGHT_B = 19;
const byte TRIG = 30, ECHO = 31;
const byte MPU = 0x68;

// --- Tune these if distances are off ---
const float COUNTS_PER_CM = 104.8;   // 2157 counts per turn, 65.5 mm wheel
const float TRACK_CM = 22.4;         // distance between wheels
const float GYRO_SIGN = -1;          // makes a right turn positive

const float MAX_SPEED = 15;          // cm/s
const float MIN_SPEED = 4;
const float ACCEL = 25;              // cm/s^2
const float MAX_TURN = 70;           // deg/s
const float MIN_TURN = 20;
const float TURN_TOLERANCE = 1.0;    // deg
const float OBSTACLE_CM = 12;
const int MAX_PWM = 200;

const float DANCE_TURN = 200;        // deg/s
const float DANCE_WHEEL = 40;        // cm/s, limit per wheel
const float DANCE_ACCEL = 300;       // cm/s^2, softens the current peaks when reversing
const int DANCE_PWM = 240;

// Wheel speed control: PWM from counts/s
const float FF_OFFSET = 35, FF_GAIN = 0.035, KP = 0.03, KI = 0.4;

const unsigned long LOOP_US = 10000;

volatile long leftCount = 0, rightCount = 0;   // forward = positive on both
volatile byte leftState = 0, rightState = 0;
const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

struct Wheel { long last; float speed, integral; };
Wheel leftWheel = {0, 0, 0}, rightWheel = {0, 0, 0};

enum { IDLE, MOVING, TURNING, BRAKING, DANCING };
byte mode = IDLE;
bool lastWasTurn = false;
const char *failReason = NULL;       // NULL = success
bool replyPending = false;

float yaw = 0, targetYaw = 0;        // degrees, right = positive
float gyroBias = 0;
bool gyroReady = false;
byte gyroErrors = 0;

float danceDeg = 0, danceSpeed = 0, danceLeft = 0, danceRight = 0;
unsigned long danceUntil = 0;
const char *danceFault = NULL;

float goalCm = 0, rampSpeed = 0, startYaw = 0;
long startLeft = 0, startRight = 0;
unsigned long startMs = 0, limitMs = 0, brakeMs = 0, inToleranceMs = 0;
unsigned long leftOkMs = 0, rightOkMs = 0;
float frontCm = 999;
byte closeReads = 0;
char line[24];
byte lineLen = 0;

byte readPair(byte a, byte b) { return (digitalRead(a) << 1) | digitalRead(b); }

void leftISR() {
  byte s = readPair(LEFT_A, LEFT_B);
  leftCount += QUAD[(leftState << 2) | s];
  leftState = s;
}

void rightISR() {                    // mirrored motor, so the sign is flipped
  byte s = readPair(RIGHT_A, RIGHT_B);
  rightCount -= QUAD[(rightState << 2) | s];
  rightState = s;
}

void getCounts(long &l, long &r) {
  noInterrupts();
  l = leftCount;
  r = rightCount;
  interrupts();
}

void drive(byte en, byte inA, byte inB, int pwm) {
  digitalWrite(inA, pwm > 0);
  digitalWrite(inB, pwm < 0);
  analogWrite(en, abs(pwm));
}

void motorsOff() { drive(ENA, IN1, IN2, 0); drive(ENB, IN3, IN4, 0); }

void motorsBrake() {                 // both inputs low + enabled = short the motor
  drive(ENA, IN1, IN2, 0);
  drive(ENB, IN3, IN4, 0);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

bool mpuWrite(byte reg, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool gyroRate(float &degPerSec) {
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (byte)2) != 2) return false;
  byte hi = Wire.read();
  byte lo = Wire.read();
  degPerSec = GYRO_SIGN * (int16_t)((hi << 8) | lo) / 65.5;
  return true;
}

// Robot must be still. Retries if it is being moved.
bool calibrateGyro() {
  if (!mpuWrite(0x6B, 0) || !mpuWrite(0x1A, 3) || !mpuWrite(0x1B, 0x08)) return false;
  delay(100);
  for (byte attempt = 0; attempt < 5; attempt++) {
    float sum = 0, lo = 1e6, hi = -1e6, v;
    for (int i = 0; i < 200; i++) {
      if (!gyroRate(v)) return false;
      sum += v;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
      delay(4);
    }
    if (hi - lo < 3) { gyroBias = sum / 200; return true; }
  }
  return false;
}

float travelledCm() {
  long l, r;
  getCounts(l, r);
  return ((l - startLeft) + (r - startRight)) / 2.0 / COUNTS_PER_CM;
}

void stopWith(const char *reason) {
  motorsBrake();
  lastWasTurn = (mode == TURNING || mode == DANCING);
  if (mode == DANCING) danceFault = reason;
  failReason = reason;
  replyPending = true;
  brakeMs = millis();
  mode = BRAKING;
}

void begin(byte newMode) {
  getCounts(startLeft, startRight);
  leftWheel.last = startLeft;
  rightWheel.last = startRight;
  leftWheel.speed = leftWheel.integral = 0;
  rightWheel.speed = rightWheel.integral = 0;
  startYaw = yaw;
  rampSpeed = 0;
  closeReads = 0;
  inToleranceMs = 0;
  startMs = leftOkMs = rightOkMs = millis();
  // Keep the planned heading so small errors do not add up,
  // unless somebody picked the robot up and moved it.
  if (fabs(yaw - targetYaw) > 8) targetYaw = yaw;
  mode = newMode;
}

int wheelPwm(Wheel &w, float target, long count, float dt) {
  float v = (count - w.last) / dt;
  w.last = count;
  w.speed += 0.4 * (v - w.speed);
  if (target == 0) { w.integral = 0; return 0; }
  float err = target - w.speed;
  w.integral = constrain(w.integral + KI * err * dt, -120.0, 120.0);
  float pwm = (target > 0 ? FF_OFFSET : -FF_OFFSET) + FF_GAIN * target + KP * err + w.integral;
  if ((pwm > 0) != (target > 0)) return 0;
  int limit = mode == DANCING ? DANCE_PWM : MAX_PWM;
  return constrain((int)pwm, -limit, limit);
}

// Wheel speeds in cm/s. Returns false if a wheel is commanded but not turning.
bool setWheels(float left, float right, float dt) {
  long l, r;
  getCounts(l, r);
  drive(ENA, IN1, IN2, wheelPwm(leftWheel, left * COUNTS_PER_CM, l, dt));
  drive(ENB, IN3, IN4, wheelPwm(rightWheel, right * COUNTS_PER_CM, r, dt));
  unsigned long now = millis();
  if (left == 0 || fabs(leftWheel.speed) > 60) leftOkMs = now;
  if (right == 0 || fabs(rightWheel.speed) > 60) rightOkMs = now;
  return now - leftOkMs < 800 && now - rightOkMs < 800;
}

void updateMove(float dt) {
  float dir = goalCm > 0 ? 1 : -1;
  float remaining = fabs(goalCm) - dir * travelledCm();
  float headingError = targetYaw - yaw;
  if (remaining < 0.3) { stopWith(NULL); return; }
  if (dir > 0 && closeReads >= 2) { stopWith("obstacle"); return; }
  if (fabs(headingError) > 25) { stopWith("heading"); return; }

  rampSpeed = min(rampSpeed + ACCEL * dt, MAX_SPEED);
  float v = min(rampSpeed, (float)sqrt(2 * ACCEL * remaining));
  v = max(v, MIN_SPEED);
  float steer = constrain(0.6 * headingError, -v * 0.4, v * 0.4);
  if (!setWheels(dir * v + steer, dir * v - steer, dt)) stopWith("stall");
}

void updateTurn(float dt) {
  float remaining = targetYaw - yaw;
  long l, r;
  getCounts(l, r);
  // Wheels and gyro must agree, otherwise we could spin forever
  float wheelDeg = ((l - startLeft) - (r - startRight)) / COUNTS_PER_CM / TRACK_CM * 57.2958;
  if (fabs(wheelDeg) > 25 && (yaw - startYaw) / wheelDeg < 0.3) { stopWith("gyro"); return; }

  if (fabs(remaining) < TURN_TOLERANCE) {
    setWheels(0, 0, dt);
    motorsBrake();
    if (!inToleranceMs) inToleranceMs = millis();
    if (millis() - inToleranceMs > 200) stopWith(NULL);
    return;
  }
  inToleranceMs = 0;
  rampSpeed = min(rampSpeed + 200 * dt, MAX_TURN);
  float rate = constrain((float)(3.5 * fabs(remaining)), MIN_TURN, max(rampSpeed, MIN_TURN));
  float v = rate / 57.2958 * TRACK_CM / 2;
  if (remaining < 0) v = -v;
  if (!setWheels(v, -v, dt)) stopWith("stall");
}

float approach(float now, float goal, float step) {
  return now + constrain(goal - now, -step, step);
}

void updateDance(float dt) {
  if ((long)(millis() - danceUntil) > 0) { stopWith(NULL); return; }     // the Pi went quiet
  if (danceSpeed > 0 && closeReads >= 2) { stopWith("obstacle"); return; }
  float remaining = startYaw + danceDeg - yaw;
  float rate = fabs(remaining) < 3 ? 0 : constrain(9 * remaining, -DANCE_TURN, DANCE_TURN);
  float turn = rate / 57.2958 * TRACK_CM / 2;
  float left = approach(danceLeft, constrain(danceSpeed + turn, -DANCE_WHEEL, DANCE_WHEEL), DANCE_ACCEL * dt);
  float right = approach(danceRight, constrain(danceSpeed - turn, -DANCE_WHEEL, DANCE_WHEEL), DANCE_ACCEL * dt);
  if (left * danceLeft <= 0) leftWheel.integral = 0;                     // changing direction
  if (right * danceRight <= 0) rightWheel.integral = 0;
  danceLeft = left;
  danceRight = right;
  if (!setWheels(left, right, dt)) stopWith("stall");
}

void handleDance() {
  char *p = line + 1, *end;
  float v[3];
  for (byte i = 0; i < 3; i++) {
    v[i] = strtod(p, &end);
    if (end == p) { Serial.println(F("ERR value")); return; }
    p = end;
  }
  if (*p || !(fabs(v[0]) <= 3600) || !(fabs(v[1]) <= 30) || !(v[2] >= 50 && v[2] <= 1000)) {
    Serial.println(F("ERR value"));
    return;
  }
  if (danceFault) { Serial.print(F("ERR ")); Serial.println(danceFault); return; }
  if (mode != IDLE && mode != DANCING) { Serial.println(F("ERR busy")); return; }
  if (!gyroReady) { Serial.println(F("ERR gyro")); return; }
  if (mode == IDLE) { begin(DANCING); danceLeft = danceRight = 0; }
  danceDeg = v[0];
  danceSpeed = v[1];
  danceUntil = millis() + (unsigned long)v[2];
  Serial.println(F("OK"));
}

void updateGyro(float dt) {
  float rate;
  if (!gyroRate(rate)) {
    if (gyroErrors < 255) gyroErrors++;
    if (gyroErrors >= 5) {
      gyroReady = false;
      if (mode == MOVING || mode == TURNING || mode == DANCING) stopWith("gyro");
    }
    return;
  }
  gyroErrors = 0;
  rate -= gyroBias;
  if (mode == IDLE && fabs(rate) < 0.5) gyroBias += 0.002 * rate;   // follow slow drift
  else yaw += rate * dt;
}

void updateSonar() {
  static unsigned long last = 0;
  if (millis() - last < 60 || digitalRead(ECHO)) return;
  last = millis();
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  // This sensor needs 2.2 ms before its echo starts; 6 ms in total sees up to about 60 cm
  unsigned long us = pulseIn(ECHO, HIGH, 6000);
  frontCm = us ? us / 58.0 : 999;
  if (frontCm < OBSTACLE_CM) { if (closeReads < 255) closeReads++; }
  else closeReads = 0;
}

void handleLine() {
  char cmd = line[0];
  if (cmd == 'S' && !line[1]) {
    motorsBrake();
    replyPending = false;
    danceFault = NULL;
    brakeMs = millis();
    mode = BRAKING;
    targetYaw = yaw;
    Serial.println(F("OK stopped"));
    return;
  }
  if (cmd == 'P' && !line[1]) { Serial.println(F("OK")); return; }
  if (cmd == 'I' && !line[1]) {
    long l, r;
    getCounts(l, r);
    Serial.print(F("OK yaw=")); Serial.print(yaw, 1);
    Serial.print(F(" left=")); Serial.print(l);
    Serial.print(F(" right=")); Serial.print(r);
    Serial.print(F(" front=")); Serial.print(frontCm, 0);
    Serial.print(F(" gyro=")); Serial.print(gyroReady);
    Serial.print(F(" mode=")); Serial.println(mode);
    return;
  }
  if (cmd == 'D' && line[1] == ' ') { handleDance(); return; }
  if ((cmd != 'M' && cmd != 'T') || line[1] != ' ') { Serial.println(F("ERR command")); return; }
  char *end;
  float value = strtod(line + 2, &end);
  // Written so that NaN is rejected too
  if (end == line + 2 || *end || !(fabs(value) <= (cmd == 'M' ? 300 : 360))) {
    Serial.println(F("ERR value"));
    return;
  }
  if (mode != IDLE) { Serial.println(F("ERR busy")); return; }
  if (!gyroReady) gyroReady = calibrateGyro();
  if (!gyroReady) { Serial.println(F("ERR gyro 0.0")); return; }
  if (cmd == 'M') {
    begin(MOVING);
    goalCm = value;
    limitMs = 3000 + fabs(value) * 200;
  } else {
    begin(TURNING);
    targetYaw += value;
    limitMs = 3000 + fabs(value) * 40;
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen == sizeof(line)) Serial.println(F("ERR command"));
      else if (lineLen) { line[lineLen] = 0; handleLine(); }
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = sizeof(line);        // too long: ignore until end of line
    }
  }
}

void setup() {
  const byte outs[] = {ENA, IN1, IN2, ENB, IN3, IN4, TRIG};
  for (byte p : outs) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
  pinMode(ECHO, INPUT);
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
  Wire.setWireTimeout(3000, true);
  gyroReady = calibrateGyro();
  Serial.println(gyroReady ? F("READY") : F("READY no-gyro"));
}

void loop() {
  static unsigned long last = micros();
  readSerial();
  unsigned long now = micros();
  if (now - last < LOOP_US) return;
  float dt = (now - last) / 1000000.0;
  last = now;
  if (dt > 0.1) dt = LOOP_US / 1000000.0;   // after a pause such as calibration

  if (gyroReady) updateGyro(dt);
  updateSonar();
  if ((mode == MOVING || mode == TURNING) && millis() - startMs > limitMs) stopWith("timeout");
  if (mode == MOVING) updateMove(dt);
  else if (mode == TURNING) updateTurn(dt);
  else if (mode == DANCING) updateDance(dt);
  else if (mode == BRAKING && millis() - brakeMs > 250) {
    motorsOff();
    mode = IDLE;
    if (replyPending) {
      replyPending = false;
      if (failReason) { Serial.print(F("ERR ")); Serial.print(failReason); Serial.print(' '); }
      else Serial.print(F("OK "));
      Serial.println(lastWasTurn ? yaw - startYaw : travelledCm(), 1);
    }
  }
}
