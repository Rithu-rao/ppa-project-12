/*
  ===========================================================================
  Maze robot firmware v2  |  ESP32-S3  |  Arduino-ESP32 core 3.0.0 or newer
  ===========================================================================
  Hardware: HC-SR04 on an SG90 servo, generic dual H-bridge (IN1/IN2/PWM per
  side, optional STBY), two TT motors in parallel per side. No encoders.

  No external libraries needed. The servo is driven straight from the LEDC
  PWM hardware (no ESP32Servo), so it cannot clash with the motor PWM.

  Serial protocol, 115200 baud, newline terminated
  -------------------------------------------------
  Commands from the laptop:
    PING                 -> PONG
    SCAN                 -> SCAN,left_cm,front_cm,right_cm
    F / L / R / B        -> one cell (L/R/B turn first). Needs a SCAN within
                            the last 8 s, otherwise ERR,SCAN_REQUIRED.
                            Replies: DONE,<cmd> | BLOCKED,<cmd>,<cm> | STOPPED,<cmd>
    TURN L|R|B           -> rotate only. Reply: DONE,TURN L
    STOP                 -> stops at once. Reply: DONE,STOP
  Calibration helpers (use the Arduino Serial Monitor, line ending = Newline):
    RAW F | RAW L | RAW R | RAW B   timed move/turn with NO sensor checks
    GET                  -> CFG,cell,turn90,turn180,speed,tspeed,ltrim,rtrim
    SET <KEY> <value>    KEY = CELL TURN90 TURN180 SPEED TSPEED LTRIM RTRIM
    SAVE                 -> store the current values in flash (kept after reboot)

  Safety built in
  ---------------
  * Motors only run inside a command and every loop is time-bounded.
  * Obstacle check before AND during every forward move.
  * Soft-start ramp (reduces battery sag / brown-outs when motors start).
  * Stops early when it sees the end wall of the cell, so drift in the
    forward direction does not accumulate.
  * STOP is honoured at any moment during a motion.
*/

#include <Arduino.h>
#include <Preferences.h>

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "Install Arduino-ESP32 core 3.0.0 or newer (Boards Manager > esp32 by Espressif)."
#endif

// ============================================================================
// PINS  (check that these GPIOs are exposed on YOUR ESP32-S3 board)
// ============================================================================
constexpr int TRIG_PIN  = 4;
constexpr int ECHO_PIN  = 5;     // through the 1k / 2k divider!
constexpr int SERVO_PIN = 6;

constexpr int LEFT_IN1  = 7;
constexpr int LEFT_IN2  = 8;
constexpr int LEFT_PWM  = 9;
constexpr int RIGHT_IN1 = 10;
constexpr int RIGHT_IN2 = 11;
constexpr int RIGHT_PWM = 12;

constexpr bool USE_STBY_PIN = true;   // false if your driver has no STBY pin
constexpr int  STBY_PIN     = 13;

constexpr bool LEFT_MOTOR_INVERT  = false;   // flip if the left side runs backwards
constexpr bool RIGHT_MOTOR_INVERT = false;

// ============================================================================
// MAZE GEOMETRY / SENSOR MOUNTING
// ============================================================================
constexpr float CELL_CM = 30.0f;
// How far the sensor sits IN FRONT of the robot's centre (cm). 0 if it is
// mounted over the middle of the chassis.
constexpr float SENSOR_FORWARD_OFFSET_CM = 0.0f;
// Rough distance the robot coasts after the motors are cut.
constexpr float STOP_LAG_CM = 2.0f;

// Wall straight ahead before moving (robot at a cell centre sees ~15 cm).
constexpr float FRONT_WALL_CM   = CELL_CM * 0.75f - SENSOR_FORWARD_OFFSET_CM;
// While driving: "I have reached the wall at the far end of the cell".
constexpr float FRONT_ARRIVE_CM = CELL_CM * 0.5f - SENSOR_FORWARD_OFFSET_CM - STOP_LAG_CM;
// The arrival check only counts after this fraction of the cell time; earlier
// than that, a close wall means "something unexpected is in the way".
constexpr float ARRIVE_MIN_FRACTION = 0.55f;

constexpr float SIDE_WALL_MAX_CM = 22.0f;   // side reading below this = wall present
constexpr float SIDE_WALL_MIN_CM = 4.0f;
constexpr float SIDE_TARGET_CM   = CELL_CM * 0.5f;

// ============================================================================
// SERVO
// ============================================================================
// If left/right look swapped on the laptop map, swap these two numbers.
constexpr int SERVO_LEFT_DEG  = 150;
constexpr int SERVO_FRONT_DEG = 90;
constexpr int SERVO_RIGHT_DEG = 30;
constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2400;
constexpr int SERVO_BASE_SETTLE_MS = 80;
constexpr float SERVO_MS_PER_DEG   = 2.6f;

// ============================================================================
// ULTRASONIC
// ============================================================================
constexpr uint32_t ECHO_TIMEOUT_US = 12000UL;   // ~2 m is plenty for a maze
constexpr float    NO_ECHO_CM      = 400.0f;    // value reported when nothing is heard
constexpr uint16_t SAMPLE_GAP_MS   = 30;

// ============================================================================
// MOTORS / MOVEMENT (defaults; tune live with SET ... / SAVE)
// ============================================================================
constexpr uint32_t MOTOR_PWM_HZ   = 20000;
constexpr uint8_t  MOTOR_PWM_BITS = 8;
constexpr int      PWM_MAX        = 255;

constexpr int RAMP_STEPS   = 4;       // soft start
constexpr int RAMP_STEP_MS = 15;

constexpr bool     ACTIVE_BRAKE = false;   // true only if your driver brakes with IN1=IN2=HIGH
constexpr uint16_t BRAKE_MS     = 40;

constexpr uint16_t TURN_SETTLE_MS = 150;
constexpr uint16_t POLL_GAP_MS    = 8;

constexpr bool  ENABLE_SIDE_CENTERING = true;
constexpr float CENTER_AT_FRACTION    = 0.40f;   // do one side-scan after 40 % of the cell
constexpr float CENTER_KP             = 1.4f;
constexpr int   CENTER_MAX_CORRECTION = 30;

constexpr bool     RETREAT_ON_BLOCK = true;
constexpr uint32_t SCAN_VALID_MS    = 8000UL;

// final creep toward the end wall so every cell stops at the same distance
constexpr bool     ENABLE_FINAL_APPROACH = true;
constexpr int      CREEP_SPEED  = 110;
constexpr uint32_t CREEP_MAX_MS = 700;

// LEDC channels. Channels 0 and 1 share timer 0 (same 20 kHz); channel 2 uses
// timer 1 (50 Hz servo). Do not change unless you know why.
constexpr uint8_t  CH_LEFT  = 0;
constexpr uint8_t  CH_RIGHT = 1;
constexpr uint8_t  CH_SERVO = 2;
constexpr uint32_t SERVO_HZ   = 50;
constexpr uint8_t  SERVO_BITS = 14;

// ============================================================================
// STATE
// ============================================================================
struct Tunables {
  int cellMs    = 900;
  int turn90Ms  = 360;
  int turn180Ms = 720;
  int baseSpeed = 155;
  int turnSpeed = 155;
  int leftTrim  = 0;
  int rightTrim = 0;
} cfg;

enum MoveResult : uint8_t { MOVE_DONE, MOVE_BLOCKED, MOVE_STOPPED };

Preferences prefs;
String rxBuf;
bool pwmOk = false;
bool haveFreshScan = false;
uint32_t lastScanAtMs = 0;
float lastLeftCm  = NO_ECHO_CM;
float lastFrontCm = NO_ECHO_CM;
float lastRightCm = NO_ECHO_CM;
int servoDeg = -1;

// ============================================================================
// SETTINGS (flash)
// ============================================================================
void loadSettings() {
  if (!prefs.begin("maze", false)) return;
  cfg.cellMs    = prefs.getInt("cell",    cfg.cellMs);
  cfg.turn90Ms  = prefs.getInt("turn90",  cfg.turn90Ms);
  cfg.turn180Ms = prefs.getInt("turn180", cfg.turn180Ms);
  cfg.baseSpeed = prefs.getInt("speed",   cfg.baseSpeed);
  cfg.turnSpeed = prefs.getInt("tspeed",  cfg.turnSpeed);
  cfg.leftTrim  = prefs.getInt("ltrim",   cfg.leftTrim);
  cfg.rightTrim = prefs.getInt("rtrim",   cfg.rightTrim);
  prefs.end();
}

bool saveSettings() {
  if (!prefs.begin("maze", false)) return false;
  prefs.putInt("cell",    cfg.cellMs);
  prefs.putInt("turn90",  cfg.turn90Ms);
  prefs.putInt("turn180", cfg.turn180Ms);
  prefs.putInt("speed",   cfg.baseSpeed);
  prefs.putInt("tspeed",  cfg.turnSpeed);
  prefs.putInt("ltrim",   cfg.leftTrim);
  prefs.putInt("rtrim",   cfg.rightTrim);
  prefs.end();
  return true;
}

// ============================================================================
// SERVO (direct LEDC, no library)
// ============================================================================
void servoWriteDeg(int deg) {
  deg = constrain(deg, 0, 180);
  const long us = SERVO_MIN_US + (long)(SERVO_MAX_US - SERVO_MIN_US) * deg / 180;
  const uint32_t duty = (uint32_t)(((uint64_t)us * (1UL << SERVO_BITS)) / 20000ULL);
  ledcWrite(SERVO_PIN, duty);
}

void setServo(int deg) {
  deg = constrain(deg, 0, 180);
  const int delta = (servoDeg < 0) ? 180 : abs(deg - servoDeg);
  if (delta == 0) return;
  servoWriteDeg(deg);
  servoDeg = deg;
  delay(SERVO_BASE_SETTLE_MS + (int)(delta * SERVO_MS_PER_DEG));
}

// ============================================================================
// ULTRASONIC
// ============================================================================
float pingOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return NO_ECHO_CM;
  float cm = (float)us * 0.0343f * 0.5f;
  if (!(cm > 0.0f)) return NO_ECHO_CM;
  if (cm > NO_ECHO_CM) cm = NO_ECHO_CM;
  return cm;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

float pingMedian() {
  const float a = pingOnce();
  delay(SAMPLE_GAP_MS);
  const float b = pingOnce();
  delay(SAMPLE_GAP_MS);
  const float c = pingOnce();
  return median3(a, b, c);
}

// ============================================================================
// SERIAL INPUT
// ============================================================================
bool readLine(String &out) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n') {
      out = rxBuf;
      rxBuf = "";
      out.trim();
      return out.length() > 0;
    }
    if (c != '\r') {
      if (rxBuf.length() < 80) rxBuf += c;
      else rxBuf = "";            // discard an overlong, malformed line
    }
  }
  return false;
}

// True if a STOP command arrived. Any other text received during a motion is dropped.
bool stopRequested() {
  String line;
  while (readLine(line)) {
    line.toUpperCase();
    if (line == "STOP") return true;
  }
  return false;
}

// Wait ms milliseconds while watching for STOP. false = STOP received.
bool runFor(uint32_t ms) {
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (stopRequested()) return false;
    delay(2);
  }
  return true;
}

// ============================================================================
// MOTORS
// ============================================================================
void writeSide(int in1, int in2, int pwmPin, int v, bool invert) {
  if (invert) v = -v;
  v = constrain(v, -PWM_MAX, PWM_MAX);
  if (v > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (v < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else            { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  if (pwmOk) ledcWrite(pwmPin, (uint32_t)abs(v));
}

int applyTrim(int v, int trim) {
  if (v > 0) return v + trim;
  if (v < 0) return v - trim;
  return 0;
}

void driveSides(int left, int right) {
  writeSide(LEFT_IN1,  LEFT_IN2,  LEFT_PWM,  applyTrim(left,  cfg.leftTrim),  LEFT_MOTOR_INVERT);
  writeSide(RIGHT_IN1, RIGHT_IN2, RIGHT_PWM, applyTrim(right, cfg.rightTrim), RIGHT_MOTOR_INVERT);
}

void stopMotors() {
  if (ACTIVE_BRAKE && pwmOk) {
    digitalWrite(LEFT_IN1, HIGH);  digitalWrite(LEFT_IN2, HIGH);
    digitalWrite(RIGHT_IN1, HIGH); digitalWrite(RIGHT_IN2, HIGH);
    ledcWrite(LEFT_PWM, PWM_MAX);
    ledcWrite(RIGHT_PWM, PWM_MAX);
    delay(BRAKE_MS);
  }
  if (pwmOk) {
    ledcWrite(LEFT_PWM, 0);
    ledcWrite(RIGHT_PWM, 0);
  }
  digitalWrite(LEFT_IN1, LOW);  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW); digitalWrite(RIGHT_IN2, LOW);
}

// Soft start: avoids the big current spike that browns out the ESP32.
void rampDrive(int left, int right) {
  for (int i = 1; i <= RAMP_STEPS; i++) {
    driveSides(left * i / RAMP_STEPS, right * i / RAMP_STEPS);
    delay(RAMP_STEP_MS);
  }
}

// ============================================================================
// SCAN
// ============================================================================
void performScan() {
  stopMotors();
  setServo(SERVO_FRONT_DEG);
  lastFrontCm = pingMedian();
  setServo(SERVO_LEFT_DEG);
  lastLeftCm = pingMedian();
  setServo(SERVO_RIGHT_DEG);
  lastRightCm = pingMedian();
  setServo(SERVO_FRONT_DEG);

  lastScanAtMs = millis();
  haveFreshScan = true;
  Serial.printf("SCAN,%.1f,%.1f,%.1f\n", lastLeftCm, lastFrontCm, lastRightCm);
}

bool scanIsFresh() {
  return haveFreshScan && (millis() - lastScanAtMs <= SCAN_VALID_MS);
}

// ============================================================================
// SIDE-WALL CENTERING
// ============================================================================
// Positive result = steer left (left side slower, right side faster).
int sideCorrection(float l, float r) {
  const bool wallL = (l >= SIDE_WALL_MIN_CM && l <= SIDE_WALL_MAX_CM);
  const bool wallR = (r >= SIDE_WALL_MIN_CM && r <= SIDE_WALL_MAX_CM);
  float error = 0.0f;
  if (wallL && wallR)  error = l - r;
  else if (wallL)      error = 2.0f * (l - SIDE_TARGET_CM);
  else if (wallR)      error = 2.0f * (SIDE_TARGET_CM - r);
  else                 return 0;                  // no side wall: nothing to follow
  const int corr = (int)lroundf(error * CENTER_KP);
  return constrain(corr, -CENTER_MAX_CORRECTION, CENTER_MAX_CORRECTION);
}

int measureCentering() {
  setServo(SERVO_LEFT_DEG);
  const float l = pingMedian();
  setServo(SERVO_RIGHT_DEG);
  const float r = pingMedian();
  setServo(SERVO_FRONT_DEG);
  return sideCorrection(l, r);
}

// ============================================================================
// TURNING
// ============================================================================
// false = STOP received.
bool rotate(char dir) {
  const int s = cfg.turnSpeed;
  const uint32_t ms = (dir == 'B') ? (uint32_t)cfg.turn180Ms : (uint32_t)cfg.turn90Ms;
  if (dir == 'L') rampDrive(-s, s);
  else            rampDrive(s, -s);      // R and B turn clockwise
  const bool ok = runFor(ms);
  stopMotors();
  if (!ok) return false;
  delay(TURN_SETTLE_MS);
  return true;
}

// ============================================================================
// FORWARD ONE CELL
// ============================================================================
void retreat(uint32_t ms) {
  if (!RETREAT_ON_BLOCK || ms < 40) return;
  rampDrive(-cfg.baseSpeed, -cfg.baseSpeed);
  runFor(ms);
  stopMotors();
}

// Slow creep until the end wall is at the standard distance.
void finalApproach() {
  if (!ENABLE_FINAL_APPROACH) return;
  const float d0 = pingMedian();
  if (!(d0 < FRONT_WALL_CM && d0 > FRONT_ARRIVE_CM + 1.0f)) return;
  uint8_t hits = 0;
  const uint32_t t0 = millis();
  driveSides(CREEP_SPEED, CREEP_SPEED);
  while (millis() - t0 < CREEP_MAX_MS) {
    if (stopRequested()) break;
    const float d = pingOnce();
    if (d <= FRONT_ARRIVE_CM) {
      if (++hits >= 2) break;
    } else {
      hits = 0;
    }
    delay(POLL_GAP_MS);
  }
  stopMotors();
}

MoveResult forwardOneCell(bool seedFromScan, float &blockedCm) {
  blockedCm = 0.0f;
  setServo(SERVO_FRONT_DEG);

  // 1) pre-move check
  const float front0 = pingMedian();
  if (front0 <= FRONT_WALL_CM) {
    blockedCm = front0;
    return MOVE_BLOCKED;
  }

  // 2) drive, watching the front the whole time
  int corr = seedFromScan ? sideCorrection(lastLeftCm, lastRightCm) : 0;
  const uint32_t cellMs      = (uint32_t)cfg.cellMs;
  const uint32_t centreAtMs  = (uint32_t)(cellMs * CENTER_AT_FRACTION);
  const uint32_t arriveMinMs = (uint32_t)(cellMs * ARRIVE_MIN_FRACTION);
  bool centred = !ENABLE_SIDE_CENTERING;
  uint8_t nearHits = 0;
  uint32_t movedMs = 0;

  uint32_t segStart = millis();
  rampDrive(cfg.baseSpeed - corr, cfg.baseSpeed + corr);

  while (true) {
    const uint32_t moving = movedMs + (millis() - segStart);
    if (moving >= cellMs) break;

    if (stopRequested()) {
      stopMotors();
      return MOVE_STOPPED;
    }

    if (!centred && moving >= centreAtMs) {
      stopMotors();
      movedMs += millis() - segStart;
      corr = measureCentering();
      centred = true;
      if (stopRequested()) return MOVE_STOPPED;
      nearHits = 0;
      segStart = millis();
      rampDrive(cfg.baseSpeed - corr, cfg.baseSpeed + corr);
      continue;
    }

    const float d = pingOnce();
    if (d <= FRONT_ARRIVE_CM) {
      if (++nearHits >= 2) {
        stopMotors();
        movedMs += millis() - segStart;
        if (movedMs >= arriveMinMs) return MOVE_DONE;   // reached the end wall
        blockedCm = d;                                   // too early: unexpected obstacle
        retreat(movedMs);
        return MOVE_BLOCKED;
      }
    } else {
      nearHits = 0;
    }
    delay(POLL_GAP_MS);
  }

  stopMotors();
  finalApproach();
  return MOVE_DONE;
}

// ============================================================================
// COMMANDS
// ============================================================================
void handleMotion(const String &cmd) {
  if (!pwmOk)          { Serial.println("ERR,PWM_INIT");      return; }
  if (!scanIsFresh())  { Serial.println("ERR,SCAN_REQUIRED"); return; }

  const bool turn = (cmd != "F");
  if (turn && !rotate(cmd.charAt(0))) {
    haveFreshScan = false;
    Serial.printf("STOPPED,%s\n", cmd.c_str());
    return;
  }

  float blockedCm = 0.0f;
  const MoveResult r = forwardOneCell(!turn, blockedCm);
  haveFreshScan = false;

  if (r == MOVE_DONE)         Serial.printf("DONE,%s\n", cmd.c_str());
  else if (r == MOVE_BLOCKED) Serial.printf("BLOCKED,%s,%.1f\n", cmd.c_str(), blockedCm);
  else                        Serial.printf("STOPPED,%s\n", cmd.c_str());
}

void handleTurnOnly(char dir, const String &full) {
  if (!pwmOk) { Serial.println("ERR,PWM_INIT"); return; }
  const bool ok = rotate(dir);
  haveFreshScan = false;
  if (ok) Serial.printf("DONE,%s\n", full.c_str());
  else    Serial.printf("STOPPED,%s\n", full.c_str());
}

void handleRaw(const String &arg, const String &full) {
  if (!pwmOk) { Serial.println("ERR,PWM_INIT"); return; }
  bool ok = true;
  if (arg == "F") {
    rampDrive(cfg.baseSpeed, cfg.baseSpeed);
    ok = runFor((uint32_t)cfg.cellMs);
    stopMotors();
  } else if (arg == "L" || arg == "R" || arg == "B") {
    ok = rotate(arg.charAt(0));
  } else {
    Serial.println("ERR,RAW_ARG");
    return;
  }
  haveFreshScan = false;
  if (ok) Serial.printf("DONE,%s\n", full.c_str());
  else    Serial.printf("STOPPED,%s\n", full.c_str());
}

void handleSet(const String &args) {
  const int sp = args.indexOf(' ');
  if (sp < 0) { Serial.println("ERR,SET_SYNTAX"); return; }
  const String key = args.substring(0, sp);
  const long v = args.substring(sp + 1).toInt();

  if      (key == "CELL")    cfg.cellMs    = constrain(v, 100, 5000);
  else if (key == "TURN90")  cfg.turn90Ms  = constrain(v, 50, 2000);
  else if (key == "TURN180") cfg.turn180Ms = constrain(v, 100, 4000);
  else if (key == "SPEED")   cfg.baseSpeed = constrain(v, 60, 255);
  else if (key == "TSPEED")  cfg.turnSpeed = constrain(v, 60, 255);
  else if (key == "LTRIM")   cfg.leftTrim  = constrain(v, -60, 60);
  else if (key == "RTRIM")   cfg.rightTrim = constrain(v, -60, 60);
  else { Serial.println("ERR,SET_KEY"); return; }
  Serial.println("OK,SET");
}

void handleCommand(String c) {
  c.trim();
  c.toUpperCase();
  if (c.length() == 0) return;

  if (c == "PING")       { Serial.println("PONG"); }
  else if (c == "STOP")  { stopMotors(); haveFreshScan = false; Serial.println("DONE,STOP"); }
  else if (c == "SCAN")  { performScan(); }
  else if (c == "F" || c == "L" || c == "R" || c == "B") { handleMotion(c); }
  else if (c == "TURN L") { handleTurnOnly('L', c); }
  else if (c == "TURN R") { handleTurnOnly('R', c); }
  else if (c == "TURN B") { handleTurnOnly('B', c); }
  else if (c.startsWith("RAW ")) { handleRaw(c.substring(4), c); }
  else if (c.startsWith("SET ")) { handleSet(c.substring(4)); }
  else if (c == "GET") {
    Serial.printf("CFG,%d,%d,%d,%d,%d,%d,%d\n", cfg.cellMs, cfg.turn90Ms, cfg.turn180Ms,
                  cfg.baseSpeed, cfg.turnSpeed, cfg.leftTrim, cfg.rightTrim);
  }
  else if (c == "SAVE") { Serial.println(saveSettings() ? "OK,SAVED" : "ERR,SAVE_FAILED"); }
  else { Serial.println("ERR,UNKNOWN_COMMAND"); }
}

// ============================================================================
// SETUP / LOOP
// ============================================================================
void setup() {
  // Motor pins first, so nothing twitches while the rest starts up.
  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  digitalWrite(LEFT_IN1, LOW);  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW); digitalWrite(RIGHT_IN2, LOW);

  Serial.begin(115200);
  delay(300);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  if (USE_STBY_PIN) {
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, HIGH);
  }

  loadSettings();

  const bool okL = ledcAttachChannel(LEFT_PWM,  MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_LEFT);
  const bool okR = ledcAttachChannel(RIGHT_PWM, MOTOR_PWM_HZ, MOTOR_PWM_BITS, CH_RIGHT);
  const bool okS = ledcAttachChannel(SERVO_PIN, SERVO_HZ,     SERVO_BITS,     CH_SERVO);
  pwmOk = okL && okR && okS;

  stopMotors();
  if (pwmOk) setServo(SERVO_FRONT_DEG);
  else       Serial.println("ERR,PWM_INIT");

  Serial.println("READY");
}

void loop() {
  String cmd;
  if (readLine(cmd)) handleCommand(cmd);
  delay(1);
}
