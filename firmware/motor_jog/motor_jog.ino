// motor_jog.ino — bench jog / speed test for a geared stepper on a STEP/DIR driver
// (MKS SERVO42C, SUMTOR MB450A, DM542 ...). Stand-alone tool: NOT the arm firmware —
// don't flash it to an arm Teensy (it replaces the arm firmware; flash AR4_ROS2_seq back afterwards and check the
// arm name / dir mask / trims with ar_ports.py --list).
//
// Board: any Arduino (Uno / Nano / Mega), Teensy or ESP32.
// Serial Monitor: 115200 baud, line ending "Newline". Type ? for help + status.
//
// Wiring (the driver has its own 12–24 V supply — use 24 V like the arm, high-speed results depend on it):
//   board GND -> driver Gnd      STEP_PIN -> Stp      DIR_PIN -> Dir
//   MKS SERVO42C     : Com not connected (floating), signals 3.3–24 V      -> ACTIVE_LOW = false
//   MKS SERVO42C-OC  : Com -> board 5V (3V3 on a 3.3 V board)              -> ACTIVE_LOW = true
//   DM542 / MB450A   : PUL+ and DIR+ -> 5V, PUL- -> STEP_PIN, DIR- -> DIR_PIN -> ACTIVE_LOW = true
//   EN is not used: SERVO42C menu En = Hold (same as the arm); DM542-type drivers run with ENA left open.
//
// SERVO42C menu before the test: Mstep 2 (= 400 pulses per motor turn, same as the arm), Mplyer Enable.
//   Mode CR_vFOC (closed loop, default): needs the magnet + the board on the motor back + Cal (output shaft free).
//   Mode CR_OPEN: runs without the encoder (no magnet needed) — quick check only, set CR_vFOC back afterwards.
//   The screen shows the motor angle, the angle error (err) and the pulses received (clk) while it runs.
//
// Commands (one per line):
//   d <deg>          move the gearbox output shaft by <deg> (negative = other way)
//   j <deg>          move as if fitted on the arm's J1 (output turns <deg> x BELT)
//   m <rev>          move the motor shaft by <rev> turns
//   t <deg> [n]      back and forth on the output: +deg, -deg, n cycles (default 2) — must end where it started
//   f <rpm> [step]   speed test: run one way, raise the motor speed by <step> rpm (default 100) up to <rpm>,
//                    2 s per level; negative <rpm> = other way. Prints set vs sent rpm per level.
//   r <rpm>          motor speed for d / j / m / t (default 200)
//   a <rpm/s>        acceleration, motor rpm per second (default 300)
//   g <ratio>        gearbox ratio (default 139 — use the exact value from the label if it has one)
//   z                set the position counter to zero
//   ?                help + status
//   Any key while the motor is moving = stop (ramps down).

#include <math.h>
#include <stdlib.h>

#if defined(ARDUINO_ARCH_ESP32)
const int STEP_PIN = 25;
const int DIR_PIN = 26;
#else
const int STEP_PIN = 2;
const int DIR_PIN = 3;
#endif
const bool ACTIVE_LOW = false;      // see the wiring notes above

const float PPR = 400;              // driver pulses per motor turn (SERVO42C Mstep 2, as on the arm)
const float BELT = 4.0;             // AR4 J1 belt ratio — only used for the "J1" read-outs
const float ARM_J1_CAP = 11.25;     // arm J1 speed cap, deg/s (ar_dual/config/joint_speed.yaml)
const unsigned PULSE_US = 10;       // STEP pulse width, same as the arm firmware
const float MAX_RPM = 3000;

float gear = 139.0;                 // gearbox ratio (g command)
float rpm = 200;                    // motor rpm for moves (r command)
float accel = 300;                  // motor rpm per second (a command)
long pos = 0;                       // motor steps since start / last z
bool stoppedByKey = false;          // set by moveSteps()
unsigned long lastUs = 0;           // time of the previous STEP pulse

// ---------- helpers ----------

static inline void out(int pin, bool active) { digitalWrite(pin, active != ACTIVE_LOW ? HIGH : LOW); }
static inline float fmx(float a, float b) { return a > b ? a : b; }
static inline float fmn(float a, float b) { return a < b ? a : b; }
static inline long roundL(float x) { return (long)(x >= 0 ? x + 0.5f : x - 0.5f); }

float stepsPerOutDeg() { return PPR * gear / 360.0f; }
float outDegPerSec(float motorRpm) { return motorRpm * 6.0f / gear; }   // rpm * 360 / 60 / gear
float sentRpm(long steps, unsigned long us) { return us ? steps / (us / 1e6f) * 60.0f / PPR : 0; }

void setDir(int s) {
  out(DIR_PIN, s > 0);
  delayMicroseconds(50);            // DIR setup time before the first STEP
}

// Wait until dt µs after the previous step, then pulse. If the board can't keep up, carry on from
// "now" instead of bursting steps to catch up. Returns the time of this step.
unsigned long stepAfter(unsigned long dt) {
  unsigned long now;
  do { now = micros(); } while (now - lastUs < dt);
  lastUs = (now - lastUs >= 2 * dt) ? now : lastUs + dt;
  out(STEP_PIN, true);
  delayMicroseconds(PULSE_US);
  out(STEP_PIN, false);
  return now;
}

bool keyPressed() {                 // any input = stop request (swallowed)
  if (!Serial.available()) return false;
  while (Serial.available()) Serial.read();
  return true;
}

void printSpeed(float r) {
  Serial.print(r, 0);
  Serial.print(F(" rpm motor = "));
  Serial.print(outDegPerSec(r), 1);
  Serial.print(F(" deg/s output = "));
  Serial.print(outDegPerSec(r) / BELT, 2);
  Serial.print(F(" deg/s on J1  ("));
  Serial.print(r * PPR / 60.0f, 0);
  Serial.println(F(" pulses/s)"));
}

void printPos() {
  Serial.print(F("position: motor "));
  Serial.print(pos / PPR, 2);
  Serial.print(F(" turns | output "));
  Serial.print(pos / stepsPerOutDeg(), 2);
  Serial.print(F(" deg | J1 "));
  Serial.print(pos / stepsPerOutDeg() / BELT, 2);
  Serial.println(F(" deg"));
}

// ---------- motion ----------

// Trapezoid move of n motor steps (sign = direction). Any key = ramp down and stop early.
// Returns the steps actually made; stoppedByKey tells if it was cut short.
long moveSteps(long n, bool quiet) {
  stoppedByKey = false;
  if (n == 0) return 0;
  int s = n > 0 ? 1 : -1;
  long target = labs(n), done = 0;
  setDir(s);

  const float vmax = rpm * PPR / 60.0f, vmax2 = vmax * vmax;
  const float a2 = 2.0f * accel * PPR / 60.0f;          // 2 x acceleration, steps/s^2
  const unsigned long dtCruise = (unsigned long)(1e6f / vmax);
  float v2 = 0;
  long cruiseN = 0;
  unsigned long cruiseT0 = 0, cruiseT1 = 0;
  unsigned long t0 = micros();
  lastUs = t0;

  while (done < target) {
    long left = target - done;
    bool cruising = false;
    unsigned long dt;
    if (v2 >= a2 * left) {                              // stopping distance v^2/2a reached -> slow down
      v2 = fmx(v2 - a2, a2);
      dt = (unsigned long)(1e6f / sqrtf(v2));
    } else if (v2 < vmax2) {                            // speed up
      v2 = fmn(v2 + a2, vmax2);
      dt = (unsigned long)(1e6f / sqrtf(v2));
    } else {                                            // full speed
      cruising = true;
      dt = dtCruise;
    }
    unsigned long now = stepAfter(dt);
    done++;
    if (cruising) {
      if (cruiseN == 0) cruiseT0 = now;
      cruiseT1 = now;
      cruiseN++;
    }
    if (!stoppedByKey && (done & 15) == 0 && keyPressed()) {
      stoppedByKey = true;
      long stopAt = done + (long)(v2 / a2) + 1;
      if (stopAt < target) target = stopAt;
    }
  }
  pos += s * done;

  if (!quiet) {
    float secs = (micros() - t0) / 1e6f;
    Serial.print(stoppedByKey ? F("STOPPED: ") : F("done: "));
    Serial.print(F("motor "));
    Serial.print(s * done / PPR, 2);
    Serial.print(F(" turns, output "));
    Serial.print(s * done / stepsPerOutDeg(), 2);
    Serial.print(F(" deg (J1 "));
    Serial.print(s * done / stepsPerOutDeg() / BELT, 2);
    Serial.print(F(" deg) in "));
    Serial.print(secs, 2);
    Serial.println(F(" s"));
    if (cruiseN > 10) {
      Serial.print(F("  full speed: set "));
      Serial.print(rpm, 0);
      Serial.print(F(" rpm, sent "));
      Serial.print(sentRpm(cruiseN - 1, cruiseT1 - cruiseT0), 0);
      Serial.println(F(" rpm"));
    } else {
      Serial.println(F("  (never reached full speed — use a longer move to see it)"));
    }
    printPos();
  }
  return done;
}

void moveOutDeg(float deg) { moveSteps(roundL(deg * stepsPerOutDeg()), false); }

void backForth(float deg, int cycles) {
  long st = roundL(fabs(deg) * stepsPerOutDeg());
  if (st == 0 || cycles < 1) return;
  Serial.print(F("back and forth +/-"));
  Serial.print(fabs(deg), 1);
  Serial.print(F(" deg on the output, "));
  Serial.print(cycles);
  Serial.println(F(" cycles (any key = stop)"));
  for (int i = 1; i <= cycles; ++i) {
    unsigned long t0 = millis();
    moveSteps(st, true);
    if (stoppedByKey) break;
    delay(300);
    moveSteps(-st, true);
    if (stoppedByKey) break;
    delay(300);
    Serial.print(F("  cycle "));
    Serial.print(i);
    Serial.print(F(" done, "));
    Serial.print((millis() - t0) / 1000.0f, 2);
    Serial.println(F(" s"));
  }
  if (stoppedByKey) Serial.println(F("STOPPED"));
  else Serial.println(F("check: the mark on the output shaft (and the SERVO42C angle) must be back where it started"));
  printPos();
}

// Run one way and raise the motor speed level by level, 2 s per level. Records the pulse rate actually
// sent at each level; whether the motor kept up must be seen / heard on the motor itself.
void speedTest(float maxRpm, float stepRpm) {
  int s = maxRpm < 0 ? -1 : 1;
  maxRpm = fmn(fabs(maxRpm), MAX_RPM);
  if (stepRpm <= 0) stepRpm = 100;
  const int MAXL = 40;
  float setR[MAXL], sentR[MAXL];
  int nl = 0;

  Serial.print(F("speed test up to "));
  Serial.print(maxRpm, 0);
  Serial.print(F(" rpm, step "));
  Serial.print(stepRpm, 0);
  Serial.println(F(" rpm, 2 s each — any key = stop. Watch / listen to the motor at each level."));

  setDir(s);
  const float a2 = 2.0f * accel * PPR / 60.0f;
  const unsigned long HOLD_US = 2000000UL;
  float level = fmn(stepRpm, maxRpm);
  float vt = level * PPR / 60.0f, vt2 = vt * vt;
  unsigned long dtHold = (unsigned long)(1e6f / vt);
  float v2 = 0;
  bool stopping = false, holding = false, byKey = false;
  unsigned long holdT0 = 0;
  long holdN = 0, done = 0;

  Serial.print(F("> "));
  Serial.print((int)level);
  Serial.println(F(" rpm"));
  lastUs = micros();

  while (true) {
    unsigned long dt;
    if (stopping) {
      v2 -= a2;
      if (v2 < a2) break;
      dt = (unsigned long)(1e6f / sqrtf(v2));
    } else if (v2 < vt2) {
      v2 = fmn(v2 + a2, vt2);
      dt = (unsigned long)(1e6f / sqrtf(v2));
    } else {
      dt = dtHold;
    }
    unsigned long now = stepAfter(dt);
    done++;

    if (!stopping && v2 >= vt2) {                       // at the level speed
      if (!holding) {
        holding = true;
        holdT0 = now;
        holdN = 0;
      } else {
        holdN++;
      }
      if (now - holdT0 >= HOLD_US) {
        setR[nl] = level;
        sentR[nl] = sentRpm(holdN, now - holdT0);
        nl++;
        holding = false;
        if (level >= maxRpm || nl >= MAXL) {
          stopping = true;
        } else {
          level = fmn(level + stepRpm, maxRpm);
          vt = level * PPR / 60.0f;
          vt2 = vt * vt;
          dtHold = (unsigned long)(1e6f / vt);
          Serial.print(F("> "));                        // short integer print: keeps the pulse timing
          Serial.print((int)level);
          Serial.println(F(" rpm"));
        }
      }
    }
    if (!stopping && (done & 15) == 0 && keyPressed()) {
      stopping = true;
      byKey = true;
    }
  }
  pos += s * done;

  Serial.println(byKey ? F("STOPPED by key") : F("done"));
  Serial.println(F("  set rpm | sent rpm | output deg/s | J1 deg/s"));
  for (int i = 0; i < nl; ++i) {
    Serial.print(F("  "));
    Serial.print(setR[i], 0);
    Serial.print(F("\t  "));
    Serial.print(sentR[i], 0);
    Serial.print(F("\t     "));
    Serial.print(outDegPerSec(sentR[i]), 1);
    Serial.print(F("\t    "));
    Serial.println(outDegPerSec(sentR[i]) / BELT, 2);
  }
  Serial.println(F("  sent < set = this board can't pulse that fast (not the motor)."));
  Serial.print(F("  The arm's J1 cap of "));
  Serial.print(ARM_J1_CAP, 2);
  Serial.print(F(" deg/s needs the motor at "));
  Serial.print(ARM_J1_CAP * BELT * gear / 6.0f, 0);
  Serial.println(F(" rpm with this gearbox."));
  printPos();
}

// ---------- commands ----------

void status() {
  Serial.println();
  Serial.println(F("--- motor_jog: geared stepper bench test ---"));
  Serial.print(F("gearbox "));
  Serial.print(gear, 2);
  Serial.print(F(":1, driver "));
  Serial.print(PPR, 0);
  Serial.print(F(" pulses/turn, J1 belt "));
  Serial.print(BELT, 1);
  Serial.print(F(":1, ACTIVE_LOW "));
  Serial.println(ACTIVE_LOW ? F("true") : F("false"));
  Serial.print(F("move speed: "));
  printSpeed(rpm);
  Serial.print(F("accel: "));
  Serial.print(accel, 0);
  Serial.println(F(" rpm/s"));
  printPos();
  Serial.print(F("arm J1 cap "));
  Serial.print(ARM_J1_CAP, 2);
  Serial.print(F(" deg/s = motor "));
  Serial.print(ARM_J1_CAP * BELT * gear / 6.0f, 0);
  Serial.println(F(" rpm with this gearbox"));
  Serial.println(F("commands: d <deg> output | j <deg> as J1 | m <rev> motor | t <deg> [n] back+forth"));
  Serial.println(F("          f <rpm> [step] speed test | r <rpm> | a <rpm/s> | g <ratio> | z | ?"));
  Serial.println(F("          any key while moving = stop"));
}

bool num(char *&p, float &v) {
  char *e;
  double d = strtod(p, &e);
  if (e == p) return false;
  v = (float)d;
  p = e;
  return true;
}

void handle(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  char c = *line;
  if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  if (c == 0) return;
  char *p = line + 1;
  float x = 0, y = 0;
  bool hx = num(p, x);
  bool hy = hx && num(p, y);

  switch (c) {
    case 'd':
      if (hx) moveOutDeg(x); else Serial.println(F("usage: d <deg>"));
      break;
    case 'j':
      if (hx) moveOutDeg(x * BELT); else Serial.println(F("usage: j <deg>"));
      break;
    case 'm':
      if (hx) moveSteps(roundL(x * PPR), false); else Serial.println(F("usage: m <turns>"));
      break;
    case 't':
      if (hx) backForth(x, hy ? (int)y : 2); else Serial.println(F("usage: t <deg> [cycles]"));
      break;
    case 'f':
      if (hx) speedTest(x, hy ? y : 100); else Serial.println(F("usage: f <max rpm> [step rpm]"));
      break;
    case 'r':
      if (hx && x > 0) {
        rpm = fmn(x, MAX_RPM);
        Serial.print(F("move speed: "));
        printSpeed(rpm);
      } else {
        Serial.println(F("usage: r <rpm>"));
      }
      break;
    case 'a':
      if (hx && x > 0) {
        accel = fmn(fmx(x, 10), 5000);
        Serial.print(F("accel: "));
        Serial.print(accel, 0);
        Serial.println(F(" rpm/s"));
      } else {
        Serial.println(F("usage: a <rpm per second>"));
      }
      break;
    case 'g':
      if (hx && x >= 1) {
        gear = x;
        Serial.print(F("gearbox "));
        Serial.print(gear, 3);
        Serial.println(F(":1"));
      } else {
        Serial.println(F("usage: g <ratio>, e.g. g 139.14"));
      }
      break;
    case 'z':
      pos = 0;
      printPos();
      break;
    default:
      status();
  }
}

char buf[48];
uint8_t len = 0;
unsigned long lastCharMs = 0;

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  out(STEP_PIN, false);
  out(DIR_PIN, true);
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}   // boards with native USB
  status();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    lastCharMs = millis();
    if (c == '\n' || c == '\r') {
      buf[len] = 0;
      if (len) handle(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
  if (len && millis() - lastCharMs > 300) {      // Serial Monitor set to "No line ending"
    buf[len] = 0;
    handle(buf);
    len = 0;
  }
}
