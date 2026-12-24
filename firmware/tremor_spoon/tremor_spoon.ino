// Active tremor-cancelling spoon
//
// An MPU6050 inside the handle measures how the hand moves. Two SG90 servos turn the spoon
// the opposite way, so the bowl stays level and the shake does not reach it.
//
// Mechanics (direct drive: 1 degree of servo = 1 degree of spoon)
//   inside servo   in the handle, twists the spoon yoke about the handle's long axis
//   outer servo    on the yoke, tips the spoon up and down
//   MPU6050        flat in the handle, chip side up, Y axis along the handle
//
// Wiring
//   NodeMCU ESP8266   SDA=D2  SCL=D1  inside servo=D5  outer servo=D6
//   ESP32 boards      set the four pins in cfg below to match your build
//   MPU6050 VCC=3V3, AD0=GND. Feed both servos from a separate 5 V / 2 A supply and join all
//   grounds. Never connect the servo 5 V to a 3V3 pin.
//
// Signal chain, 200 times a second
//   MPU6050 -> Kalman tilt estimate -> tremor tracker -> prediction -> servo pulses
//
// Why it predicts: the spoon arrives tens of milliseconds after the hand moved (sensor, pulse
// frame, motor). At 5 Hz a delay of 35 ms is already a sixth of a tremor cycle, so simply
// copying the hand angle leaves the shake as large as before. Tremor repeats almost like a sine
// wave, so the sketch tracks that wave (and the one at twice its frequency, because real tremor
// is not a pure sine) and commands where the hand will be when the servo gets there.
//
// The sensor sits on the handle, so nothing measures the bowl itself. This is feed-forward
// control: gain 1.0 means "undo exactly what the hand did", and there is no PID loop.
//
// Serial Monitor: 115200 baud, Newline. Send ? for the commands.

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>

namespace cfg {
#if defined(ESP8266)
  constexpr uint8_t SDA_PIN = D2, SCL_PIN = D1, INSIDE_PIN = D5, OUTER_PIN = D6;
#elif defined(CONFIG_IDF_TARGET_ESP32S3)          // change these to the pins you wired
  constexpr uint8_t SDA_PIN = 8, SCL_PIN = 9, INSIDE_PIN = 4, OUTER_PIN = 5;
#elif defined(ESP32)                              // change these to the pins you wired
  constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22, INSIDE_PIN = 18, OUTER_PIN = 19;
#else
  #error "Select a NodeMCU ESP8266 or an ESP32 board in the Arduino IDE."
#endif
  constexpr uint8_t MPU_ADDR = 0x68;

  // Set true if the sensor's X axis (not Y) runs along the handle, then re-check both directions.
  constexpr bool SWAP_AXES = false;
  // Flip a sign if that servo turns the spoon the SAME way as the handle.
  constexpr float INSIDE_DIRECTION = -1.0f;
  constexpr float OUTER_DIRECTION  = +1.0f;

  constexpr float MAX_CORRECTION_DEG = 32.0f;                     // on each axis
  constexpr int SERVO_PULSE_MIN = 500, SERVO_PULSE_MAX = 2400;    // us at 0 and 180 degrees
  constexpr uint32_t SERVO_FRAME_US = 20000;                      // 50 Hz, the SG90 rating
  constexpr uint32_t SAMPLE_PERIOD_US = 5000;                     // 200 Hz
  constexpr uint32_t REPORT_PERIOD_MS = 250;

  // Tilt estimate. The gyro is trusted for fast motion; the accelerometer only pulls the
  // angle back to true level over two to three seconds, because shaking disturbs it.
  constexpr float Q_ANGLE = 0.003f, Q_BIAS = 0.0001f, R_ACCEL = 8.0f;

  // Tremor tracker. Parkinson's tremor is typically 4-6 Hz.
  constexpr float TREMOR_MIN_HZ = 3.0f, TREMOR_MAX_HZ = 8.0f;
  // For the main wave and the one at twice its frequency. Larger = follows changes faster, but
  // picks up more of everything that is not tremor.
  constexpr float TRACK_WIDTH[2] = {1.0f, 0.25f};
  constexpr float FREQ_LOCK_RATE = 2.5f;    // 1/s, how fast the frequency estimate settles
  constexpr float TRACK_FLOOR_DPS = 8.0f;   // below this the frequency is left alone
  constexpr float SLOW_RATE_TAU_S = 0.05f;

  constexpr float ENGAGE_TIME_S = 1.0f;     // fade-in after start or sensor recovery
}

struct Vec3 { float x, y, z; };

// Two-state Kalman filter for one axis: tilt angle and leftover gyro bias.
struct TiltKalman {
  float angle, bias, P00, P01, P11;
  void reset(float startAngle) { angle = startAngle; bias = 0; P00 = 1; P01 = 0; P11 = 0.05f; }
  void predict(float rate, float dt) {
    angle += (rate - bias) * dt;
    P00 += dt * (dt * P11 - 2 * P01 + cfg::Q_ANGLE);
    P01 -= dt * P11;
    P11 += dt * cfg::Q_BIAS;
  }
  void correct(float innovation) {
    float S = P00 + cfg::R_ACCEL, K0 = P00 / S, K1 = P01 / S;
    angle += K0 * innovation;
    bias  += K1 * innovation;
    P11 -= K1 * P01; P01 -= K0 * P01; P00 -= K0 * P00;
  }
};

struct Wave { float x, y; };   // x = the wave now, y = the same wave a quarter turn behind

struct Axis {
  TiltKalman tilt;
  float zero;        // tilt in the starting pose
  Wave tremor[2];    // turning rate of the tremor, split into waves at 1x and 2x its frequency
  float slowRate;    // deliberate movement, tremor removed
  float correction;  // degrees the servo must undo
};

struct HomeRecord { uint16_t magic; uint8_t inside; uint16_t outerLogical; };   // same layout as before
struct TuneRecord { uint16_t magic, levelPct, lagMs, tremorPct; };
constexpr uint16_t HOME_MAGIC = 0x6BB6, TUNE_MAGIC = 0x7A11;
constexpr int HOME_ADDR = 0, TUNE_ADDR = 16;
constexpr uint16_t MAX_LAG_MS = 120, MAX_PERCENT = 150;

enum Mode : uint8_t { PARKED, RUNNING, SENSOR_LOST };

static Mode mode = PARKED;
static Axis inside, outer;
static TuneRecord tune = {TUNE_MAGIC, 100, 35, 100};
static int homeInside = 90, homeOuter = 180;      // outer is logical: 180 = flat
static bool homeSaved = false;
static Vec3 gyroBias = {0, 0, 0};
static float gravityRef = 1.0f;
static float sinIn = 0, cosIn = 1, sinOut = 0, cosOut = 1;
static float tremorHz = 5.0f;
static float engage = 0;                          // 0 = parked, 1 = full correction
static float insideDeg = 90, outerDeg = 180;      // current commands
static uint8_t badReads = 0;
static uint32_t lastSampleUs = 0, lastReportMs = 0, lastRetryMs = 0;
static char serialLine[32]; static uint8_t serialUsed = 0; static bool discardLine = false;

static float clampf(float v, float lo, float hi) { return fmaxf(lo, fminf(hi, v)); }

// ------------------------------------------------------------------ servo pulses
#if defined(ESP8266)
// One hardware timer makes both pulses, back to back, in every frame. The stock Servo library
// can queue only one pulse change at a time, so updating two servos froze the control loop
// until the next frame and halved the sensor rate.
constexpr uint32_t TICKS_PER_US = 5;              // 80 MHz / 16
static volatile uint32_t pulseTicks[2] = {0, 0};  // 0 = channel off

static void IRAM_ATTR onPulseTimer() {
  static uint8_t stage = 0;
  static uint32_t spent = 0;
  if (stage == 1) GPOC = 1u << cfg::INSIDE_PIN;
  if (stage == 2) GPOC = 1u << cfg::OUTER_PIN;
  if (stage == 2) {                               // rest of the frame
    stage = 0;
    timer1_write(cfg::SERVO_FRAME_US * TICKS_PER_US - spent);
    return;
  }
  uint32_t ticks = pulseTicks[stage];
  if (ticks) GPOS = 1u << (stage == 0 ? cfg::INSIDE_PIN : cfg::OUTER_PIN);
  else ticks = 500 * TICKS_PER_US;
  spent = (stage == 0) ? ticks : spent + ticks;
  stage++;
  timer1_write(ticks);
}
static void servoBegin() {
  pinMode(cfg::INSIDE_PIN, OUTPUT); digitalWrite(cfg::INSIDE_PIN, LOW);
  pinMode(cfg::OUTER_PIN, OUTPUT);  digitalWrite(cfg::OUTER_PIN, LOW);
  timer1_isr_init();
  timer1_attachInterrupt(onPulseTimer);
  timer1_enable(TIM_DIV16, TIM_EDGE, TIM_SINGLE);
  timer1_write(1000);
}
static void servoPulse(uint8_t channel, float us) { pulseTicks[channel] = (uint32_t)(us * TICKS_PER_US + 0.5f); }
#else
constexpr uint8_t PWM_BITS = 14;                  // the most every ESP32 variant supports
static void servoBegin() {
  ledcAttach(cfg::INSIDE_PIN, 1000000 / cfg::SERVO_FRAME_US, PWM_BITS);
  ledcAttach(cfg::OUTER_PIN, 1000000 / cfg::SERVO_FRAME_US, PWM_BITS);
}
static void servoPulse(uint8_t channel, float us) {
  ledcWrite(channel == 0 ? cfg::INSIDE_PIN : cfg::OUTER_PIN,
            (uint32_t)(us * (1u << PWM_BITS) / cfg::SERVO_FRAME_US + 0.5f));
}
#endif

static float angleToPulse(float deg) {
  return cfg::SERVO_PULSE_MIN + clampf(deg, 0, 180) * (cfg::SERVO_PULSE_MAX - cfg::SERVO_PULSE_MIN) / 180.0f;
}
// Logical outer scale: 90..270 is SG90 0..180, so 180 = flat. It is not continuous rotation.
static float outerToPhysical(float logical) { return clampf(logical - 90.0f, 0, 180); }

static void writeInside() { servoPulse(0, angleToPulse(insideDeg)); }
static void writeOuter()  { servoPulse(1, angleToPulse(outerToPhysical(outerDeg))); }

static void moveServos() {
  insideDeg = clampf(homeInside + cfg::INSIDE_DIRECTION * engage * inside.correction, 0, 180);
  outerDeg  = clampf(homeOuter  + cfg::OUTER_DIRECTION  * engage * outer.correction, 90, 270);
  writeInside();
  writeOuter();
}
static void park() { mode = PARKED; engage = 0; moveServos(); }

// ------------------------------------------------------------------ MPU6050
static bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(cfg::MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
static bool readRegs(uint8_t reg, uint8_t *dst, size_t count) {
  Wire.beginTransmission(cfg::MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(cfg::MPU_ADDR, count, true) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < count; i++) dst[i] = Wire.read();
  return true;
}
static float readI16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

static bool initMPU() {
#if defined(ESP32)
  Wire.end();
#endif
  Wire.begin(cfg::SDA_PIN, cfg::SCL_PIN);
  Wire.setClock(100000);
#if defined(ESP8266)
  Wire.status();                                  // frees a bus left stuck in mid-byte
#endif
  uint8_t id = 0;
  if (!readRegs(0x75, &id, 1) || id == 0x00 || id == 0xFF) return false;
  if (!writeReg(0x6B, 0x01)) return false;        // wake, clock from gyro X
  delay(100);
  // 94 Hz filter, 1 kHz internal rate, gyro +/-500 dps, accel +/-4 g (shaking can pass 2 g)
  return writeReg(0x1A, 2) && writeReg(0x19, 0) && writeReg(0x1B, 0x08) && writeReg(0x1C, 0x08);
}
static bool readIMU(Vec3 &accel, Vec3 &gyro) {
  uint8_t b[14];
  if (!readRegs(0x3B, b, 14)) return false;
  accel = {readI16(b) / 8192.0f, readI16(b + 2) / 8192.0f, readI16(b + 4) / 8192.0f};
  gyro  = {readI16(b + 8) / 65.5f, readI16(b + 10) / 65.5f, readI16(b + 12) / 65.5f};
  // After a power dip the sensor restarts asleep: it still answers, but only with zeros.
  if (accel.x == 0 && accel.y == 0 && accel.z == 0) return false;
  if (cfg::SWAP_AXES) {
    accel = {accel.y, -accel.x, accel.z};
    gyro  = {gyro.y, -gyro.x, gyro.z};
  }
  return true;
}
// Average with soft edges (Hann window), so a hand that trembles while calibrating averages
// out instead of leaving a false offset.
static bool averageIMU(int n, Vec3 &accel, Vec3 &gyro) {
  accel = gyro = {0, 0, 0};
  int bad = 0;
  for (int i = 0; i < n; i++) {
    Vec3 a, g;
    while (!readIMU(a, g)) { if (++bad > 20) return false; delay(2); }
    float w = (1.0f - cosf(TWO_PI * (i + 0.5f) / n)) / n;
    accel = {accel.x + w * a.x, accel.y + w * a.y, accel.z + w * a.z};
    gyro  = {gyro.x + w * g.x, gyro.y + w * g.y, gyro.z + w * g.z};
    delay(5);
  }
  return true;
}

// ------------------------------------------------------------------ tilt estimate
static float insideAngle(const Vec3 &a) { return atan2f(-a.x, a.z) * RAD_TO_DEG; }
static float outerAngle(const Vec3 &a)  { return atan2f(a.y, sqrtf(a.x * a.x + a.z * a.z)) * RAD_TO_DEG; }

static void updateTrig() {
  float i = inside.tilt.angle * DEG_TO_RAD, o = outer.tilt.angle * DEG_TO_RAD;
  sinIn = sinf(i); cosIn = cosf(i); sinOut = sinf(o); cosOut = fmaxf(cosf(o), 0.2f);
}
static void startEstimator(const Vec3 &accel) {
  inside.tilt.reset(insideAngle(accel));
  outer.tilt.reset(outerAngle(accel));
  inside.tremor[0] = inside.tremor[1] = outer.tremor[0] = outer.tremor[1] = {0, 0};
  inside.slowRate = outer.slowRate = 0;
  updateTrig();
}
static void estimateTilt(const Vec3 &a, const Vec3 &g, float dt, float &rateIn, float &rateOut) {
  // Body rates -> rates about the two servo axes. Gyro Z matters: turning the wrist with the
  // handle tilted would otherwise be read as extra tilt.
  rateOut = g.x * cosIn + g.z * sinIn;
  rateIn  = g.y + (g.x * sinIn - g.z * cosIn) * sinOut / cosOut;
  inside.tilt.predict(rateIn, dt);
  outer.tilt.predict(rateOut, dt);
  updateTrig();
  // Tilt error seen by the accelerometer. Written as a sideways pull (no atan2), it is linear
  // in acceleration, so shaking averages to zero instead of making the spoon lean over.
  float k = RAD_TO_DEG / gravityRef;
  inside.tilt.correct(clampf(-(a.x * cosIn + a.z * sinIn) / cosOut * k, -45, 45));
  outer.tilt.correct(clampf((a.y * cosOut + (a.x * sinIn - a.z * cosIn) * sinOut) * k, -45, 45));
  rateIn  -= inside.tilt.bias;
  rateOut -= outer.tilt.bias;
}

// ------------------------------------------------------------------ tremor tracker + prediction
// Every sample, both waves of an axis are turned forward by the angle they cover in dt, then
// nudged toward the gyro. The axes share one frequency, which is adjusted until the main wave
// stops slipping against the hand.
static void trackTremor(float rateIn, float rateOut, float dt) {
  float w = TWO_PI * tremorHz, c[2], s[2];
  for (int k = 0; k < 2; k++) { c[k] = cosf((k + 1) * w * dt); s[k] = sinf((k + 1) * w * dt); }
  float slip = 0, power = cfg::TRACK_FLOOR_DPS * cfg::TRACK_FLOOR_DPS;
  Axis *axes[2] = {&inside, &outer};
  float rates[2] = {rateIn, rateOut};
  for (int i = 0; i < 2; i++) {
    Wave *t = axes[i]->tremor;
    float error = rates[i];
    for (int k = 0; k < 2; k++) {
      t[k] = {c[k] * t[k].x - s[k] * t[k].y, s[k] * t[k].x + c[k] * t[k].y};
      error -= t[k].x;
    }
    slip  += error * t[0].y;
    power += t[0].x * t[0].x + t[0].y * t[0].y;
    for (int k = 0; k < 2; k++) t[k].x += cfg::TRACK_WIDTH[k] * w * dt * error;
  }
  tremorHz = clampf(tremorHz - cfg::FREQ_LOCK_RATE * cfg::TRACK_WIDTH[0] * dt * tremorHz * slip / power,
                    cfg::TREMOR_MIN_HZ, cfg::TREMOR_MAX_HZ);
}
static float tremorDegrees(const Axis &ax) { return hypotf(ax.tremor[0].x, ax.tremor[0].y) / (TWO_PI * tremorHz); }

static void computeCorrections(float rateIn, float rateOut, float dt) {
  // Look ahead by the servo lag L. The tremor waves are known, so each is turned forward by the
  // angle it covers in that time. Deliberate movement is extended in a straight line; "lead" is
  // longer than L because the tracker also swallows a share of that movement.
  float w = TWO_PI * tremorHz, lag = tune.lagMs * 0.001f, strength = tune.tremorPct * 0.01f;
  float level = tune.levelPct * 0.01f, smooth = dt / (cfg::SLOW_RATE_TAU_S + dt);
  float lead = lag, c[2], s[2];
  for (int k = 0; k < 2; k++) {
    float wk = (k + 1) * w;
    c[k] = strength * cosf(wk * lag);
    s[k] = strength * sinf(wk * lag);
    lead += cfg::TRACK_WIDTH[k] * w / (wk * wk) * (1 - c[k]);
  }
  Axis *axes[2] = {&inside, &outer};
  float rates[2] = {rateIn, rateOut};
  for (int i = 0; i < 2; i++) {
    Axis &ax = *axes[i];
    float slowRate = rates[i], slow = ax.tilt.angle - ax.zero, tremor = 0;
    for (int k = 0; k < 2; k++) {
      const Wave &t = ax.tremor[k];
      float wk = (k + 1) * w;
      slowRate -= t.x;
      slow     -= t.y / wk;                            // tilt with the tremor taken out
      tremor   += (t.y * c[k] + t.x * s[k]) / wk;      // tremor tilt L ms from now
    }
    ax.slowRate += smooth * (slowRate - ax.slowRate);
    ax.correction = clampf(level * (slow + lead * ax.slowRate + tremor), -cfg::MAX_CORRECTION_DEG, cfg::MAX_CORRECTION_DEG);
  }
}

// ------------------------------------------------------------------ start / stop
static bool calibrate() {
  Serial.println(F("Calibrating: hold the handle in its normal eating position for 2 seconds..."));
  Vec3 a, g;
  if (!averageIMU(300, a, g)) { Serial.println(F("ERROR: MPU6050 stopped answering. Check wiring.")); return false; }
  gravityRef = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  if (gravityRef < 0.7f || gravityRef > 1.6f) { Serial.println(F("ERROR: gravity reading is implausible. Check the sensor.")); return false; }
  gyroBias = g;
  startEstimator(a);
  inside.zero = inside.tilt.angle;
  outer.zero  = outer.tilt.angle;
  Serial.printf("Calibrated. Gyro bias %.2f / %.2f / %.2f deg/s, starting tilt %.1f / %.1f deg\n",
                g.x, g.y, g.z, inside.zero, outer.zero);
  return true;
}
static void run() { mode = RUNNING; engage = 0; badReads = 0; lastSampleUs = micros(); lastReportMs = millis(); }

static void start() {
  park();
  if (!initMPU()) { Serial.println(F("MPU6050 not found. Check 3V3, GND, SDA, SCL and AD0=GND, then send G.")); return; }
  if (!calibrate()) return;
  run();
  Serial.println(F("STABILISING. Send M to stop."));
}

// ------------------------------------------------------------------ serial commands
static void help() {
  Serial.println(F("Commands\n"
                   "  G          calibrate and start\n"
                   "  M          stop and park at home\n"
                   "  I <angle>  inside home, 0..180          O <angle>  outer home, 122..238 (180 = flat)\n"
                   "  L <ms>     servo lag to predict over    T <%>      tremor cancelling, 0 = off\n"
                   "  K <%>      levelling gain               P          print settings\n"
                   "  S          save home and tuning         ?          this list"));
}
static void printSettings() {
  Serial.printf("Home inside=%d outer=%d | L=%u ms  T=%u %%  K=%u %% | %s\n", homeInside, homeOuter,
                tune.lagMs, tune.tremorPct, tune.levelPct,
                mode == RUNNING ? "running" : mode == PARKED ? "parked" : "waiting for sensor");
}
static void setTuning(char op, long v) {
  long hi = op == 'L' ? MAX_LAG_MS : MAX_PERCENT;
  if (v < 0 || v > hi) { Serial.printf("%c must be 0..%ld\n", op, hi); return; }
  if (op == 'L') tune.lagMs = v;
  if (op == 'T') tune.tremorPct = v;
  if (op == 'K') tune.levelPct = v;
  printSettings();
}
static void setHome(char op, long v) {
  if (mode != PARKED) { Serial.println(F("Send M first.")); return; }
  int deg = (int)(((v % 360) + 360) % 360);
  if (op == 'I') homeInside = deg > 180 ? 360 - deg : deg;
  else if (deg < 122 || deg > 238) { Serial.println(F("Outer home must be 122..238 to keep +/-32 degrees of travel.")); return; }
  else homeOuter = deg;
  homeSaved = false;
  park();
  printSettings();
}
static void save() {
  HomeRecord home = {HOME_MAGIC, (uint8_t)homeInside, (uint16_t)homeOuter};
  EEPROM.put(HOME_ADDR, home);
  EEPROM.put(TUNE_ADDR, tune);
  homeSaved = EEPROM.commit();
  Serial.println(homeSaved ? F("Saved.") : F("Save failed."));
}
static void handleCommand(char *s) {
  while (isspace((unsigned char)*s)) s++;
  char op = toupper((unsigned char)*s);
  if (!op) return;
  s++;
  char *end;
  long value = strtol(s, &end, 10);
  bool hasValue = end != s;
  while (isspace((unsigned char)*end)) end++;
  if (*end) { help(); return; }
  if (strchr("IOLTK", op)) {
    if (!hasValue) { Serial.println(F("That command needs a whole number, e.g. L 50.")); return; }
    if (op == 'I' || op == 'O') setHome(op, value); else setTuning(op, value);
    return;
  }
  if (hasValue) { help(); return; }
  switch (op) {
    case 'G': if (homeSaved) start(); else Serial.println(F("Set the home angles and send S first.")); break;
    case 'M': park(); Serial.println(F("Parked at home.")); break;
    case 'S': save(); break;
    case 'P': printSettings(); break;
    default:  help();
  }
}
static void readSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (discardLine) Serial.println(F("Command too long."));
      else if (serialUsed) { serialLine[serialUsed] = '\0'; serialUsed = 0; handleCommand(serialLine); }
      serialUsed = 0; discardLine = false;
    } else if (serialUsed < sizeof(serialLine) - 1) serialLine[serialUsed++] = c;
    else discardLine = true;
  }
}
// One line per report, "name:value" so the Arduino Serial Plotter can draw it. Skipped when the
// transmit buffer is busy, so printing never delays the control loop.
static void report() {
  char line[120];
  int n = snprintf(line, sizeof(line), "tiltIn:%.1f,tiltOut:%.1f,servoIn:%.1f,servoOut:%.1f,tremorHz:%.1f,tremorIn:%.1f,tremorOut:%.1f\r\n",
                   inside.tilt.angle - inside.zero, outer.tilt.angle - outer.zero, insideDeg, outerDeg,
                   tremorHz, tremorDegrees(inside), tremorDegrees(outer));
  if (n > 0 && n < (int)sizeof(line) && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, n);
}

// ------------------------------------------------------------------ main loop
static void runStabiliser(float dt) {
  Vec3 a, g;
  if (!readIMU(a, g)) {                           // hold position through a glitch of up to 50 ms
    if (++badReads >= 10) { mode = SENSOR_LOST; lastRetryMs = millis(); Serial.println(F("Sensor lost: returning to home, retrying.")); }
    return;
  }
  badReads = 0;
  g = {g.x - gyroBias.x, g.y - gyroBias.y, g.z - gyroBias.z};
  float rateIn, rateOut;
  estimateTilt(a, g, dt, rateIn, rateOut);
  trackTremor(rateIn, rateOut, dt);
  computeCorrections(rateIn, rateOut, dt);
  engage = fminf(1.0f, engage + dt / cfg::ENGAGE_TIME_S);
  moveServos();
  if (millis() - lastReportMs >= cfg::REPORT_PERIOD_MS) { lastReportMs = millis(); report(); }
}
static void recoverSensor(float dt) {
  engage = fmaxf(0.0f, engage - 2 * dt);
  moveServos();
  if (engage > 0 || millis() - lastRetryMs < 500) return;
  lastRetryMs = millis();
  Vec3 a, g;
  if (!initMPU() || !averageIMU(150, a, g)) return;
  startEstimator(a);                              // same zero and gyro bias as before the fault
  run();
  Serial.println(F("Sensor back: stabilising again."));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  EEPROM.begin(32);
  HomeRecord home;
  EEPROM.get(HOME_ADDR, home);
  homeSaved = home.magic == HOME_MAGIC && home.inside <= 180 && home.outerLogical >= 122 && home.outerLogical <= 238;
  if (homeSaved) { homeInside = home.inside; homeOuter = home.outerLogical; }
  TuneRecord saved;
  EEPROM.get(TUNE_ADDR, saved);
  if (saved.magic == TUNE_MAGIC && saved.lagMs <= MAX_LAG_MS && saved.tremorPct <= MAX_PERCENT && saved.levelPct <= MAX_PERCENT) tune = saved;

  Serial.println(F("\nTremor-cancelling spoon"));
  Serial.printf("GPIO: SDA=%d SCL=%d inside servo=%d outer servo=%d\n", cfg::SDA_PIN, cfg::SCL_PIN, cfg::INSIDE_PIN, cfg::OUTER_PIN);
  printSettings();
  insideDeg = homeInside; outerDeg = homeOuter;
  servoBegin();
  writeInside(); delay(900);                      // one servo at a time keeps the start-up current down
  writeOuter();  delay(900);
  if (homeSaved) start();
  else { Serial.println(F("First setup: set the home angles with I and O, then send S and G.")); help(); }
}

void loop() {
  readSerial();
  uint32_t now = micros();
  if (now - lastSampleUs >= cfg::SAMPLE_PERIOD_US) {
    float dt = fminf((now - lastSampleUs) * 1e-6f, 0.05f);
    lastSampleUs = now;
    if (mode == RUNNING) runStabiliser(dt);
    else if (mode == SENSOR_LOST) recoverSensor(dt);
  }
  yield();
}
