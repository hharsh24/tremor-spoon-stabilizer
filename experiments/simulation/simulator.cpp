// Runs the real firmware against a simulated hand, MPU6050 and two SG90 servos:
//
//   hand -> MPU6050 registers -> tremor_spoon.ino -> servo pulses -> SG90 servos -> spoon tilt
//
// The sketch is compiled as it is; only the Arduino libraries are replaced (see arduino/). Time is
// simulated too: every library call moves the clock by about what it costs on the NodeMCU, so the
// results do not depend on how fast this computer is.
//
// Usage: simulator name=value ...     The names are the option() calls below.
// Prints a line every 5 ms: time, handle tilt and spoon tilt, each about the inside and outer axis.

#include "Arduino.h"
#include "EEPROM.h"
#include "Wire.h"
#include <array>
#include <map>
#include <random>
#include <string>
#include <vector>

void setup();                                // both come from the sketch
void loop();
TwoWire Wire;

namespace {

std::map<std::string, std::string> options;
double option(const char *name, double fallback) {
  auto found = options.find(name);
  return found == options.end() ? fallback : atof(found->second.c_str());
}

// ------------------------------------------------------------------ rotations
using Vector = std::array<double, 3>;
using Matrix = std::array<Vector, 3>;

Matrix operator*(const Matrix &a, const Matrix &b) {
  Matrix r{};
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) r[i][j] += a[i][k] * b[k][j];
  return r;
}
Vector operator*(const Matrix &a, const Vector &v) {
  Vector r{};
  for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) r[i] += a[i][k] * v[k];
  return r;
}
Matrix transpose(const Matrix &a) {
  Matrix r;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r[i][j] = a[j][i];
  return r;
}
Matrix turnX(double deg) { double c = cos(deg * DEG_TO_RAD), s = sin(deg * DEG_TO_RAD); return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}}; }
Matrix turnY(double deg) { double c = cos(deg * DEG_TO_RAD), s = sin(deg * DEG_TO_RAD); return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}}; }
Matrix turnZ(double deg) { double c = cos(deg * DEG_TO_RAD), s = sin(deg * DEG_TO_RAD); return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}}; }

struct Tilt { double inside, outer; };       // degrees away from level, about each servo's axis
Tilt tiltOf(const Matrix &pose) {
  Vector up = transpose(pose) * Vector{0, 0, 1};
  return {asin(-up[0]) * RAD_TO_DEG, asin(up[1]) * RAD_TO_DEG};
}

// ------------------------------------------------------------------ the hand
// One entry per millisecond: how the handle is turned, and what a perfect sensor on it would feel.
struct HandMoment { Matrix pose; Vector turnRate, accel; };      // deg/s and g, in sensor axes
std::vector<HandMoment> hand;
const double MS = 0.001;

double easeIn(double t) { t = std::min(1.0, std::max(0.0, t)); return t * t * (3 - 2 * t); }
double drift(double t, double a, double b) { return 0.6 * sin(TWO_PI * 0.13 * t + a) + 0.4 * sin(TWO_PI * 0.37 * t + b); }

void buildHand(double seconds, unsigned seed) {
  const double hz = option("hz", 5);                  // tremor frequency, wanders by +-0.3 Hz
  const double inside = option("inside", 5), outer = option("outer", 4), yaw = option("yaw", 2);   // tremor size, degrees
  const double harmonic = option("harmonic", 0.15);   // size of the wave at twice that frequency
  const double irregular = option("irregular", 0);    // Hz of bandwidth; 0 = a wave, above 0 = random shaking
  const double push = option("push", 2);              // sideways shaking, m/s^2
  const double eating = option("eating", 0);          // slow deliberate movement, degrees
  const double begin = option("begin", 8);            // tremor and movement fade in from here, seconds
  const bool always = option("always", 0) != 0;       // tremor from power-up instead

  std::mt19937 random(seed);
  std::uniform_real_distribution<double> anyPhase(0, TWO_PI);
  std::normal_distribution<double> noise(0, 1);
  double phase[12];
  for (double &p : phase) p = anyPhase(random);

  // Random shaking is white noise passed through a narrow filter around the tremor frequency.
  const double r = exp(-PI * irregular * MS), f1 = 2 * r * cos(TWO_PI * hz * MS), f2 = -r * r;
  const double unit = sqrt((1 - r * r) * (1 - 2 * r * r * cos(2 * TWO_PI * hz * MS) + r * r * r * r) / (1 + r * r));
  double filter[6][2] = {};

  const int count = (int)(seconds / MS) + 5;
  const double sensorDistance = 0.10;                 // from the wrist, metres
  std::vector<Matrix> pose(count);
  std::vector<Vector> shove(count), position(count);
  double cycle = 0;
  for (int i = 0; i < count; i++) {
    double t = i * MS, moving = easeIn(t - begin), shaking = always ? 1 : moving;
    cycle += TWO_PI * (hz + 0.3 * drift(t, phase[0], phase[1])) * MS;
    double wave[6];                                   // three rotations, then three sideways pushes
    for (int k = 0; k < 6; k++) {
      if (irregular > 0) {
        double y = f1 * filter[k][0] + f2 * filter[k][1] + unit * noise(random);
        filter[k][1] = filter[k][0];
        filter[k][0] = y;
        wave[k] = y * sqrt(0.5);
      } else {
        double size = 1 + 0.3 * drift(t, phase[2 + k % 3], phase[5 + k % 3]);
        wave[k] = size * (sin(cycle + phase[6 + k]) + harmonic * sin(2 * cycle + 2 * phase[6 + (k + 1) % 6]));
      }
    }
    double a = shaking * inside * wave[0] + moving * eating * (0.8 * sin(TWO_PI * 0.25 * t) + 0.25 * sin(TWO_PI * 0.6 * t + 1));
    double b = shaking * outer * wave[1] + moving * eating * (0.6 * sin(TWO_PI * 0.20 * t + 0.5) + 0.2 * sin(TWO_PI * 0.7 * t + 2));
    double c = shaking * yaw * wave[2] + moving * eating * 1.5 * sin(TWO_PI * 0.22 * t + 2);
    pose[i] = turnZ(c) * turnY(a) * turnX(b);
    position[i] = pose[i] * Vector{0, sensorDistance, 0};
    shove[i] = {shaking * push * wave[3], shaking * push * wave[4], shaking * push * wave[5]};
  }

  // The sensor is never glued in perfectly straight, and its filter delays the signal by about 3 ms.
  const Matrix toSensor = transpose(turnZ(option("twist", 0)) * turnY(2) * turnX(-1.5));
  const double k = 1 - exp(-MS / 0.0014);
  hand.assign(count, {turnZ(0), {}, {0, 0, 1}});
  Vector rate[2] = {}, accel[2] = {{0, 0, 1}, {0, 0, 1}};
  for (int i = 1; i < count - 1; i++) {
    Matrix change;
    for (int q = 0; q < 3; q++) for (int w = 0; w < 3; w++) change[q][w] = (pose[i + 1][q][w] - pose[i - 1][q][w]) / (2 * MS);
    Matrix spin = transpose(pose[i]) * change;
    Vector turnRate = toSensor * Vector{spin[2][1] * RAD_TO_DEG, spin[0][2] * RAD_TO_DEG, spin[1][0] * RAD_TO_DEG};
    Vector force;
    for (int q = 0; q < 3; q++) force[q] = ((position[i + 1][q] - 2 * position[i][q] + position[i - 1][q]) / (MS * MS) + shove[i][q]) / 9.80665;
    force[2] += 1;                                    // gravity
    Vector felt = toSensor * (transpose(pose[i]) * force);
    for (int q = 0; q < 3; q++) {
      rate[0][q] += k * (turnRate[q] - rate[0][q]);
      rate[1][q] += k * (rate[0][q] - rate[1][q]);
      accel[0][q] += k * (felt[q] - accel[0][q]);
      accel[1][q] += k * (accel[0][q] - accel[1][q]);
    }
    hand[i] = {pose[i], rate[1], accel[1]};
  }
}
const HandMoment &handNow() { return hand[std::min(hand.size() - 2, (size_t)(sim::now() / 1000000))]; }

// ------------------------------------------------------------------ SG90 servo
// An analogue servo compares each pulse with its own angle, then drives the motor for a time that
// grows with the error. It therefore moves in short pushes, one per pulse.
struct ServoModel {
  double speed = 500;                                 // deg/s at full drive
  double band = 13;                                   // error in degrees that gives full drive
  double inertia = 0.012;                             // seconds to get up to speed
  double angle = 90, velocity = 0;
  int direction = 0;
  int64_t driveUntil = 0;

  void pulse(double us) {
    const double usPerDeg = 1900.0 / 180, error = us - (500 + angle * usPerDeg);
    direction = fabs(error) <= 5 ? 0 : error > 0 ? 1 : -1;       // 10 us dead band
    driveUntil = sim::now() + (int64_t)(1e6 * std::min(25.0, 20 * fabs(error) / (band * usPerDeg)));
  }
  void step(double dt) {
    double target = sim::now() < driveUntil ? direction * speed : 0;
    velocity += (target - velocity) * (1 - exp(-dt / inertia));
    angle = std::min(180.0, std::max(0.0, angle + velocity * dt));
  }
} servo[2];                                           // inside, outer
const int SERVO_PIN[2] = {D5, D6};

void useServoSpeed(const std::string &name) {
  for (ServoModel &s : servo) {
    if (name == "fast") { s.speed = 600; s.band = 10; s.inertia = 0.008; }     // the data sheet's speed
    if (name == "slow") { s.speed = 380; s.band = 18; s.inertia = 0.018; }
  }
}

// ------------------------------------------------------------------ MPU6050
std::mt19937 sensorRandom;
double sensorNoise() { static std::normal_distribution<double> n(0, 1); return n(sensorRandom); }

struct Mpu6050 {
  uint8_t reg[128] = {}, pointer = 0;
  bool asleep = true;
  Vector rateOffset, rateScale, accelOffset;          // this sensor's own errors

  void powerUp() { memset(reg, 0, sizeof reg); reg[0x75] = 0x68; reg[0x6B] = 0x40; asleep = true; }
  void store(int at, double value) {
    int v = std::min(32767, std::max(-32768, (int)lround(value)));
    reg[at] = v >> 8 & 0xFF;
    reg[at + 1] = v & 0xFF;
  }
  void measure() {
    if (asleep) { memset(reg + 0x3B, 0, 14); return; }
    const HandMoment &h = handNow();
    const double t = sim::now() * 1e-9;
    const double perG = 16384.0 / (1 << (reg[0x1C] >> 3 & 3)), perDps = 131.0 / (1 << (reg[0x1B] >> 3 & 3));
    for (int q = 0; q < 3; q++) {
      store(0x3B + 2 * q, (h.accel[q] + accelOffset[q] + 0.004 * sensorNoise()) * perG);
      store(0x43 + 2 * q, (h.turnRate[q] * rateScale[q] + rateOffset[q] + 0.15 * sin(0.02 * t + q) + 0.05 * sensorNoise()) * perDps);
    }
  }
  // Faults: a power dip that resets the sensor, a cable pulled for three seconds, single bad readings.
  bool answers() {
    static double dipAt = option("dip", 1e9), nextGlitch = option("begin", 8);
    const double t = sim::now() * 1e-9, unpluggedAt = option("unplug", 1e9), glitchEvery = option("glitch", 1e9);
    if (t >= dipAt) { dipAt = 1e9; powerUp(); }
    if (t >= unpluggedAt && t < unpluggedAt + 3) return false;
    if (glitchEvery < 1e9 && t >= nextGlitch) { nextGlitch = t + glitchEvery; return false; }
    return true;
  }
} mpu;

// ------------------------------------------------------------------ results
struct Row { double t; Tilt handle, spoon; };
std::vector<Row> rows;

void physicsStep() {                                  // every 0.1 ms
  for (ServoModel &s : servo) s.step(1e-4);
  static int64_t nextRow = 0;
  if (sim::now() < nextRow) return;
  nextRow += 5000000;
  const Matrix &handle = handNow().pose;
  Matrix spoon = handle * turnY(servo[0].angle - 90) * turnX(90 - servo[1].angle);
  rows.push_back({sim::now() * 1e-9, tiltOf(handle), tiltOf(spoon)});
}

std::string serialLog;
std::vector<std::pair<double, std::string>> toSend;   // commands typed into the Serial Monitor, by time
std::string typed;

}  // namespace

// ------------------------------------------------------------------ clock, pins, timer and serial port
namespace sim {
  static int64_t clock = 0, nextPhysics = 0, timerAt = -1, sendingUntil = 0, pulseStart[16];
  static bool inInterrupt = false;
  static const int64_t BYTE_NS = 86806;               // one character at 115200 baud
  void (*timerInterrupt)() = nullptr;

  int64_t now() { return clock; }
  void spend(int64_t ns) {
    const int64_t end = clock + ns;
    while (true) {
      int64_t next = std::min(end, nextPhysics);
      if (!inInterrupt && timerAt >= 0 && timerAt <= next) {
        clock = std::max(clock, timerAt);
        timerAt = -1;
        inInterrupt = true;
        timerInterrupt();
        inInterrupt = false;
        continue;
      }
      clock = std::max(clock, next);
      for (; nextPhysics <= clock; nextPhysics += 100000) physicsStep();
      if (clock >= end) return;
    }
  }
  void startTimer(int64_t ns) { timerAt = clock + ns + 2000 + sensorRandom() % 2000; }       // 2-4 us interrupt latency
  void setPin(int pin, bool high) {
    if (high) { pulseStart[pin] = clock; return; }
    for (int i = 0; i < 2; i++) if (pin == SERVO_PIN[i] && pulseStart[pin]) servo[i].pulse((clock - pulseStart[pin]) / 1000.0);
    pulseStart[pin] = 0;
  }

  int serialSendSpace() { return 128 - (int)((std::max<int64_t>(0, sendingUntil - clock) + BYTE_NS - 1) / BYTE_NS); }
  void serialSend(const char *text, size_t length) {
    serialLog.append(text, length);
    for (size_t i = 0; i < length; i++) {
      while (serialSendSpace() <= 0) spend(20000);    // a full buffer makes the sketch wait
      sendingUntil = std::max(sendingUntil, clock) + BYTE_NS;
    }
    spend(4000);
  }
  int serialWaiting() {
    while (!toSend.empty() && clock * 1e-9 >= toSend.front().first) { typed += toSend.front().second + "\n"; toSend.erase(toSend.begin()); }
    return (int)typed.size();
  }
  int serialReceive() {
    if (typed.empty()) return -1;
    char c = typed[0];
    typed.erase(0, 1);
    return (unsigned char)c;
  }
}

// ------------------------------------------------------------------ I2C
static void spendOnBus(int bytes, uint32_t hz) { sim::spend((int64_t)(bytes * 9e9 / hz) + 12000); }

uint8_t TwoWire::endTransmission(bool) {
  spendOnBus(1 + sentCount, clockHz);
  if (!mpu.answers()) return 2;
  if (sentCount) mpu.pointer = sent[0];
  for (int i = 1; i < sentCount; i++) {
    mpu.reg[(mpu.pointer + i - 1) & 127] = sent[i];
    if (mpu.pointer + i - 1 == 0x6B) mpu.asleep = sent[i] & 0x40;
  }
  return 0;
}
size_t TwoWire::requestFrom(uint8_t, size_t count, bool) {
  receivedCount = nextRead = 0;
  if (!mpu.answers()) { spendOnBus(1, clockHz); return 0; }
  if (mpu.pointer == 0x3B) mpu.measure();
  for (size_t i = 0; i < count; i++) received[i] = mpu.reg[(mpu.pointer + i) & 127];
  spendOnBus(1 + (int)count, clockHz);
  sim::spend((int64_t)(option("maths", 1.0) * 1e6));  // ms the sketch needs for the maths on each reading
  receivedCount = (int)count;
  return count;
}

int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    std::string word = argv[i];
    size_t equals = word.find('=');
    if (equals == std::string::npos) { fprintf(stderr, "expected name=value, got %s\n", argv[i]); return 1; }
    options[word.substr(0, equals)] = word.substr(equals + 1);
  }
  const double seconds = option("seconds", 36);
  const unsigned seed = (unsigned)option("seed", 1);
  buildHand(seconds, seed);
  useServoSpeed(options["servo"]);

  mpu.powerUp();
  sensorRandom.seed(seed * 7919 + 5);
  std::mt19937 random(seed + 99);
  std::uniform_real_distribution<double> error(-1, 1);
  for (int q = 0; q < 3; q++) {
    mpu.rateOffset[q] = 2.5 * error(random);
    mpu.accelOffset[q] = 0.03 * error(random);
    mpu.rateScale[q] = 1 + 0.015 * error(random);
  }

  // As if "I 90", "O 180" and "S" had been sent before, so the sketch starts by itself.
  const uint8_t savedHome[6] = {0xB6, 0x6B, 90, 0, 180, 0};
  memcpy(EEPROM.bytes, savedHome, sizeof savedHome);

  // send="5:T 0;20:T 100" types T 0 after 5 seconds and T 100 after 20.
  std::string send = options["send"];
  for (size_t at = 0; at < send.size();) {
    size_t end = std::min(send.size(), send.find(';', at)), colon = send.find(':', at);
    toSend.push_back({atof(send.c_str() + at), send.substr(colon + 1, end - colon - 1)});
    at = end + 1;
  }

  setup();
  while (sim::now() < seconds * 1e9) { loop(); sim::spend(12000); }

  if (option("log", 0) != 0) fputs(serialLog.c_str(), stderr);
  for (const Row &r : rows) printf("%.3f %.3f %.3f %.3f %.3f\n", r.t, r.handle.inside, r.handle.outer, r.spoon.inside, r.spoon.outer);
  return 0;
}
