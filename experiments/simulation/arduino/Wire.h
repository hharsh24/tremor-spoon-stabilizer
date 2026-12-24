// I2C master. The only device on the bus is the MPU6050 model in simulator.cpp.
#pragma once
#include "Arduino.h"

struct TwoWire {
  uint8_t sent[32], received[32];
  int sentCount = 0, receivedCount = 0, nextRead = 0;
  uint32_t clockHz = 100000;

  void begin(int, int) {}
  void setClock(uint32_t hz) { clockHz = hz; }
  uint8_t status() { return 0; }
  void beginTransmission(uint8_t) { sentCount = 0; }
  size_t write(uint8_t value) { if (sentCount == sizeof sent) return 0; sent[sentCount++] = value; return 1; }
  uint8_t endTransmission(bool stop = true);
  size_t requestFrom(uint8_t address, size_t count, bool stop);
  int available() { return receivedCount - nextRead; }
  int read() { return nextRead < receivedCount ? received[nextRead++] : -1; }
};
extern TwoWire Wire;
