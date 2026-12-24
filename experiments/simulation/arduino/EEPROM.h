// Saved settings. They start blank and last for one simulated run.
#pragma once
#include "Arduino.h"

struct SavedMemory {
  uint8_t bytes[512];
  SavedMemory() { memset(bytes, 0xFF, sizeof bytes); }
  void begin(size_t) {}
  bool commit() { return true; }
  template <class T> void get(int address, T &value) { memcpy((void *)&value, bytes + address, sizeof value); }
  template <class T> void put(int address, const T &value) { memcpy(bytes + address, (const void *)&value, sizeof value); }
};
inline SavedMemory EEPROM;
