// Stand-ins for the parts of the ESP8266 Arduino core that the sketch uses. Each call moves the
// simulated clock by roughly what it costs on the real chip.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace sim {                              // implemented in simulator.cpp
  void spend(int64_t ns);                    // let simulated time pass
  int64_t now();                             // ns since power-up
  void setPin(int pin, bool high);
  void startTimer(int64_t ns);               // one-shot timer interrupt
  extern void (*timerInterrupt)();
  void serialSend(const char *text, size_t length);
  int serialSendSpace();
  int serialWaiting();                       // received characters not read yet
  int serialReceive();
}

#define PI 3.1415926535897932
#define TWO_PI 6.283185307179586
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232
#define F(text) text
#define IRAM_ATTR
enum { LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1 };
const uint8_t D1 = 5, D2 = 4, D5 = 14, D6 = 12;       // NodeMCU labels -> GPIO numbers

inline uint32_t micros() { sim::spend(600); return (uint32_t)(sim::now() / 1000); }
inline uint32_t millis() { sim::spend(600); return (uint32_t)(sim::now() / 1000000); }
inline void delay(uint32_t ms) { sim::spend(ms * 1000000LL); }
inline void yield() { sim::spend(6000); }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t level) { sim::setPin(pin, level != LOW); }

// Registers GPOS and GPOC: writing a bit mask sets or clears those pins.
struct PinRegister {
  bool level;
  void operator=(uint32_t mask) { for (int pin = 0; pin < 16; pin++) if (mask >> pin & 1) sim::setPin(pin, level); }
};
inline PinRegister GPOS{true}, GPOC{false};

// Hardware timer 1 at 80 MHz / 16: one tick is 200 ns.
enum { TIM_DIV16 = 1, TIM_EDGE = 0, TIM_SINGLE = 0 };
inline void timer1_isr_init() {}
inline void timer1_attachInterrupt(void (*function)()) { sim::timerInterrupt = function; }
inline void timer1_enable(uint8_t, uint8_t, uint8_t) {}
inline void timer1_write(uint32_t ticks) { sim::startTimer(ticks * 200LL); }

struct SerialPort {
  void begin(unsigned long) {}
  int available() { return sim::serialWaiting(); }
  int read() { return sim::serialReceive(); }
  int availableForWrite() { return sim::serialSendSpace(); }
  size_t write(const uint8_t *bytes, size_t length) { sim::serialSend((const char *)bytes, length); return length; }
  void print(const char *text) { sim::serialSend(text, strlen(text)); }
  void println(const char *text) { print(text); print("\r\n"); }
  void printf(const char *format, ...) {
    char text[256];
    va_list values;
    va_start(values, format);
    vsnprintf(text, sizeof text, format, values);
    va_end(values);
    print(text);
  }
};
inline SerialPort Serial;
