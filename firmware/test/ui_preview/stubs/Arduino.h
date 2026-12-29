#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <string>
#define IRAM_ATTR
#define INPUT_PULLUP 0
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define CHANGE 2
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
uint32_t millis();
inline uint32_t micros() { return millis() * 1000; }
void delay(int ms);   // advances the simulated clock (preview.cpp)
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline uint32_t analogReadMilliVolts(int) { return 0; }
inline int digitalRead(int) { return 1; }
inline void attachInterrupt(int, void (*)(), int) {}
inline uint32_t getCpuFrequencyMhz() { return 240; }
inline void ledcSetup(int, int, int) {}
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int, int) {}
struct SerialStub {
    std::string in;
    int available() { return (int)in.size(); }
    int read() { int c = in[0]; in.erase(0, 1); return c; }
    int printf(const char *f, ...) { return 0; }
    void println(const char *) {}
    size_t write(const uint8_t *, size_t n) { return n; }
    void flush() {}
    void setTxTimeoutMs(int) {}
};
inline void esp_restart() {}
extern SerialStub Serial;
