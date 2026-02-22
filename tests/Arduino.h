#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <map>
#include <vector>
#include <functional>

inline std::map<int, int> _pinStates;
inline std::map<int, int> _pinModes;

inline void pinMode(int pin, int mode)       { _pinModes[pin] = mode; }
inline void digitalWrite(int pin, int v)     { _pinStates[pin] = v; }
inline int  digitalRead(int pin)             { return _pinStates[pin]; }
inline void digitalWriteFast(int pin, int v) { _pinStates[pin] = v; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline void yield() {}
inline void noInterrupts() {}
inline void interrupts() {}

#define HIGH 1
#define LOW  0
#define OUTPUT 1
#define INPUT  0

using std::abs;
using std::min;
using std::max;

template<typename T, typename L, typename H>
T constrain(T v, L lo, H hi) {
    if (v < (T)lo) return (T)lo;
    if (v > (T)hi) return (T)hi;
    return v;
}

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

struct IntervalTimer {
    void (*callback)() = nullptr;
    float intervalUs   = 0.0f;
    bool  active       = false;

    void begin(void (*cb)(), float us) { callback = cb; intervalUs = us; active = true; }
    void update(float us)              { intervalUs = us; }
    void end()                         { active = false; callback = nullptr; }
};
