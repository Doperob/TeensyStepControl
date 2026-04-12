// ============================================================================
// TimerWrapper.h  —  Cross-platform interval timer abstraction
// ============================================================================
//
// Drop-in replacement for Teensy's IntervalTimer.
// Exposes the same three-method API used throughout the library:
//
//   bool begin(callback, microseconds)   — start (or restart) the timer
//   void update(microseconds)            — change period while running
//   void end()                           — stop the timer
//
// On Teensy, TimerWrapper is a transparent alias for IntervalTimer (zero
// overhead, no generated code).  On all other platforms a thin wrapper
// class adapts the platform-specific library to the same interface.
//
// ┌──────────────────────────┬──────────────────────────────────────────────┐
// │ Platform                 │ Required library (Arduino Library Manager)   │
// ├──────────────────────────┼──────────────────────────────────────────────┤
// │ Teensy 3.x / 4.x         │ (none — IntervalTimer ships with Teensyduino)│
// │ ESP32 / S2 / S3 / C3     │ "ESP32TimerInterrupt"     by Khoi Hoang      │
// │ STM32                    │ "STM32TimerInterrupt"     by Khoi Hoang      │
// │ RP2040 (Pi Pico)         │ "RPI_PICO_TimerInterrupt" by Khoi Hoang      │
// │ SAMD21 / SAMD51          │ "SAMDTimerInterrupt"      by Khoi Hoang      │
// │ nRF52 / nRF52840         │ "NRF52_MBED_TimerInterrupt" by Khoi Hoang   │
// │ AVR (Uno / Mega)         │ "TimerOne" (+ "TimerThree" on Mega, max 2)   │
// └──────────────────────────┴──────────────────────────────────────────────┘
//
// Hardware timer limits per platform:
//   Teensy   : 4 simultaneous timers (IntervalTimer)
//   ESP32    : 4 (hardware limit — groups × 2 timers each)
//   STM32    : up to 8 (TIM2 … TIM9; subset present on each chip)
//   RP2040   : 4 (alarm-based)
//   SAMD21   : 3 (TC3 … TC5)
//   SAMD51   : 6 (TC0 … TC5)
//   nRF52    : 4 (NRF_TIMER_1 … 4)
//   AVR      : 2 (TimerOne on all; TimerThree on Mega/Mega2560 only)
//
// Override the per-platform cap by defining TW_MAX_TIMERS before including
// this header, but note you cannot exceed the actual hardware count.
// ============================================================================

#pragma once
#include <Arduino.h>

#ifndef TW_MAX_TIMERS
#  define TW_MAX_TIMERS 8
#endif

// ============================================================================
// TEENSY — alias to native IntervalTimer, zero overhead
// ============================================================================
#if defined(__arm__) && defined(TEENSYDUINO)

#  include <IntervalTimer.h>
   using TimerWrapper = IntervalTimer;

// ============================================================================
// ALL OTHER PLATFORMS — wrapper class
// ============================================================================
#else

// ----------------------------------------------------------------------------
// Platform detection: pull in the right library and configure macros
// ----------------------------------------------------------------------------

#if defined(ESP32)
// ── ESP32 / ESP32-S2 / ESP32-S3 / ESP32-C3 ──────────────────────────────────
#  include <ESP32TimerInterrupt.h>
#  define _TW_MAX_HW     4
#  define _TW_ATTR       IRAM_ATTR
#  define _TW_TRAMP_RET  bool
#  define _TW_TRAMP_ARG  void*
#  define _TW_TRAMP_RVAL true

#elif defined(ARDUINO_ARCH_STM32)
// ── STM32 ────────────────────────────────────────────────────────────────────
#  include <STM32TimerInterrupt.h>
   // Map slot index → hardware timer instance
   static const TIM_TypeDef* _tw_stm32_timers[] = {
       TIM2, TIM3, TIM4, TIM5, TIM6, TIM7, TIM8, TIM9
   };
#  define _TW_MAX_HW     8
#  define _TW_ATTR
#  define _TW_TRAMP_RET  void
#  define _TW_TRAMP_ARG  void    // void() callback — no arg
#  define _TW_TRAMP_RVAL

#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
// ── RP2040 / Pi Pico ─────────────────────────────────────────────────────────
#  include <RPi_Pico_TimerInterrupt.h>
#  define _TW_MAX_HW     4
#  define _TW_ATTR
#  define _TW_TRAMP_RET  bool
#  define _TW_TRAMP_ARG  struct repeating_timer*
#  define _TW_TRAMP_RVAL true

#elif defined(ARDUINO_ARCH_SAMD)
// ── SAMD21 / SAMD51 ──────────────────────────────────────────────────────────
#  include <SAMDTimerInterrupt.h>
#  if defined(__SAMD51__)
   static const SAMDTimerNumber _tw_samd_timers[] = {
       TIMER_TC0, TIMER_TC1, TIMER_TC2, TIMER_TC3, TIMER_TC4, TIMER_TC5
   };
#    define _TW_MAX_HW   6
#  else
   static const SAMDTimerNumber _tw_samd_timers[] = {
       TIMER_TC3, TIMER_TC4, TIMER_TC5
   };
#    define _TW_MAX_HW   3
#  endif
#  define _TW_ATTR
#  define _TW_TRAMP_RET  void
#  define _TW_TRAMP_ARG  void
#  define _TW_TRAMP_RVAL

#elif defined(ARDUINO_ARCH_NRF52) || defined(NRF52_SERIES)
// ── nRF52 / nRF52840 ─────────────────────────────────────────────────────────
#  include <NRF52_MBED_TimerInterrupt.h>
   static const NRF52MBED_Timer_t _tw_nrf_timers[] = {
       NRF_TIMER_1, NRF_TIMER_2, NRF_TIMER_3, NRF_TIMER_4
   };
#  define _TW_MAX_HW     4
#  define _TW_ATTR
#  define _TW_TRAMP_RET  void
#  define _TW_TRAMP_ARG  void
#  define _TW_TRAMP_RVAL

#elif defined(ARDUINO_ARCH_AVR)
// ── AVR (Uno / Mega) ─────────────────────────────────────────────────────────
#  include <TimerOne.h>
#  if defined(ARDUINO_AVR_MEGA) || defined(ARDUINO_AVR_MEGA2560)
#    include <TimerThree.h>
#    define _TW_MAX_HW   2
#  else
#    define _TW_MAX_HW   1
#  endif
#  define _TW_ATTR
#  define _TW_TRAMP_RET  void
#  define _TW_TRAMP_ARG  void
#  define _TW_TRAMP_RVAL

#else
#  error "TimerWrapper: Unsupported platform. Add your board to TimerWrapper.h."
#endif // platform detection

// Clamp to hardware limit
#if TW_MAX_TIMERS > _TW_MAX_HW
#  undef TW_MAX_TIMERS
#  define TW_MAX_TIMERS _TW_MAX_HW
#endif

// ============================================================================
// Shared state — one instance across all translation units (C++17 inline)
// ============================================================================
namespace _tw {
    // Callback table — indexed by slot, written by begin(), read by trampolines
    inline void (*cb[TW_MAX_TIMERS])() = {};

    // Next free slot index (simple bump allocator)
    inline int nextSlot = 0;

// Platform-specific timer-object pointers
#if defined(ESP32)
    inline ESP32Timer* timers[TW_MAX_TIMERS] = {};
#elif defined(ARDUINO_ARCH_STM32)
    inline STM32Timer* timers[TW_MAX_TIMERS] = {};
#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
    inline RPI_PICO_Timer* timers[TW_MAX_TIMERS] = {};
#elif defined(ARDUINO_ARCH_SAMD)
    inline SAMDTimer* timers[TW_MAX_TIMERS] = {};
#elif defined(ARDUINO_ARCH_NRF52) || defined(NRF52_SERIES)
    inline NRF52_MBED_Timer* timers[TW_MAX_TIMERS] = {};
#endif
} // namespace _tw

// ============================================================================
// Trampoline functions
//
// One static function per slot bridges the platform's callback signature
// (which varies) to our internal void() callback table.
//
// Using static gives each translation unit its own copy of the trampoline
// functions, but they all read from the same inline _tw::cb[] array, so
// correctness is preserved. The per-TU duplication is negligible (a handful
// of small functions that the compiler typically inlines away).
// ============================================================================

// Helper macros to stamp out trampolines with the right signature:
#if defined(_TW_TRAMP_ARG) && !defined(ARDUINO_ARCH_STM32) && \
    !defined(ARDUINO_ARCH_SAMD) && !defined(ARDUINO_ARCH_NRF52) && \
    !defined(ARDUINO_ARCH_AVR) && !defined(NRF52_SERIES)
// Platforms where callback takes an argument (ESP32: void*, RP2040: repeating_timer*)
#  define _TW_TRAMPOLINE(N) \
     static _TW_TRAMP_RET _TW_ATTR _tw_tramp_##N(_TW_TRAMP_ARG) { \
         if (_tw::cb[N]) _tw::cb[N]();    \
         return _TW_TRAMP_RVAL;           \
     }
#else
// Platforms where callback is void()
#  define _TW_TRAMPOLINE(N) \
     static void _TW_ATTR _tw_tramp_##N() { if (_tw::cb[N]) _tw::cb[N](); }
#endif

_TW_TRAMPOLINE(0)
_TW_TRAMPOLINE(1)
_TW_TRAMPOLINE(2)
_TW_TRAMPOLINE(3)
_TW_TRAMPOLINE(4)
_TW_TRAMPOLINE(5)
_TW_TRAMPOLINE(6)
_TW_TRAMPOLINE(7)

// Trampoline lookup table (same trick the core code uses for stepISRs[])
#if defined(ESP32)
using _tw_cb_t = bool _TW_ATTR (*)(void*);
#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
using _tw_cb_t = bool (*)(struct repeating_timer*);
#else
using _tw_cb_t = void (*)();
#endif

static const _tw_cb_t _tw_trampolines[8] = {
    _tw_tramp_0, _tw_tramp_1, _tw_tramp_2, _tw_tramp_3,
    _tw_tramp_4, _tw_tramp_5, _tw_tramp_6, _tw_tramp_7
};

// ============================================================================
// TimerWrapper class
// ============================================================================

class TimerWrapper {
public:
    TimerWrapper() : _slot(-1), _active(false)
    {
        if (_tw::nextSlot < TW_MAX_TIMERS) {
            _slot = _tw::nextSlot++;
        }
        // else: all hardware timers are exhausted; begin() will return false
    }

    ~TimerWrapper() { end(); }

    // ── begin() ──────────────────────────────────────────────────────────────
    // Start (or restart) the timer with the given period in microseconds.
    // Accepts float or any integer type, matching IntervalTimer's overload set.

    template <typename T>
    bool begin(void (*callback)(), T microseconds)
    {
        return _begin(callback, (uint32_t)microseconds);
    }

    // float overload — preserves sub-µs precision used by IntervalServo
    bool begin(void (*callback)(), float microseconds)
    {
        return _begin(callback, (uint32_t)(microseconds + 0.5f));
    }

    bool begin(void (*callback)(), double microseconds)
    {
        return _begin(callback, (uint32_t)(microseconds + 0.5));
    }

    // ── update() ─────────────────────────────────────────────────────────────
    // Change the period while the timer is running.

    template <typename T>
    void update(T microseconds) { _update((uint32_t)microseconds); }

    void update(float  microseconds) { _update((uint32_t)(microseconds + 0.5f)); }
    void update(double microseconds) { _update((uint32_t)(microseconds + 0.5)); }

    // ── end() ────────────────────────────────────────────────────────────────
    void end()
    {
        if (!_active || _slot < 0) return;

#if defined(ESP32)
        if (_tw::timers[_slot]) _tw::timers[_slot]->stopTimer();

#elif defined(ARDUINO_ARCH_STM32) || defined(ARDUINO_ARCH_SAMD) || \
      defined(ARDUINO_ARCH_NRF52) || defined(NRF52_SERIES)   || \
      defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
        if (_tw::timers[_slot]) _tw::timers[_slot]->stopTimer();

#elif defined(ARDUINO_ARCH_AVR)
        if      (_slot == 0) Timer1.stop();
#  if _TW_MAX_HW >= 2
        else if (_slot == 1) Timer3.stop();
#  endif
#endif
        _tw::cb[_slot] = nullptr;
        _active = false;
    }

    // ── isOk() ───────────────────────────────────────────────────────────────
    // True when a hardware timer was successfully allocated for this instance.
    bool isOk() const { return _slot >= 0; }

private:
    int  _slot;
    bool _active;

    // ── _begin() ─────────────────────────────────────────────────────────────
    bool _begin(void (*callback)(), uint32_t us)
    {
        if (_slot < 0) return false;
        if (_active) end();

        _tw::cb[_slot] = callback;

#if defined(ESP32)
        // Re-create the ESP32Timer object to guarantee a clean state.
        delete _tw::timers[_slot];
        _tw::timers[_slot] = new ESP32Timer(_slot);
        _active = _tw::timers[_slot]->attachInterruptInterval(
                      (uint64_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_STM32)
        delete _tw::timers[_slot];
        _tw::timers[_slot] = new STM32Timer(
            (TIM_TypeDef*)_tw_stm32_timers[_slot]);
        _active = _tw::timers[_slot]->attachInterruptInterval(
                      (uint32_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
        delete _tw::timers[_slot];
        _tw::timers[_slot] = new RPI_PICO_Timer(_slot);
        _active = _tw::timers[_slot]->attachInterruptInterval(
                      (uint64_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_SAMD)
        delete _tw::timers[_slot];
        _tw::timers[_slot] = new SAMDTimer(_tw_samd_timers[_slot]);
        _active = _tw::timers[_slot]->attachInterruptInterval(
                      (uint64_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_NRF52) || defined(NRF52_SERIES)
        delete _tw::timers[_slot];
        _tw::timers[_slot] = new NRF52_MBED_Timer(_tw_nrf_timers[_slot]);
        _active = _tw::timers[_slot]->attachInterruptInterval(
                      (uint32_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_AVR)
        if (_slot == 0) {
            Timer1.initialize((long)us);
            Timer1.attachInterrupt(_tw_trampolines[0]);
        }
#  if _TW_MAX_HW >= 2
        else if (_slot == 1) {
            Timer3.initialize((long)us);
            Timer3.attachInterrupt(_tw_trampolines[1]);
        }
#  endif
        _active = true;
#endif
        return _active;
    }

    // ── _update() ────────────────────────────────────────────────────────────
    void _update(uint32_t us)
    {
        if (!_active || _slot < 0) return;

#if defined(ESP32)
        // stopTimer + re-attach is the safest approach on ESP32.
        if (_tw::timers[_slot]) {
            _tw::timers[_slot]->stopTimer();
            _tw::timers[_slot]->attachInterruptInterval(
                (uint64_t)us, _tw_trampolines[_slot]);
        }

#elif defined(ARDUINO_ARCH_STM32)
        // setInterval() changes the period without stopping on STM32.
        if (_tw::timers[_slot])
            _tw::timers[_slot]->setInterval((uint32_t)us, _tw_trampolines[_slot]);

#elif defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_RASPBERRY_PI_PICO)
        if (_tw::timers[_slot]) {
            _tw::timers[_slot]->stopTimer();
            _tw::timers[_slot]->attachInterruptInterval(
                (uint64_t)us, _tw_trampolines[_slot]);
        }

#elif defined(ARDUINO_ARCH_SAMD)
        if (_tw::timers[_slot]) {
            _tw::timers[_slot]->stopTimer();
            _tw::timers[_slot]->attachInterruptInterval(
                (uint64_t)us, _tw_trampolines[_slot]);
        }

#elif defined(ARDUINO_ARCH_NRF52) || defined(NRF52_SERIES)
        if (_tw::timers[_slot]) {
            _tw::timers[_slot]->stopTimer();
            _tw::timers[_slot]->attachInterruptInterval(
                (uint32_t)us, _tw_trampolines[_slot]);
        }

#elif defined(ARDUINO_ARCH_AVR)
        if      (_slot == 0) Timer1.setPeriod((long)us);
#  if _TW_MAX_HW >= 2
        else if (_slot == 1) Timer3.setPeriod((long)us);
#  endif
#endif
    }
};

#endif // !TEENSYDUINO
