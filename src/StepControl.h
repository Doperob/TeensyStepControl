#pragma once

#include "Stepper.h"   // also brings in MaxMotors, MaxInstances
#include <Arduino.h>
#include "TimerWrapper.h"  // cross-platform timer abstraction (replaces IntervalTimer)

namespace IntervalStep
{
    /**
     * @brief Position-based movement controller.
     *
     * Moves one or more motors to target positions with
     * smooth acceleration/deceleration.  True async via IntervalTimer.
     *
     * Single-motor (backward-compatible):
     *   controller.setTargetAbs(5000);
     *   controller.move(motor);           // blocking
     *   controller.moveAsync(motor);      // non-blocking
     *
     * Multi-motor synchronized:
     *   motor1.setTargetAbs(10000);
     *   motor2.setTargetRel(500);
     *   controller.move(motor1, motor2);           // both arrive at same time
     *   controller.moveAsync(0.5f, motor1, motor2);// at 50% speed
     *
     * Array of motors:
     *   Stepper* motors[] = { &m1, &m2, &m3 };
     *   controller.moveAsync(motors);
     *
     * Callbacks:
     *   controller.setCallback([]{ Serial.println("done!"); });
     *   controller.moveAsync(motor);
     */
    class StepControl
    {
    public:
        /**
         * @param pulseWidth      Step pulse width in us  (default 5 us)
         * @param accUpdatePeriod Acceleration update period in us (default 5000 = 5 ms)
         */
        explicit StepControl(unsigned pulseWidth = 5, unsigned accUpdatePeriod = 5000);
        ~StepControl();

        // Single-motor convenience (backward compatible)
        void setTargetAbs(int32_t position);
        void setTargetRel(int32_t steps);

        // Blocking move - waits until complete
        void move(Stepper& motor);

        // Non-blocking move
        void moveAsync(Stepper& motor);

        // Multi-motor variadic (synchronized via Bresenham)
        // Targets must be set on each Stepper via motor.setTargetAbs/Rel first.

        // move(m1, m2, ...) - blocking
        template <typename... Steppers>
        void move(Steppers&... steppers) { move(1.0f, steppers...); }

        // move(speedOverride, m1, m2, ...) - blocking, speed scaled by factor
        template <typename... Steppers>
        void move(float speedOverride, Steppers&... steppers);

        // moveAsync(m1, m2, ...) - non-blocking
        template <typename... Steppers>
        void moveAsync(Steppers&... steppers) { moveAsync(1.0f, steppers...); }

        // moveAsync(speedOverride, m1, m2, ...) - non-blocking, speed scaled
        template <typename... Steppers>
        void moveAsync(float speedOverride, Steppers&... steppers);

        // Array of motor pointers
        template <size_t N>
        void move(Stepper* (&motors)[N]) { move(1.0f, motors); }

        template <size_t N>
        void move(float speedOverride, Stepper* (&motors)[N]);

        template <size_t N>
        void moveAsync(Stepper* (&motors)[N]) { moveAsync(1.0f, motors); }

        template <size_t N>
        void moveAsync(float speedOverride, Stepper* (&motors)[N]);

        // Stop
        void stopAsync();      // Non-blocking: decelerate to pull-out speed then stop
        void stop();           // Blocking: decelerate then wait
        void emergencyStop();  // Immediate stop

        // Callback - called from ISR when target is reached. Keep it short!
        void setCallback(void (*cb)()) { callback = cb; }

        // Status
        bool    isRunning()         const { return running; }
        bool    isOk()              const { return id >= 0; }
        int32_t getCurrentSpeed()   const;

        // Returns the pending target set via setTargetAbs/Rel even before a move
        // starts. Once running, reflects the lead motor's live target.
        int32_t getTargetPosition() const;

    protected:
        // Multi-instance ISR infrastructure
        static StepControl* instances[MaxInstances];
        int id;  // index into instances[]

        static void stepISR0();  static void accelISR0();
        static void stepISR1();  static void accelISR1();
        static void stepISR2();  static void accelISR2();
        static void stepISR3();  static void accelISR3();

        using VoidFunc = void(*)();
        static const VoidFunc stepISRs [MaxInstances];
        static const VoidFunc accelISRs[MaxInstances];

        // Internal helpers
        void doMove(int n, float speedOverride);
        void doStep();
        void doAccel();

        // Motor list
        Stepper* motorList[MaxMotors + 1];  // null-terminated
        Stepper* leadMotor;
        int      motorCount;

        // Timers
        TimerWrapper stepTimer;
        TimerWrapper accelTimer;

        // State
        volatile bool running;
        volatile bool stepTimerActive;
        volatile bool stopping;   // stopAsync() sets this

        float    accelUpdatePeriodMs;
        unsigned pulseWidthUs;

        void (*callback)();

        // Single-motor target state (controller-level convenience)
        enum class SingleTarget { NONE, ABS, REL } singleTargetMode;
        int32_t singleTargetPos;

        // FIX 1: pending target stored at setTargetAbs/Rel so getTargetPosition()
        // works correctly before moveAsync() is called.
        int32_t pendingTarget;

        // FIX 2: speed cap computed from (leadMotor->maxSpeed * speedOverride).
        // Stored in doMove() and read every tick in doAccel() so the override
        // actually caps cruise speed throughout the whole move.
        float effectiveMaxSpeed;
    };

    // Template implementations

    template <typename... Steppers>
    void StepControl::moveAsync(float speedOverride, Steppers&... steppers)
    {
        static_assert(sizeof...(steppers) <= MaxMotors, "Too many motors");
        int i = 0;
        int dummy[] = { (motorList[i++] = &steppers, 0)... };
        (void)dummy;
        motorList[i] = nullptr;
        doMove(sizeof...(steppers), speedOverride);
    }

    template <typename... Steppers>
    void StepControl::move(float speedOverride, Steppers&... steppers)
    {
        moveAsync(speedOverride, steppers...);
        while (running) delay(1);
    }

    template <size_t N>
    void StepControl::moveAsync(float speedOverride, Stepper* (&motors)[N])
    {
        static_assert(N <= MaxMotors, "Too many motors");
        for (size_t i = 0; i < N; i++) motorList[i] = motors[i];
        motorList[N] = nullptr;
        doMove((int)N, speedOverride);
    }

    template <size_t N>
    void StepControl::move(float speedOverride, Stepper* (&motors)[N])
    {
        moveAsync(speedOverride, motors);
        while (running) delay(1);
    }

} // namespace IntervalStep
