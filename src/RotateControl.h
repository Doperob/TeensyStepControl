#pragma once

#include "Stepper.h"   // also brings in MaxMotors, MaxInstances
#include <Arduino.h>
#include "TimerWrapper.h"  // cross-platform timer abstraction (replaces IntervalTimer)

namespace IntervalStep
{
    /**
     * @brief Continuous rotation controller with smooth accel/decel.
     *
     * Rotates one or more motors at a target speed, with real-time
     * speed and acceleration override.  True async via IntervalTimer.
     *
     * Single motor:
     *   motor.setMaxSpeed(8000).setAcceleration(15000);
     *   controller.rotateAsync(motor);
     *   controller.setSpeed(4000);        // absolute speed change
     *   controller.overrideSpeed(0.5f);   // scale to 50% of maxSpeed
     *   controller.stop();
     *
     * Multiple motors (Bresenham-synchronized):
     *   motorX.setMaxSpeed(10000);
     *   motorY.setMaxSpeed( 5000);
     *   controller.rotateAsync(motorX, motorY);
     *
     * Array of motors:
     *   Stepper* motors[] = { &m1, &m2, &m3 };
     *   controller.rotateAsync(motors);
     */
    class RotateControl
    {
    public:
        /**
         * @param pulseWidth      Step pulse width in us  (default 5 us)
         * @param accUpdatePeriod Acceleration update period in us (default 5000 = 5 ms)
         */
        explicit RotateControl(unsigned pulseWidth = 5, unsigned accUpdatePeriod = 5000);
        ~RotateControl();

        // Single motor
        void rotateAsync(Stepper& motor);

        // Multi-motor variadic
        template <typename... Steppers>
        void rotateAsync(Steppers&... steppers);

        // Array of motor pointers
        template <size_t N>
        void rotateAsync(Stepper* (&motors)[N]);

        // Stop
        void stopAsync();      // Non-blocking: decelerate then stop
        void stop();           // Blocking: decelerate then wait
        void emergencyStop();  // Immediate stop

        // Real-time speed control

        // Absolute target speed (steps/s, signed: positive=CW, negative=CCW)
        void setSpeed(float speed);

        // Scale target speed relative to the lead motor's configured maxSpeed.
        // overrideSpeed(0.5f) = run at 50%.
        void overrideSpeed(float factor);

        // Scale acceleration and deceleration ramp rate.
        // overrideAcceleration(2.0f) doubles the ramp rate.
        void overrideAcceleration(float factor);

        // Callback - called from ISR when motor has fully stopped after stop().
        void setCallback(void (*cb)()) { callback = cb; }

        // Status
        bool  isRunning()       const { return running; }
        bool  isOk()            const { return id >= 0; }
        float getCurrentSpeed() const;

    protected:
        // Multi-instance ISR infrastructure
        static RotateControl* instances[MaxInstances];
        int id;

        static void stepISR0();  static void accelISR0();
        static void stepISR1();  static void accelISR1();
        static void stepISR2();  static void accelISR2();
        static void stepISR3();  static void accelISR3();

        using VoidFunc = void(*)();
        static const VoidFunc stepISRs [MaxInstances];
        static const VoidFunc accelISRs[MaxInstances];

        // Internal
        void doRotate(int n);
        void doStep();
        void doAccel();

        Stepper* motorList[MaxMotors + 1];
        Stepper* leadMotor;
        int      motorCount;

        TimerWrapper stepTimer;
        TimerWrapper accelTimer;

        volatile bool  running;
        volatile bool  stepTimerActive;
        volatile float targetSpeed;   // absolute target (steps/s, signed)
        volatile bool  stopping;

        float    accelUpdatePeriodMs;
        unsigned pulseWidthUs;

        float accelOverrideFactor;
        float speedOriginMax;   // original maxSpeed of lead motor at start

        void (*callback)();
    };

    // Template implementations

    template <typename... Steppers>
    void RotateControl::rotateAsync(Steppers&... steppers)
    {
        static_assert(sizeof...(steppers) <= MaxMotors, "Too many motors");
        int i = 0;
        int dummy[] = { (motorList[i++] = &steppers, 0)... };
        (void)dummy;
        motorList[i] = nullptr;
        doRotate((int)sizeof...(steppers));
    }

    template <size_t N>
    void RotateControl::rotateAsync(Stepper* (&motors)[N])
    {
        static_assert(N <= MaxMotors, "Too many motors");
        for (size_t i = 0; i < N; i++) motorList[i] = motors[i];
        motorList[N] = nullptr;
        doRotate((int)N);
    }

} // namespace IntervalStep
