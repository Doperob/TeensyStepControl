#pragma once

#include "Stepper.h"
#include <Arduino.h>
#include <IntervalTimer.h>

namespace TeensyStep4
{
    /**
     * @brief Async rotation control with proper acceleration/deceleration
     * 
     * Features:
     * - TRUE ASYNC via IntervalTimer
     * - Smooth acceleration/deceleration
     * - Direction changes with automatic decel->accel
     * - Speed override (positive or negative)
     * - Emergency stop
     */
    class RotateControl
    {
    public:
        RotateControl();
        ~RotateControl();

        // Start rotation
        void rotateAsync(Stepper& motor);
        
        // Control
        void stop();                              // Smooth stop (decelerate)
        void emergencyStop();                     // Immediate stop
        
        // Speed control
        void setSpeed(float speed);               // Set target speed
        
        // Status
        bool isRunning() const { return running; }
        float getCurrentSpeed() const;

    protected:
        // ISR callbacks
        static void stepISR();
        static void accelISR();
        
        void doStep();
        void doAccel();

        Stepper* motor;
        IntervalTimer stepTimer;
        IntervalTimer accelTimer;
        
        volatile bool running;
        volatile bool stepTimerActive;        // Track step timer state
        volatile float targetSpeed;           // Target speed (signed)
        volatile bool stopping;
        
        float accelUpdatePeriod;              // Accel update period (ms)
        
        static RotateControl* activeInstance;
    };

} // namespace TeensyStep4
