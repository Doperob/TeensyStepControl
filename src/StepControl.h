#pragma once

#include "Stepper.h"
#include <Arduino.h>
#include <IntervalTimer.h>

namespace TeensyStep4
{
    /**
     * @brief Position-based movement control
     * 
     * Move motor to specific positions with acceleration/deceleration
     * TRUE ASYNC operation
     */
    class StepControl
    {
    public:
        StepControl();
        ~StepControl();

        // Blocking move (waits until complete)
        void move(Stepper& motor);
        
        // Non-blocking move (async)
        void moveAsync(Stepper& motor);
        
        // Set target position
        void setTargetAbs(int32_t position);
        void setTargetRel(int32_t steps);
        
        // Control
        void stop();
        void emergencyStop();
        
        // Status
        bool isRunning() const { return running; }
        int32_t getCurrentSpeed() const;
        int32_t getTargetPosition() const { return targetPosition; }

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
        volatile bool stepTimerActive;
        volatile int32_t targetPosition;
        
        float accelUpdatePeriod;
        
        static StepControl* activeInstance;
    };

} // namespace TeensyStep4
