#include "StepControl.h"

namespace TeensyStep4
{
    StepControl* StepControl::activeInstance = nullptr;

    StepControl::StepControl()
        : motor(nullptr),
          running(false),
          stepTimerActive(false),
          targetPosition(0),
          accelUpdatePeriod(5.0f)  // 5ms
    {
    }

    StepControl::~StepControl()
    {
        emergencyStop();
    }

    void StepControl::moveAsync(Stepper& m)
    {
        if (running)
        {
            emergencyStop();
            delay(10);
        }

        motor = &m;
        activeInstance = this;
        
        // Target already set by setTargetAbs/Rel
        running = true;
        
        // Determine initial direction
        int32_t distance = targetPosition - motor->currentPosition;
        if (distance > 0)
        {
            motor->setDirection(1);
        }
        else if (distance < 0)
        {
            motor->setDirection(-1);
        }
        else
        {
            // Already at target
            return;
        }
        
        // Start from zero speed
        motor->currentSpeed = 0.0f;
        
        // Start timers
        accelTimer.begin(accelISR, accelUpdatePeriod * 1000);
        stepTimerActive = false;
    }

    void StepControl::move(Stepper& m)
    {
        moveAsync(m);
        
        // Wait until complete
        while (running)
        {
            delay(1);
        }
    }

    void StepControl::setTargetAbs(int32_t position)
    {
        targetPosition = position;
    }

    void StepControl::setTargetRel(int32_t steps)
    {
        if (motor)
        {
            targetPosition = motor->currentPosition + steps;
        }
    }

    void StepControl::stop()
    {
        emergencyStop();
    }

    void StepControl::emergencyStop()
    {
        if (running)
        {
            if (stepTimerActive)
            {
                stepTimer.end();
                stepTimerActive = false;
            }
            accelTimer.end();
            
            if (motor)
            {
                motor->currentSpeed = 0.0f;
            }
            
            running = false;
            activeInstance = nullptr;
        }
    }

    int32_t StepControl::getCurrentSpeed() const
    {
        return motor ? (int32_t)motor->currentSpeed : 0;
    }

    // ISR callbacks
    void StepControl::stepISR()
    {
        if (activeInstance && activeInstance->motor)
        {
            activeInstance->doStep();
        }
    }

    void StepControl::accelISR()
    {
        if (activeInstance && activeInstance->motor)
        {
            activeInstance->doAccel();
        }
    }

    void StepControl::doStep()
    {
        motor->step();
    }

    void StepControl::doAccel()
    {
        if (!running || !motor) return;
        
        int32_t distance = targetPosition - motor->currentPosition;
        float absSpeed = abs(motor->currentSpeed);
        
        // Check if reached target
        if (distance == 0)
        {
            emergencyStop();
            return;
        }
        
        // Calculate deceleration distance
        // d = v^2 / (2*a)
        float decelDistance = (absSpeed * absSpeed) / (2.0f * motor->deceleration);
        
        int direction = (distance > 0) ? 1 : -1;
        int32_t absDistance = abs(distance);
        
        // Determine if we should accelerate or decelerate
        bool shouldDecel = (absDistance <= decelDistance + 10);  // +10 steps safety margin
        
        float delta;
        if (shouldDecel)
        {
            // Decelerate
            delta = motor->deceleration * (accelUpdatePeriod / 1000.0f);
            
            float newSpeed = absSpeed - delta;
            if (newSpeed < 1.0f)
            {
                newSpeed = 1.0f;  // Minimum speed to ensure we reach target
            }
            
            motor->currentSpeed = direction * newSpeed;
        }
        else
        {
            // Accelerate
            delta = motor->acceleration * (accelUpdatePeriod / 1000.0f);
            
            float newSpeed = absSpeed + delta;
            if (newSpeed > motor->maxSpeed)
            {
                newSpeed = motor->maxSpeed;
            }
            
            motor->currentSpeed = direction * newSpeed;
        }
        
        // Update direction if needed
        int currentDir = (motor->currentSpeed >= 0) ? 1 : -1;
        if (currentDir != motor->direction)
        {
            motor->setDirection(currentDir);
            delayMicroseconds(5);
        }
        
        // Update step timer
        absSpeed = abs(motor->currentSpeed);
        if (absSpeed > 1.0f)
        {
            float interval = 1000000.0f / absSpeed;
            
            if (!stepTimerActive)
            {
                stepTimer.begin(stepISR, interval);
                stepTimerActive = true;
            }
            else
            {
                stepTimer.update(interval);
            }
        }
        else
        {
            if (stepTimerActive)
            {
                stepTimer.end();
                stepTimerActive = false;
            }
        }
    }

} // namespace TeensyStep4
