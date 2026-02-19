#include "RotateControl.h"

namespace TeensyStep4
{
    RotateControl* RotateControl::activeInstance = nullptr;

    RotateControl::RotateControl()
        : motor(nullptr),
          running(false),
          stepTimerActive(false),
          targetSpeed(0.0f),
          stopping(false),
          accelUpdatePeriod(5.0f)  // 5ms = 200 Hz accel updates
    {
    }

    RotateControl::~RotateControl()
    {
        emergencyStop();
    }

    void RotateControl::rotateAsync(Stepper& m)
    {
        if (running)
        {
            // Already running — just update the motor reference if different,
            // do NOT call emergencyStop()+delay() which blocks the main loop.
            motor = &m;
            activeInstance = this;
            stopping = false;
            return;
        }

        motor = &m;
        activeInstance = this;
        running = true;
        stopping = false;
        targetSpeed = 0.0f;

        if (motor->currentSpeed >= 0)
            motor->setDirection(1);
        else
            motor->setDirection(-1);

        // Start acceleration timer (drives speed ramp)
        accelTimer.begin(accelISR, accelUpdatePeriod * 1000);

        // Step timer starts only once accel brings speed above threshold
        stepTimerActive = false;
    }

    void RotateControl::stop()
    {
        stopping = true;
        targetSpeed = 0.0f;
    }

    void RotateControl::emergencyStop()
    {
        if (running)
        {
            stepTimer.end();
            stepTimerActive = false;
            accelTimer.end();
            
            if (motor)
            {
                motor->currentSpeed = 0.0f;
            }
            
            running = false;
            stopping = false;
            activeInstance = nullptr;
        }
    }

    void RotateControl::setSpeed(float speed)
    {
        if (running)
        {
            targetSpeed = speed;
            stopping = false;
        }
    }

    float RotateControl::getCurrentSpeed() const
    {
        return motor ? motor->currentSpeed : 0.0f;
    }

    // ISR Implementations
    void RotateControl::stepISR()
    {
        if (activeInstance && activeInstance->motor)
        {
            activeInstance->doStep();
        }
    }

    void RotateControl::accelISR()
    {
        if (activeInstance && activeInstance->motor)
        {
            activeInstance->doAccel();
        }
    }

    void RotateControl::doStep()
    {
        motor->step();
    }

    void RotateControl::doAccel()
    {
        if (!running || !motor) return;
        
        float currentSpeed = motor->currentSpeed;
        float delta = 0.0f;
        
        // Calculate speed change based on acceleration
        // Delta = accel * time_period
        float accelRate = (stopping || targetSpeed == 0.0f) ? motor->deceleration : motor->acceleration;
        delta = accelRate * (accelUpdatePeriod / 1000.0f);  // steps/s change
        
        // Determine target direction
        int targetDir = (targetSpeed >= 0) ? 1 : -1;
        int currentDir = (currentSpeed >= 0) ? 1 : -1;
        float absTargetSpeed = abs(targetSpeed);
        float absCurrentSpeed = abs(currentSpeed);
        
        // CASE 1: Need to change direction
        if (targetDir != currentDir && absCurrentSpeed > 0.1f)
        {
            // Decelerate to zero first
            if (absCurrentSpeed > delta)
            {
                currentSpeed += (currentSpeed > 0) ? -delta : delta;
            }
            else
            {
                currentSpeed = 0.0f;
            }
        }
        // CASE 2: At zero, about to accelerate in new direction
        else if (absCurrentSpeed < 0.1f && absTargetSpeed > 0.1f)
        {
            // Change direction and start accelerating
            motor->setDirection(targetDir);
            // NOTE: No delayMicroseconds() here — this runs inside an IntervalTimer
            // ISR where interrupts are disabled; micros() never advances = infinite spin.
            // The direction pin setup time is satisfied by the ISR execution time itself
            // before the step timer fires again.
            currentSpeed = targetDir * min(delta, absTargetSpeed);
        }
        // CASE 3: Same direction, adjust speed
        else if (abs(absCurrentSpeed - absTargetSpeed) > 0.1f)
        {
            if (absCurrentSpeed < absTargetSpeed)
            {
                // Accelerate
                float newSpeed = absCurrentSpeed + delta;
                if (newSpeed > absTargetSpeed)
                {
                    newSpeed = absTargetSpeed;
                }
                currentSpeed = currentDir * newSpeed;
            }
            else
            {
                // Decelerate
                float newSpeed = absCurrentSpeed - delta;
                if (newSpeed < absTargetSpeed)
                {
                    newSpeed = absTargetSpeed;
                }
                currentSpeed = currentDir * newSpeed;
            }
        }
        // CASE 4: Stopping
        else if (stopping && absCurrentSpeed > 0.1f)
        {
            if (absCurrentSpeed > delta)
            {
                currentSpeed += (currentSpeed > 0) ? -delta : delta;
            }
            else
            {
                currentSpeed = 0.0f;
            }
        }
        
        // Update motor speed
        motor->currentSpeed = currentSpeed;
        
        // Update step timer frequency
        if (abs(currentSpeed) > 1.0f)
        {
            float interval = 1000000.0f / abs(currentSpeed);
            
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
            // Speed is zero
            if (stepTimerActive)
            {
                stepTimer.end();
                stepTimerActive = false;
            }
            
            motor->currentSpeed = 0.0f;
            
            if (stopping)
            {
                emergencyStop();
            }
        }
    }

} // namespace TeensyStep4
