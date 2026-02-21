#include "RotateControl.h"
#include <algorithm>

namespace TeensyStep4
{
    // ── Static member initialisation ─────────────────────────────────────────

    RotateControl* RotateControl::instances[MaxInstances] = { nullptr, nullptr, nullptr, nullptr };

    void RotateControl::stepISR0()  { if (instances[0]) instances[0]->doStep();  }
    void RotateControl::stepISR1()  { if (instances[1]) instances[1]->doStep();  }
    void RotateControl::stepISR2()  { if (instances[2]) instances[2]->doStep();  }
    void RotateControl::stepISR3()  { if (instances[3]) instances[3]->doStep();  }
    void RotateControl::accelISR0() { if (instances[0]) instances[0]->doAccel(); }
    void RotateControl::accelISR1() { if (instances[1]) instances[1]->doAccel(); }
    void RotateControl::accelISR2() { if (instances[2]) instances[2]->doAccel(); }
    void RotateControl::accelISR3() { if (instances[3]) instances[3]->doAccel(); }

    const RotateControl::VoidFunc RotateControl::stepISRs [MaxInstances] = { stepISR0, stepISR1, stepISR2, stepISR3 };
    const RotateControl::VoidFunc RotateControl::accelISRs[MaxInstances] = { accelISR0, accelISR1, accelISR2, accelISR3 };

    // ── Constructor / Destructor ──────────────────────────────────────────────

    RotateControl::RotateControl(unsigned pulseWidth, unsigned accUpdatePeriod)
        : id(-1),
          leadMotor(nullptr),
          motorCount(0),
          running(false),
          stepTimerActive(false),
          targetSpeed(0.0f),
          stopping(false),
          accelUpdatePeriodMs(accUpdatePeriod / 1000.0f),
          pulseWidthUs(pulseWidth),
          accelOverrideFactor(1.0f),
          speedOriginMax(0.0f),
          callback(nullptr)
    {
        for (int i = 0; i < MaxInstances; i++)
        {
            if (instances[i] == nullptr)
            {
                id = i;
                instances[i] = this;
                break;
            }
        }
        for (int i = 0; i <= MaxMotors; i++) motorList[i] = nullptr;
    }

    RotateControl::~RotateControl()
    {
        emergencyStop();
        if (id >= 0) instances[id] = nullptr;
    }

    // ── Single-motor convenience ──────────────────────────────────────────────

    void RotateControl::rotateAsync(Stepper& m)
    {
        motorList[0] = &m;
        motorList[1] = nullptr;
        doRotate(1);
    }

    // ── Core rotation start ───────────────────────────────────────────────────

    void RotateControl::doRotate(int n)
    {
        if (id < 0) return;

        // Allow re-configuration while running (e.g. change speed)
        if (running) emergencyStop();

        motorCount = n;

        // Lead motor = one with highest |vMax| (Bresenham master)
        std::sort(motorList, motorList + n, Stepper::cmpVmax);
        leadMotor = motorList[0];

        if (leadMotor->maxSpeed == 0) return;

        // Set direction on all motors from maxSpeed sign
        for (int i = 0; i < n; i++)
        {
            int dir = (motorList[i]->maxSpeed >= 0) ? 1 : -1;
            motorList[i]->setDirection(dir);
        }

        // Bresenham parameters for slave motors
        int32_t leadA = std::abs(leadMotor->maxSpeed);
        for (int i = 1; i < n; i++)
        {
            motorList[i]->A = std::abs(motorList[i]->maxSpeed);
            motorList[i]->B = 2 * motorList[i]->A - leadA;
        }
        leadMotor->A = leadA;

        // Target speed = maxSpeed of lead motor (signed)
        speedOriginMax    = (float)leadMotor->maxSpeed;
        targetSpeed       = speedOriginMax;
        accelOverrideFactor = 1.0f;

        leadMotor->currentSpeed = (float)leadMotor->vPullIn;

        running         = true;
        stopping        = false;
        stepTimerActive = false;

        accelTimer.begin(accelISRs[id], (uint32_t)(accelUpdatePeriodMs * 1000.0f));

        if (leadMotor->vPullIn > 0)
        {
            float interval = 1000000.0f / (float)leadMotor->vPullIn;
            stepTimer.begin(stepISRs[id], (uint32_t)interval);
            stepTimerActive = true;
        }
    }

    // ── ISR implementations ───────────────────────────────────────────────────

    void RotateControl::doStep()
    {
        leadMotor->step();

        for (int i = 1; i < motorCount && motorList[i] != nullptr; i++)
        {
            Stepper* slave = motorList[i];
            if (slave->B >= 0)
            {
                slave->step();
                slave->B -= leadMotor->A;
            }
            slave->B += slave->A;
        }
    }

    void RotateControl::doAccel()
    {
        if (!running || !leadMotor) return;

        float currentSpeed = leadMotor->currentSpeed;
        float absCurrentSpeed = std::abs(currentSpeed);
        float absTargetSpeed  = std::abs(targetSpeed);
        int   targetDir  = (targetSpeed >= 0.0f) ? 1 : -1;
        int   currentDir = (currentSpeed >= 0.0f) ? 1 : -1;

        float effAccel = leadMotor->acceleration * accelOverrideFactor;
        float effDecel = leadMotor->deceleration * accelOverrideFactor;
        float dt       = accelUpdatePeriodMs / 1000.0f;
        float vPO      = (float)leadMotor->vPullOut;

        // ── Stopping ──────────────────────────────────────────────────────
        if (stopping)
        {
            float delta = effDecel * dt;
            float newSpeed = absCurrentSpeed - delta;
            if (newSpeed <= vPO)
            {
                emergencyStop();
                if (callback) callback();
                return;
            }
            leadMotor->currentSpeed = currentDir * newSpeed;
        }
        // ── Direction change: decelerate to zero first ─────────────────────
        else if (targetDir != currentDir && absCurrentSpeed > 0.1f)
        {
            float delta = effDecel * dt;
            float newSpeed = absCurrentSpeed - delta;
            if (newSpeed < 0.0f) newSpeed = 0.0f;
            leadMotor->currentSpeed = currentDir * newSpeed;
        }
        // ── At zero, begin moving in new direction ─────────────────────────
        else if (absCurrentSpeed < 0.1f && absTargetSpeed > 0.1f)
        {
            float delta = effAccel * dt;
            float newSpeed = std::min(delta, absTargetSpeed);
            if (newSpeed < vPO) newSpeed = vPO;
            leadMotor->currentSpeed = targetDir * newSpeed;
            leadMotor->setDirection(targetDir);
        }
        // ── Accelerate toward target speed ─────────────────────────────────
        else if (absCurrentSpeed < absTargetSpeed)
        {
            float delta = effAccel * dt;
            float newSpeed = absCurrentSpeed + delta;
            if (newSpeed > absTargetSpeed) newSpeed = absTargetSpeed;
            leadMotor->currentSpeed = currentDir * newSpeed;
        }
        // ── Decelerate toward target speed ─────────────────────────────────
        else if (absCurrentSpeed > absTargetSpeed)
        {
            float delta = effDecel * dt;
            float newSpeed = absCurrentSpeed - delta;
            if (newSpeed < absTargetSpeed) newSpeed = absTargetSpeed;
            leadMotor->currentSpeed = currentDir * newSpeed;
        }

        // ── Update direction pin if needed ────────────────────────────────
        int newDir = (leadMotor->currentSpeed >= 0) ? 1 : -1;
        if (newDir != leadMotor->direction)
            leadMotor->setDirection(newDir);

        // ── Update step timer ─────────────────────────────────────────────
        float absSpeed = std::abs(leadMotor->currentSpeed);
        if (absSpeed > 0.5f)
        {
            uint32_t intervalUs = (uint32_t)(1000000.0f / absSpeed);
            if (!stepTimerActive)
            {
                stepTimer.begin(stepISRs[id], intervalUs);
                stepTimerActive = true;
            }
            else
            {
                stepTimer.update(intervalUs);
            }
        }
        else
        {
            if (stepTimerActive)
            {
                stepTimer.end();
                stepTimerActive = false;
            }
            leadMotor->currentSpeed = 0.0f;

            if (stopping)
            {
                emergencyStop();
                if (callback) callback();
            }
        }
    }

    // ── Speed/acceleration overrides ──────────────────────────────────────────

    void RotateControl::setSpeed(float speed)
    {
        if (!running) return;
        noInterrupts();
        targetSpeed = speed;
        stopping    = false;
        interrupts();
    }

    void RotateControl::overrideSpeed(float factor)
    {
        if (!running) return;
        noInterrupts();
        targetSpeed = speedOriginMax * factor;
        stopping    = false;
        interrupts();
    }

    void RotateControl::overrideAcceleration(float factor)
    {
        if (factor <= 0.0f) return;
        noInterrupts();
        accelOverrideFactor = factor;
        interrupts();
    }

    // ── Stop ──────────────────────────────────────────────────────────────────

    void RotateControl::stopAsync()
    {
        if (!running) return;
        noInterrupts();
        stopping    = true;
        targetSpeed = 0.0f;
        interrupts();
    }

    void RotateControl::stop()
    {
        stopAsync();
        while (running) delay(1);
    }

    void RotateControl::emergencyStop()
    {
        if (!running) return;

        if (stepTimerActive)
        {
            stepTimer.end();
            stepTimerActive = false;
        }
        accelTimer.end();

        if (leadMotor) leadMotor->currentSpeed = 0.0f;

        running  = false;
        stopping = false;
    }

    // ── Status ────────────────────────────────────────────────────────────────

    float RotateControl::getCurrentSpeed() const
    {
        return leadMotor ? leadMotor->currentSpeed : 0.0f;
    }

} // namespace TeensyStep4
