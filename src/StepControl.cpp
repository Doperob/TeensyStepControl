#include "StepControl.h"
#include <algorithm>

namespace TeensyStep4
{
    // ── Static member initialisation ─────────────────────────────────────────

    StepControl* StepControl::instances[MaxInstances] = { nullptr, nullptr, nullptr, nullptr };

    void StepControl::stepISR0()  { if (instances[0]) instances[0]->doStep();  }
    void StepControl::stepISR1()  { if (instances[1]) instances[1]->doStep();  }
    void StepControl::stepISR2()  { if (instances[2]) instances[2]->doStep();  }
    void StepControl::stepISR3()  { if (instances[3]) instances[3]->doStep();  }
    void StepControl::accelISR0() { if (instances[0]) instances[0]->doAccel(); }
    void StepControl::accelISR1() { if (instances[1]) instances[1]->doAccel(); }
    void StepControl::accelISR2() { if (instances[2]) instances[2]->doAccel(); }
    void StepControl::accelISR3() { if (instances[3]) instances[3]->doAccel(); }

    const StepControl::VoidFunc StepControl::stepISRs[MaxInstances]  = { stepISR0,  stepISR1,  stepISR2,  stepISR3  };
    const StepControl::VoidFunc StepControl::accelISRs[MaxInstances] = { accelISR0, accelISR1, accelISR2, accelISR3 };

    // ── Constructor / Destructor ──────────────────────────────────────────────

    StepControl::StepControl(unsigned pulseWidth, unsigned accUpdatePeriod)
        : id(-1),
          leadMotor(nullptr),
          motorCount(0),
          running(false),
          stepTimerActive(false),
          stopping(false),
          accelUpdatePeriodMs(accUpdatePeriod / 1000.0f),
          pulseWidthUs(pulseWidth),
          callback(nullptr),
          singleTargetMode(SingleTarget::NONE),
          singleTargetPos(0),
          pendingTarget(0),        // FIX 1: initialise
          effectiveMaxSpeed(0.0f)  // FIX 2: initialise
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

    StepControl::~StepControl()
    {
        emergencyStop();
        if (id >= 0) instances[id] = nullptr;
    }

    // ── Single-motor convenience ──────────────────────────────────────────────

    void StepControl::setTargetAbs(int32_t position)
    {
        singleTargetPos  = position;
        singleTargetMode = SingleTarget::ABS;
        pendingTarget    = position;   // FIX 1: store so getTargetPosition() works immediately
    }

    void StepControl::setTargetRel(int32_t steps)
    {
        singleTargetPos  = steps;
        singleTargetMode = SingleTarget::REL;
        stopping         = false;
        // For REL we can't know the absolute target yet (we don't have the motor
        // position here), so leave pendingTarget unchanged until doMove resolves it.
    }

    void StepControl::moveAsync(Stepper& m)
    {
        motorList[0] = &m;
        motorList[1] = nullptr;

        if (singleTargetMode == SingleTarget::ABS)
            m.setTargetAbs(singleTargetPos);
        else if (singleTargetMode == SingleTarget::REL)
        {
            m.setTargetRel(singleTargetPos);
            pendingTarget = m.target;  // FIX 1: now we know the absolute target
        }
        // SingleTarget::NONE → target already set on motor; sync pendingTarget
        if (singleTargetMode == SingleTarget::NONE)
            pendingTarget = m.target;

        singleTargetMode = SingleTarget::NONE;  // consume

        doMove(1, 1.0f);
    }

    void StepControl::move(Stepper& m)
    {
        moveAsync(m);
        while (running) delay(1);
    }

    // ── Core movement logic ───────────────────────────────────────────────────

    void StepControl::doMove(int n, float speedOverride)
    {
        if (id < 0) return;
        if (running) emergencyStop();

        singleTargetMode = SingleTarget::NONE;
        motorCount = n;

        std::sort(motorList, motorList + n, Stepper::cmpDelta);
        leadMotor = motorList[0];

        if (leadMotor->A == 0) return;

        // Set direction on all motors
        for (int i = 0; i < n; i++)
        {
            int dir = (motorList[i]->target >= motorList[i]->currentPosition) ? 1 : -1;
            motorList[i]->setDirection(dir);
        }

        // Bresenham B values for slave motors
        for (int i = 1; i < n; i++)
            motorList[i]->B = 2 * motorList[i]->A - leadMotor->A;

        // FIX 1: sync pendingTarget from lead motor now that it's resolved
        pendingTarget = leadMotor->target;

        // FIX 2: compute and STORE the effective max speed so doAccel() can use it
        effectiveMaxSpeed = leadMotor->maxSpeed * speedOverride;
        if (effectiveMaxSpeed < 1.0f) effectiveMaxSpeed = 1.0f;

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

    void StepControl::doStep()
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

    void StepControl::doAccel()
    {
        if (!running || !leadMotor) return;

        int32_t distance    = leadMotor->target - leadMotor->currentPosition;
        float   absSpeed    = std::abs(leadMotor->currentSpeed);

        // ── Check arrival ─────────────────────────────────────────────────
        if (distance == 0)
        {
            emergencyStop();
            if (callback) callback();
            return;
        }

        // FIX 2: use effectiveMaxSpeed (already capped by override) instead of
        //        reading leadMotor->maxSpeed directly each tick.
        float vMax     = effectiveMaxSpeed;
        float vPullOut = (float)leadMotor->vPullOut;
        int   dir      = (distance > 0) ? 1 : -1;
        int32_t absDistance = std::abs(distance);

        // Deceleration distance to reach vPullOut:  d = (v² - vPO²) / (2·a)
        float vPO_sq   = vPullOut * vPullOut;
        float decelDist = (absSpeed * absSpeed - vPO_sq) / (2.0f * leadMotor->deceleration);
        if (decelDist < 0.0f) decelDist = 0.0f;

        float dt    = accelUpdatePeriodMs / 1000.0f;
        float delta;

        if (stopping)
        {
            delta = leadMotor->deceleration * dt;
            float newSpeed = absSpeed - delta;
            if (newSpeed <= vPullOut)
            {
                emergencyStop();
                if (callback) callback();
                return;
            }
            leadMotor->currentSpeed = dir * newSpeed;
        }
        else if ((float)absDistance <= decelDist + 1.0f)
        {
            // Deceleration phase
            delta = leadMotor->deceleration * dt;
            float newSpeed = absSpeed - delta;
            if (newSpeed < vPullOut + 1.0f) newSpeed = vPullOut + 1.0f;
            leadMotor->currentSpeed = dir * newSpeed;
        }
        else
        {
            // Acceleration phase — clamp to effectiveMaxSpeed, not full maxSpeed
            delta = leadMotor->acceleration * dt;
            float newSpeed = absSpeed + delta;
            if (newSpeed > vMax) newSpeed = vMax;
            leadMotor->currentSpeed = dir * newSpeed;
        }

        // Update direction pin if needed
        int curDir = (leadMotor->currentSpeed >= 0) ? 1 : -1;
        if (curDir != leadMotor->direction)
            leadMotor->setDirection(curDir);

        // Update step timer
        absSpeed = std::abs(leadMotor->currentSpeed);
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
        }
    }

    // ── Stop methods ──────────────────────────────────────────────────────────

    void StepControl::stopAsync()
    {
        if (!running || !leadMotor) return;
        stopping = true;
    }

    void StepControl::stop()
    {
        stopAsync();
        while (running) delay(1);
    }

    void StepControl::emergencyStop()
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

    int32_t StepControl::getCurrentSpeed() const
    {
        return leadMotor ? (int32_t)leadMotor->currentSpeed : 0;
    }

    // FIX 1: return pendingTarget before a move starts; lead motor target once running.
    int32_t StepControl::getTargetPosition() const
    {
        if (running && leadMotor) return leadMotor->target;
        return pendingTarget;
    }

} // namespace TeensyStep4
