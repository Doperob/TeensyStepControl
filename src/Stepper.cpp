#include "Stepper.h"

namespace IntervalStep
{
    Stepper::Stepper(int stepPin, int dirPin)
        : stepPin(stepPin),
          dirPin(dirPin),
          polarity(HIGH),
          reverse(false),
          currentPosition(0),
          currentSpeed(0.0f),
          direction(1),
          maxSpeed(800),
          vPullIn(0),
          vPullOut(0),
          acceleration(2500),
          deceleration(2500),
          target(0),
          A(0),
          B(0)
    {
        pinMode(stepPin, OUTPUT);
        pinMode(dirPin, OUTPUT);
        digitalWriteFast(stepPin, !polarity);
        setDirection(1);
    }

    Stepper& Stepper::setMaxSpeed(int32_t speed)
    {
        maxSpeed = constrain(std::abs(speed), 1, MAX_VELOCITY);
        // Also set initial direction if speed is signed
        if (speed < 0) setDirection(-1);
        else           setDirection(1);
        return *this;
    }

    Stepper& Stepper::setAcceleration(uint32_t accel)
    {
        acceleration = min(accel, MAX_ACCELERATION);
        if (acceleration == 0) acceleration = 1;
        return *this;
    }

    Stepper& Stepper::setDeceleration(uint32_t decel)
    {
        deceleration = min(decel, MAX_ACCELERATION);
        if (deceleration == 0) deceleration = 1;
        return *this;
    }

    Stepper& Stepper::setPullInSpeed(int32_t speed)
    {
        vPullIn = vPullOut = constrain(std::abs(speed), 0, MAX_VELOCITY);
        return *this;
    }

    Stepper& Stepper::setPullInOutSpeed(int32_t pullInSpeed, int32_t pullOutSpeed)
    {
        vPullIn  = constrain(std::abs(pullInSpeed),  0, MAX_VELOCITY);
        vPullOut = constrain(std::abs(pullOutSpeed), 0, MAX_VELOCITY);
        return *this;
    }

    Stepper& Stepper::setStepPinPolarity(int pol)
    {
        polarity = (pol == HIGH) ? HIGH : LOW;
        digitalWriteFast(stepPin, !polarity);
        return *this;
    }

    Stepper& Stepper::setInverseRotation(bool inv)
    {
        reverse = inv;
        setDirection(direction);
        return *this;
    }

    void Stepper::setTargetAbs(int32_t pos)
    {
        target = pos;
        A = std::abs(pos - currentPosition);
    }

    void Stepper::setTargetRel(int32_t delta)
    {
        target = currentPosition + delta;
        A = std::abs(delta);
    }

} // namespace IntervalStep
