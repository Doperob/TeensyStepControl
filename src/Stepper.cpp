#include "Stepper.h"

namespace TeensyStep4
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
          acceleration(2500),
          deceleration(2500)
    {
        pinMode(stepPin, OUTPUT);
        pinMode(dirPin, OUTPUT);
        digitalWriteFast(stepPin, !polarity);
        setDirection(1);
    }

    Stepper& Stepper::setMaxSpeed(int32_t speed)
    {
        maxSpeed = constrain(abs(speed), 1, MAX_VELOCITY);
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

} // namespace TeensyStep4
