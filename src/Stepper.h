#pragma once

#include <Arduino.h>
#include <cstdint>

namespace TeensyStep4
{
    class Stepper
    {
    public:
        Stepper(int stepPin, int dirPin);

        // Configuration
        Stepper& setMaxSpeed(int32_t speed);
        Stepper& setAcceleration(uint32_t accel);
        Stepper& setDeceleration(uint32_t decel);
        Stepper& setStepPinPolarity(int polarity);
        Stepper& setInverseRotation(bool inverse);

        // Position
        int32_t getPosition() const { return currentPosition; }
        void setPosition(int32_t pos) { currentPosition = pos; }
        
        // Speed
        float getSpeed() const { return currentSpeed; }

        // Constants
        static constexpr int32_t MAX_VELOCITY = 300000;
        static constexpr uint32_t MAX_ACCELERATION = 500000;

    protected:
        friend class RotateControl;
        friend class StepControl;

        // Core stepping
        inline void step();
        inline void setDirection(int dir);

        const int stepPin;
        const int dirPin;
        uint8_t polarity;
        uint8_t reverse;

        volatile int32_t currentPosition;
        volatile float currentSpeed;     // Current speed (steps/s, signed)
        volatile int32_t direction;      // Current direction (1 or -1)
        
        int32_t maxSpeed;                // Max speed (unsigned)
        uint32_t acceleration;           // Acceleration rate
        uint32_t deceleration;           // Deceleration rate
    };

    inline void Stepper::step()
    {
        digitalWriteFast(stepPin, polarity);
        currentPosition += direction;
        delayMicroseconds(1);
        digitalWriteFast(stepPin, !polarity);
    }

    inline void Stepper::setDirection(int dir)
    {
        direction = (dir >= 0) ? 1 : -1;
        digitalWriteFast(dirPin, (direction == 1) ? !reverse : reverse);
    }

} // namespace TeensyStep4
