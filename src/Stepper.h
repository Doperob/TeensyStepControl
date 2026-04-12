#pragma once

#include <Arduino.h>
#include <cstdint>
#include <algorithm>

namespace IntervalStep
{
    // Shared constants — included by Stepper, StepControl, and RotateControl
    constexpr int MaxMotors    = 10;  // max motors per controller
    constexpr int MaxInstances = 4;   // max concurrent controller instances

    class Stepper
    {
    public:
        Stepper(int stepPin, int dirPin);

        // Speed & Acceleration
        Stepper& setMaxSpeed(int32_t speed);
        Stepper& setAcceleration(uint32_t accel);
        Stepper& setDeceleration(uint32_t decel);

        // Pull-in speed: motor starts at this speed instead of 0.
        // Use when your motor can handle a small resonance-free "jump" at start.
        // Pull-out speed: motor brakes to this speed before final stop.
        Stepper& setPullInSpeed(int32_t speed);
        Stepper& setPullInOutSpeed(int32_t pullInSpeed, int32_t pullOutSpeed);

        // Pin polarity / direction
        Stepper& setStepPinPolarity(int polarity);  // HIGH (default) or LOW
        Stepper& setInverseRotation(bool inverse);

        // Position
        int32_t getPosition() const { return currentPosition; }
        void    setPosition(int32_t pos) { currentPosition = pos; }

        // Set target directly on the stepper — required for multi-motor moves:
        //   motor1.setTargetAbs(5000);
        //   motor2.setTargetRel(200);
        //   controller.move(motor1, motor2);
        void setTargetAbs(int32_t pos);
        void setTargetRel(int32_t delta);

        // Speed readback
        float getSpeed() const { return currentSpeed; }

        // Constants
        static constexpr int32_t  MAX_VELOCITY     = 300000;
        static constexpr uint32_t MAX_ACCELERATION  = 500000;

    protected:
        friend class RotateControl;
        friend class StepControl;

        // Hardware
        inline void step();
        inline void setDirection(int dir);

        const int stepPin;
        const int dirPin;
        uint8_t polarity;
        uint8_t reverse;

        // State
        volatile int32_t currentPosition;
        volatile float   currentSpeed;   // signed steps/s
        volatile int32_t direction;      // 1 or -1

        // Configuration
        int32_t  maxSpeed;        // steps/s (magnitude)
        int32_t  vPullIn;         // pull-in speed (steps/s)
        int32_t  vPullOut;        // pull-out speed (steps/s)
        uint32_t acceleration;    // steps/s^2
        uint32_t deceleration;    // steps/s^2

        // Bresenham parameters (used by StepControl for multi-motor sync)
        int32_t target;  // absolute target position
        int32_t A;       // steps to travel abs(target - startPos)
        int32_t B;       // Bresenham error accumulator (slave motors only)

        // Sort helpers for multi-motor setup
        static bool cmpDelta(const Stepper* a, const Stepper* b) { return a->A > b->A; }
        static bool cmpAcc  (const Stepper* a, const Stepper* b) { return a->acceleration < b->acceleration; }
        static bool cmpVmin (const Stepper* a, const Stepper* b) { return std::abs(a->maxSpeed) < std::abs(b->maxSpeed); }
        static bool cmpVmax (const Stepper* a, const Stepper* b) { return std::abs(a->maxSpeed) > std::abs(b->maxSpeed); }
    };

    // Inline step / direction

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

} // namespace IntervalStep
