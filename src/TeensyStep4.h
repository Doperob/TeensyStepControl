#pragma once

/**
 * @file TeensyStep4.h
 * @brief Async stepper control for Teensy 4.x — Enhanced Edition
 * @version 4.1.0
 *
 * Merges all functionality from the original TeensyStep library into the
 * Teensy-4-native IntervalTimer architecture.
 *
 * ─────────────────────────────────────────────────────────────────────────────
 * QUICK-START
 * ─────────────────────────────────────────────────────────────────────────────
 *
 * #include <TeensyStep4.h>
 *
 * Stepper motor(2, 3);        // STEP pin 2, DIR pin 3
 * StepControl   stepCtrl;
 * RotateControl rotCtrl;
 *
 * void setup() {
 *   motor.setMaxSpeed(10000)
 *        .setAcceleration(20000)
 *        .setDeceleration(20000)
 *        .setPullInSpeed(200);   // optional: jump-start at 200 steps/s
 *
 *   // ── Blocking position move ─────────────────────────────────────────────
 *   stepCtrl.setTargetAbs(5000);
 *   stepCtrl.move(motor);       // waits until done
 *
 *   // ── Non-blocking position move ─────────────────────────────────────────
 *   motor.setTargetRel(1000);   // set target on stepper (multi-motor style)
 *   stepCtrl.moveAsync(motor);
 *   while (stepCtrl.isRunning()) doOtherStuff();
 *
 *   // ── Synchronized multi-motor move ─────────────────────────────────────
 *   motor1.setTargetRel(10000);
 *   motor2.setTargetRel(5000);
 *   stepCtrl.move(motor1, motor2);   // arrive at the same time!
 *   stepCtrl.moveAsync(0.5f, m1, m2, m3); // at 50% speed
 *
 *   // ── Continuous rotation ────────────────────────────────────────────────
 *   motor.setMaxSpeed(8000);
 *   rotCtrl.rotateAsync(motor);
 *   rotCtrl.overrideSpeed(0.5f);    // slow to 50%
 *   rotCtrl.overrideAcceleration(2.0f); // ramp twice as fast
 *   rotCtrl.stop();
 *
 *   // ── Synchronized rotation ─────────────────────────────────────────────
 *   motorX.setMaxSpeed(10000);
 *   motorY.setMaxSpeed( 5000);
 *   rotCtrl.rotateAsync(motorX, motorY); // Bresenham-synced
 * }
 *
 * ─────────────────────────────────────────────────────────────────────────────
 * API SUMMARY
 * ─────────────────────────────────────────────────────────────────────────────
 *
 * Stepper
 *   .setMaxSpeed(steps_per_s)           signed → sets direction too
 *   .setAcceleration(steps_per_s2)
 *   .setDeceleration(steps_per_s2)
 *   .setPullInSpeed(steps_per_s)        start/stop speed (avoids lost steps)
 *   .setPullInOutSpeed(pullIn, pullOut) separate in / out speeds
 *   .setStepPinPolarity(HIGH|LOW)
 *   .setInverseRotation(bool)
 *   .setTargetAbs(pos)                  for multi-motor use
 *   .setTargetRel(delta)                for multi-motor use
 *   .getPosition()
 *   .setPosition(pos)
 *   .getSpeed()
 *
 * StepControl(pulseWidth=5µs, accPeriod=5000µs)
 *   .setTargetAbs(pos)                  single-motor convenience
 *   .setTargetRel(delta)                single-motor convenience
 *   .move(motor)                        blocking, single motor
 *   .move(m1, m2, ...)                  blocking, synchronized
 *   .move(speedFactor, m1, m2, ...)     blocking, synchronized, scaled speed
 *   .move(speedFactor, Stepper*[N])     blocking, array
 *   .moveAsync(motor)
 *   .moveAsync(m1, m2, ...)
 *   .moveAsync(speedFactor, m1, m2, ...)
 *   .moveAsync(speedFactor, Stepper*[N])
 *   .stopAsync()                        smooth decel (non-blocking)
 *   .stop()                             smooth decel (blocking)
 *   .emergencyStop()                    instant stop
 *   .setCallback(fn)                    called when target reached
 *   .isRunning()
 *   .isOk()                             false if >4 controllers created
 *   .getCurrentSpeed()
 *   .getTargetPosition()
 *
 * RotateControl(pulseWidth=5µs, accPeriod=5000µs)
 *   .rotateAsync(motor)
 *   .rotateAsync(m1, m2, ...)           synchronized
 *   .rotateAsync(Stepper*[N])           array
 *   .setSpeed(steps_per_s)             absolute real-time speed change
 *   .overrideSpeed(factor)             scale relative to configured maxSpeed
 *   .overrideAcceleration(factor)      scale accel/decel ramp rate
 *   .stopAsync()                        smooth decel (non-blocking)
 *   .stop()                             smooth decel (blocking)
 *   .emergencyStop()                    instant stop
 *   .setCallback(fn)                    called when fully stopped
 *   .isRunning()
 *   .isOk()
 *   .getCurrentSpeed()
 *
 * ─────────────────────────────────────────────────────────────────────────────
 * RESOURCE LIMITS (Teensy 4)
 * ─────────────────────────────────────────────────────────────────────────────
 *  • Each controller uses 2 IntervalTimers (step + accel).
 *  • Teensy 4 has 4 hardware PITs → max 2 concurrent controllers total.
 *  • Up to 4 StepControl OR 4 RotateControl instances can be created
 *    (they register on construction), but only 2 can run simultaneously.
 *  • Each controller supports up to MaxMotors (10) synchronized steppers.
 * ─────────────────────────────────────────────────────────────────────────────
 */

#include "Stepper.h"
#include "RotateControl.h"
#include "StepControl.h"

// Expose classes without namespace prefix (matches original TeensyStep API)
using Stepper       = TeensyStep4::Stepper;
using RotateControl = TeensyStep4::RotateControl;
using StepControl   = TeensyStep4::StepControl;
