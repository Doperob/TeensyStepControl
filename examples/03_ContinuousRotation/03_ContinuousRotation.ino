/**
 * IntervalStep - Example 03: Continuous Rotation
 * 
 * Demonstrates velocity-based continuous rotation using RotateControl.
 * The motor spins indefinitely at the set speed until stop() or
 * emergencyStop() is called. Direction is determined by the sign of
 * the motor's maxSpeed (positive = forward, negative = reverse).
 * 
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper motor(2, 3);
RotateControl controller;

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Continuous Rotation Example");

    motor
        .setMaxSpeed(12000)      // Target rotation speed (steps/s)
        .setAcceleration(8000)   // Ramp-up rate
        .setDeceleration(8000);  // Ramp-down rate (for stop())
}

void loop()
{
    // --- Spin forward ---
    Serial.println("Spinning FORWARD at 12000 steps/s...");
    motor.setMaxSpeed(12000);
    controller.rotateAsync(motor);

    delay(3000);

    // Smooth stop (decelerates)
    Serial.println("Smooth stop...");
    controller.stop();
    // Wait until fully stopped
    while (controller.isRunning()) delay(10);
    Serial.println("Stopped.");
    delay(1000);

    // --- Spin in reverse ---
    Serial.println("Spinning REVERSE at 8000 steps/s...");
    motor.setMaxSpeed(-8000);    // Negative = reverse direction
    controller.rotateAsync(motor);

    delay(3000);

    // Emergency stop (immediate)
    Serial.println("Emergency stop!");
    controller.emergencyStop();
    Serial.println("Stopped.\n");
    delay(1000);
}
