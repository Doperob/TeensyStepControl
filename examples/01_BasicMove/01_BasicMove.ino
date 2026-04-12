/**
 * IntervalStep - Example 01: Basic Move
 * 
 * Demonstrates simple blocking position moves using StepControl.
 * The motor moves to a target position and waits until it arrives
 * before continuing execution.
 * 
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 *   (Connect to your stepper driver, e.g. A4988, DRV8825, TMC2208)
 */

#include <IntervalStep.h>

using namespace IntervalStep;

// Define stepper motor (STEP pin, DIR pin)
Stepper motor(2, 3);

// Position-based controller
StepControl controller;

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Basic Move Example");

    // Configure motor parameters
    motor
        .setMaxSpeed(10000)       // steps/second
        .setAcceleration(20000)   // steps/second^2
        .setDeceleration(20000);  // steps/second^2

    // Zero the position
    motor.setPosition(0);
}

void loop()
{
    Serial.println("Moving to +5000 steps...");
    controller.setTargetAbs(5000);
    controller.move(motor);    // Blocking: waits until move is done
    Serial.print("Arrived at position: ");
    Serial.println(motor.getPosition());
    delay(500);

    Serial.println("Moving to -5000 steps...");
    controller.setTargetAbs(-5000);
    controller.move(motor);
    Serial.print("Arrived at position: ");
    Serial.println(motor.getPosition());
    delay(500);

    Serial.println("Moving +2000 steps relative...");
    controller.setTargetRel(2000);
    controller.move(motor);
    Serial.print("Arrived at position: ");
    Serial.println(motor.getPosition());
    delay(500);

    Serial.println("Returning to home (0)...");
    controller.setTargetAbs(0);
    controller.move(motor);
    Serial.println("Back at home!\n");
    delay(1000);
}
