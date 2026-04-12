/**
 * IntervalStep - Example 02: Async Move
 * 
 * Demonstrates non-blocking position moves using moveAsync().
 * The motor moves in the background while the main loop continues
 * to execute — great for reading sensors or doing other work
 * while the motor is in motion.
 * 
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper motor(2, 3);
StepControl controller;

uint32_t lastPrint = 0;

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Async Move Example");

    motor
        .setMaxSpeed(8000)
        .setAcceleration(15000)
        .setDeceleration(15000);

    motor.setPosition(0);

    // Start first async move
    controller.setTargetAbs(10000);
    controller.moveAsync(motor);
    Serial.println("Async move started to 10000 steps...");
}

void loop()
{
    // Print status every 100ms without blocking
    if (millis() - lastPrint > 100)
    {
        lastPrint = millis();
        Serial.print("Position: ");
        Serial.print(motor.getPosition());
        Serial.print("  Speed: ");
        Serial.print(motor.getSpeed(), 1);
        Serial.print(" steps/s  Running: ");
        Serial.println(controller.isRunning() ? "YES" : "NO");
    }

    // When the move completes, start the next one
    if (!controller.isRunning())
    {
        static int32_t target = 10000;
        delay(500);

        // Flip between two positions
        target = (target == 10000) ? -10000 : 10000;

        Serial.print("\nStarting move to ");
        Serial.println(target);

        controller.setTargetAbs(target);
        controller.moveAsync(motor);
    }

    // Your other tasks would go here — they run concurrently with the motor!
}
