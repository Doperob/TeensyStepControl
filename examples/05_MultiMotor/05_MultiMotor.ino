/**
 * IntervalStep - Example 05: Multi-Motor
 * 
 * Demonstrates controlling two stepper motors independently and
 * in a coordinated fashion. Each motor has its own controller
 * instance and runs completely asynchronously.
 * 
 * Motor X runs back and forth while Motor Y makes shorter
 * incremental moves, demonstrating true independent async operation.
 * 
 * Wiring:
 *   Motor X: STEP -> Pin 2,  DIR -> Pin 3
 *   Motor Y: STEP -> Pin 4,  DIR -> Pin 5
 */

#include <IntervalStep.h>

using namespace IntervalStep;

// Two independent motors
Stepper motorX(2, 3);
Stepper motorY(4, 5);

// Each motor gets its own controller
StepControl controllerX;
StepControl controllerY;

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Multi-Motor Example");

    // Motor X: fast, long travel
    motorX
        .setMaxSpeed(15000)
        .setAcceleration(25000)
        .setDeceleration(25000);

    // Motor Y: slower, precise
    motorY
        .setMaxSpeed(5000)
        .setAcceleration(10000)
        .setDeceleration(10000);

    motorX.setPosition(0);
    motorY.setPosition(0);
}

void printPositions()
{
    Serial.print("X: ");
    Serial.print(motorX.getPosition());
    Serial.print("  Y: ");
    Serial.println(motorY.getPosition());
}

void loop()
{
    Serial.println("=== Sequence 1: Both motors start at same time ===");

    // Launch both moves simultaneously — true async!
    controllerX.setTargetAbs(20000);
    controllerX.moveAsync(motorX);

    controllerY.setTargetAbs(5000);
    controllerY.moveAsync(motorY);

    // Wait for both to finish
    while (controllerX.isRunning() || controllerY.isRunning())
    {
        printPositions();
        delay(100);
    }
    Serial.println("Both arrived.");
    delay(500);

    Serial.println("=== Sequence 2: Staggered starts ===");

    // Start X, then start Y after a delay
    controllerX.setTargetAbs(0);
    controllerX.moveAsync(motorX);
    Serial.println("X moving to 0...");

    delay(500);    // Y starts 500ms after X

    controllerY.setTargetAbs(0);
    controllerY.moveAsync(motorY);
    Serial.println("Y moving to 0...");

    while (controllerX.isRunning() || controllerY.isRunning())
    {
        printPositions();
        delay(100);
    }
    Serial.println("Both at home.\n");
    delay(1000);

    Serial.println("=== Sequence 3: X rotates while Y steps incrementally ===");

    // Start X on a long continuous-ish move
    controllerX.setTargetAbs(30000);
    controllerX.moveAsync(motorX);

    // Meanwhile, Y makes small steps
    for (int i = 0; i < 5; i++)
    {
        controllerY.setTargetRel(1000);
        controllerY.move(motorY);    // Blocking for Y only
        Serial.print("Y step done. X position: ");
        Serial.println(motorX.getPosition());
    }

    // Wait for X to finish
    while (controllerX.isRunning()) delay(50);

    Serial.println("Sequence 3 complete.\n");
    delay(1000);

    // Return home
    controllerX.setTargetAbs(0);
    controllerX.moveAsync(motorX);
    controllerY.setTargetAbs(0);
    controllerY.moveAsync(motorY);

    while (controllerX.isRunning() || controllerY.isRunning()) delay(50);
    Serial.println("All home. Restarting loop...\n");
    delay(1000);
}
