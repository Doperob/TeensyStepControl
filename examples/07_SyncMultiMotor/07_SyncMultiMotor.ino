/**
 * IntervalStep - Example 07: Synchronized Multi-Motor
 *
 * Demonstrates the Bresenham-synchronized multi-motor move:
 * all motors start and ARRIVE at the same time regardless of
 * how far each one travels.  This is essential for CNC/robot
 * applications where straight-line motion is required.
 *
 * Wiring:
 *   Motor X: STEP -> Pin 2,  DIR -> Pin 3
 *   Motor Y: STEP -> Pin 4,  DIR -> Pin 5
 *   Motor Z: STEP -> Pin 6,  DIR -> Pin 7
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper motorX(2, 3);
Stepper motorY(4, 5);
Stepper motorZ(6, 7);

StepControl ctrl;

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Synchronized Multi-Motor");

    motorX.setMaxSpeed(20000).setAcceleration(40000).setDeceleration(40000);
    motorY.setMaxSpeed(20000).setAcceleration(40000).setDeceleration(40000);
    motorZ.setMaxSpeed(20000).setAcceleration(40000).setDeceleration(40000);
}

void printPos()
{
    Serial.printf("X:%6d  Y:%6d  Z:%6d\n",
                  motorX.getPosition(),
                  motorY.getPosition(),
                  motorZ.getPosition());
}

void syncMove(int32_t dx, int32_t dy, int32_t dz, float speedOverride = 1.0f)
{
    // Set targets on each stepper individually
    motorX.setTargetRel(dx);
    motorY.setTargetRel(dy);
    motorZ.setTargetRel(dz);

    // Move all three synchronized — they finish at the same time
    ctrl.move(speedOverride, motorX, motorY, motorZ);
    printPos();
}

void loop()
{
    Serial.println("\n── Diagonal line (X 10000, Y 5000, Z 2500) ──");
    syncMove(10000, 5000, 2500);
    delay(500);

    Serial.println("── Return home at 70% speed ──");
    syncMove(-10000, -5000, -2500, 0.7f);
    delay(500);

    Serial.println("── Pure X move (Y and Z stay still) ──");
    motorX.setTargetRel(8000);
    motorY.setTargetRel(0);
    motorZ.setTargetRel(0);
    ctrl.moveAsync(motorX, motorY, motorZ);
    while (ctrl.isRunning())
    {
        printPos();
        delay(100);
    }

    Serial.println("── Back home ──");
    motorX.setTargetAbs(0);
    motorY.setTargetAbs(0);
    motorZ.setTargetAbs(0);
    ctrl.move(motorX, motorY, motorZ);

    Serial.println("── Array-of-pointers interface ──");
    Stepper* motors[] = { &motorX, &motorY, &motorZ };
    motorX.setTargetRel(5000);
    motorY.setTargetRel(5000);
    motorZ.setTargetRel(5000);
    ctrl.move(motors);   // all three at once

    motorX.setTargetAbs(0);
    motorY.setTargetAbs(0);
    motorZ.setTargetAbs(0);
    ctrl.move(motors);

    delay(2000);
}
