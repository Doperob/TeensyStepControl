/**
 * IntervalStep - Example 09: Callbacks & stopAsync
 *
 * Demonstrates:
 *   1. setCallback() — called from ISR when a move finishes.
 *   2. stopAsync()   — non-blocking smooth deceleration stop.
 *   3. overrideSpeed() / overrideAcceleration() on RotateControl.
 *
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper       motor(2, 3);
StepControl   stepCtrl;
RotateControl rotCtrl;

volatile bool moveDone = false;
volatile int  moveCount = 0;

// ── Callbacks — these run inside an ISR, keep them short! ────────────────────

void onMoveComplete()
{
    moveDone = true;
    moveCount++;
    // Don't call Serial inside an ISR — set a flag instead
}

void onRotateStopped()
{
    Serial.println("  [callback] Rotation fully stopped.");
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Callbacks & stopAsync\n");

    motor.setMaxSpeed(10000)
         .setAcceleration(15000)
         .setDeceleration(15000);

    // ── 1. StepControl callback ───────────────────────────────────────────────
    Serial.println("== StepControl callback ==");
    stepCtrl.setCallback(onMoveComplete);

    for (int i = 0; i < 5; i++)
    {
        moveDone = false;
        stepCtrl.setTargetRel(3000);
        stepCtrl.moveAsync(motor);         // non-blocking

        // Do other work while motor moves...
        uint32_t t0 = millis();
        while (!moveDone)
        {
            // simulate other work
            delayMicroseconds(100);
        }
        Serial.printf("  Move %d done in %lu ms.  pos=%d\n",
                      moveCount, millis() - t0, motor.getPosition());
        delay(100);

        moveDone = false;
        stepCtrl.setTargetRel(-3000);
        stepCtrl.moveAsync(motor);
        while (!moveDone) delayMicroseconds(100);
        delay(100);
    }

    // ── 2. stopAsync on StepControl ───────────────────────────────────────────
    Serial.println("\n== StepControl stopAsync ==");
    motor.setPosition(0);
    stepCtrl.setTargetAbs(100000);   // very long move
    stepCtrl.moveAsync(motor);

    delay(400);   // let it reach full speed
    Serial.printf("  Speed at interrupt: %.0f steps/s\n", motor.getSpeed());

    stepCtrl.stopAsync();            // non-blocking stop — motor decelerates
    Serial.println("  stopAsync() called — doing other work...");

    uint32_t t0 = millis();
    while (stepCtrl.isRunning()) delayMicroseconds(500);
    Serial.printf("  Stopped after %.1f ms at position %d\n",
                  (float)(millis() - t0), motor.getPosition());

    // ── 3. RotateControl overrides & callback ─────────────────────────────────
    Serial.println("\n== RotateControl overrideSpeed / overrideAcceleration ==");
    rotCtrl.setCallback(onRotateStopped);

    motor.setMaxSpeed(8000).setAcceleration(10000).setDeceleration(10000);
    rotCtrl.rotateAsync(motor);

    delay(800);
    Serial.printf("  Running at %.0f steps/s\n", rotCtrl.getCurrentSpeed());

    Serial.println("  overrideSpeed(0.25f) — slow to 25%");
    rotCtrl.overrideSpeed(0.25f);
    delay(800);
    Serial.printf("  Now at %.0f steps/s\n", rotCtrl.getCurrentSpeed());

    Serial.println("  overrideAcceleration(3.0f) then overrideSpeed(1.0f) — fast ramp back");
    rotCtrl.overrideAcceleration(3.0f);
    rotCtrl.overrideSpeed(1.0f);
    delay(800);
    Serial.printf("  Now at %.0f steps/s\n", rotCtrl.getCurrentSpeed());

    Serial.println("  stopAsync() with callback...");
    rotCtrl.stopAsync();
    while (rotCtrl.isRunning()) delay(10);

    Serial.println("\nAll demos complete.");
}

void loop() {}
