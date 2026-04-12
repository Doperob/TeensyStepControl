/**
 * IntervalStep - Example 08: Pull-In / Pull-Out Speed
 *
 * Pull-in speed is the minimum speed at which a stepper can start (or stop)
 * without losing steps, even without acceleration.  It depends on the motor's
 * holding torque, load inertia, and driver settings — typically 100–500 steps/s.
 *
 * Benefits:
 *   • Faster short moves (skip the ramp from zero)
 *   • Crisper stops (no long tail of nearly-stopped steps)
 *
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper motor(2, 3);
StepControl ctrl;

void timeMove(const char* label, int32_t steps)
{
    uint32_t t0 = micros();
    ctrl.setTargetRel(steps);
    ctrl.move(motor);
    uint32_t elapsed = micros() - t0;

    Serial.printf("%-30s  %6d steps  %7.1f ms\n",
                  label, steps, elapsed / 1000.0f);
    delay(200);

    ctrl.setTargetRel(-steps);
    ctrl.move(motor);
    delay(200);
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Pull-In Speed Demo\n");
    Serial.println("Label                           Steps     Time");
    Serial.println("──────────────────────────────────────────────");

    motor.setMaxSpeed(15000)
         .setAcceleration(30000)
         .setDeceleration(30000);

    // ── Without pull-in (from zero) ──────────────────────────────────────────
    motor.setPullInSpeed(0);
    timeMove("No pull-in, short (100 steps)",   100);
    timeMove("No pull-in, medium (500 steps)",  500);
    timeMove("No pull-in, long (5000 steps)", 5000);

    Serial.println();

    // ── With pull-in at 300 steps/s ──────────────────────────────────────────
    motor.setPullInSpeed(300);
    timeMove("Pull-in 300, short (100 steps)",   100);
    timeMove("Pull-in 300, medium (500 steps)",  500);
    timeMove("Pull-in 300, long (5000 steps)", 5000);

    Serial.println();

    // ── Separate pull-in and pull-out ─────────────────────────────────────────
    // Fast start, slower stop for precise positioning
    motor.setPullInOutSpeed(400, 100);
    timeMove("PullIn 400 / PullOut 100, 500 steps", 500);

    Serial.println("\nDemo complete.");
}

void loop() {}
