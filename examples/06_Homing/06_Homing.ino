/**
 * IntervalStep - Example 06: Homing Routine
 * 
 * Demonstrates a typical homing sequence for a machine axis:
 *   1. Rotate slowly toward the home switch
 *   2. Stop immediately when the switch triggers
 *   3. Back off a small distance
 *   4. Approach again slowly for a precise home
 *   5. Zero the position counter
 * 
 * After homing, the motor moves to a few test positions.
 * 
 * Wiring:
 *   STEP pin    -> Pin 2
 *   DIR  pin    -> Pin 3
 *   Home switch -> Pin 10  (switch between pin and GND; INPUT_PULLUP)
 * 
 * Adjust HOMING_SPEED, BACKOFF_STEPS, and switch polarity to match
 * your hardware.
 */

#include <IntervalStep.h>

using namespace IntervalStep;

const int HOME_SWITCH_PIN = 10;
const float HOMING_SPEED_FAST  = 3000;  // steps/s — coarse approach
const float HOMING_SPEED_SLOW  =  500;  // steps/s — fine approach
const int32_t BACKOFF_STEPS    = 1000;  // steps to back off after first trigger

Stepper motor(2, 3);
RotateControl rotCtrl;
StepControl   stepCtrl;

bool isAtHome()
{
    // Active LOW: switch pulls pin LOW when triggered
    return digitalRead(HOME_SWITCH_PIN) == LOW;
}

bool performHoming()
{
    Serial.println("[Homing] Starting homing sequence...");

    // Step 1: Fast approach
    if (isAtHome())
    {
        Serial.println("[Homing] Already at switch — backing off first...");
        stepCtrl.setTargetRel(BACKOFF_STEPS);    // Move away
        stepCtrl.move(motor);
    }

    Serial.println("[Homing] Fast approach...");
    motor.setMaxSpeed((int32_t)-HOMING_SPEED_FAST);    // Negative = toward home
    motor.setAcceleration(5000);
    motor.setDeceleration(5000);
    rotCtrl.rotateAsync(motor);

    // Wait for switch to trigger
    while (!isAtHome())
    {
        delay(1);
        // Optional: add a timeout here for safety
    }
    rotCtrl.emergencyStop();
    Serial.println("[Homing] Switch triggered — backing off...");

    // Step 2: Back off
    stepCtrl.setTargetRel(BACKOFF_STEPS);
    stepCtrl.move(motor);

    // Step 3: Slow approach
    Serial.println("[Homing] Slow approach...");
    motor.setMaxSpeed((int32_t)-HOMING_SPEED_SLOW);
    motor.setAcceleration(2000);
    motor.setDeceleration(2000);
    rotCtrl.rotateAsync(motor);

    while (!isAtHome())
    {
        delay(1);
    }
    rotCtrl.emergencyStop();

    // Step 4: Zero position
    motor.setPosition(0);
    Serial.println("[Homing] Homing complete! Position zeroed.\n");
    return true;
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Homing Example");

    pinMode(HOME_SWITCH_PIN, INPUT_PULLUP);

    motor
        .setMaxSpeed(10000)
        .setAcceleration(20000)
        .setDeceleration(20000);

    // Run homing on startup
    performHoming();

    delay(500);

    // Move to a few positions after homing
    Serial.println("Moving to 5000 steps...");
    stepCtrl.setTargetAbs(5000);
    stepCtrl.move(motor);
    Serial.print("Position: "); Serial.println(motor.getPosition());
    delay(500);

    Serial.println("Moving to 15000 steps...");
    stepCtrl.setTargetAbs(15000);
    stepCtrl.move(motor);
    Serial.print("Position: "); Serial.println(motor.getPosition());
    delay(500);

    Serial.println("Returning home...");
    stepCtrl.setTargetAbs(0);
    stepCtrl.move(motor);
    Serial.println("Done!");
}

void loop()
{
    // Press 'h' in Serial Monitor to re-home
    if (Serial.available() && Serial.read() == 'h')
    {
        performHoming();
    }
}
