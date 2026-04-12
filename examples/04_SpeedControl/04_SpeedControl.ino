/**
 * IntervalStep - Example 04: Speed Control
 * 
 * Demonstrates real-time speed adjustments using RotateControl::setSpeed().
 * Speed can be changed on the fly while the motor is running — the controller
 * smoothly accelerates or decelerates to the new target speed.
 * 
 * Use the Serial Monitor (115200 baud) to send commands:
 *   +         Increase speed by 1000 steps/s
 *   -         Decrease speed by 1000 steps/s
 *   s         Stop (smooth deceleration)
 *   e         Emergency stop
 *   r         Reverse direction
 *   0-9       Set speed to N * 3000 steps/s
 * 
 * Wiring:
 *   STEP pin -> Pin 2
 *   DIR  pin -> Pin 3
 */

#include <IntervalStep.h>

using namespace IntervalStep;

Stepper motor(2, 3);
RotateControl controller;

float targetSpeed = 6000;
const float SPEED_STEP = 1000;
const float MAX_SPEED  = 30000;

void printStatus()
{
    Serial.print("Target: ");
    Serial.print(targetSpeed, 0);
    Serial.print("  Current: ");
    Serial.print(controller.getCurrentSpeed(), 0);
    Serial.println(" steps/s");
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("IntervalStep - Speed Control Example");
    Serial.println("Commands: +/- adjust speed | s = stop | e = e-stop | r = reverse | 0-9 = preset");

    motor
        .setMaxSpeed((int32_t)targetSpeed)
        .setAcceleration(10000)
        .setDeceleration(10000);

    controller.rotateAsync(motor);
    printStatus();
}

void loop()
{
    if (Serial.available())
    {
        char cmd = Serial.read();

        switch (cmd)
        {
        case '+':
            targetSpeed = min(targetSpeed + SPEED_STEP, MAX_SPEED);
            controller.setSpeed(targetSpeed);
            printStatus();
            break;

        case '-':
            targetSpeed = max(targetSpeed - SPEED_STEP, -MAX_SPEED);
            controller.setSpeed(targetSpeed);
            printStatus();
            break;

        case 'r':
            targetSpeed = -targetSpeed;
            controller.setSpeed(targetSpeed);
            Serial.print("Reversed! ");
            printStatus();
            break;

        case 's':
            Serial.println("Smooth stop...");
            controller.stop();
            targetSpeed = 0;
            break;

        case 'e':
            Serial.println("Emergency stop!");
            controller.emergencyStop();
            targetSpeed = 0;
            break;

        case '0' ... '9':
        {
            int level = cmd - '0';
            targetSpeed = level * 3000.0f;
            if (targetSpeed == 0)
            {
                controller.stop();
            }
            else
            {
                if (!controller.isRunning())
                {
                    motor.setMaxSpeed((int32_t)targetSpeed);
                    controller.rotateAsync(motor);
                }
                else
                {
                    controller.setSpeed(targetSpeed);
                }
            }
            printStatus();
            break;
        }

        default:
            break;
        }
    }

    // Print live speed every 500ms
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 500 && controller.isRunning())
    {
        lastPrint = millis();
        Serial.print("Speed: ");
        Serial.print(controller.getCurrentSpeed(), 0);
        Serial.println(" steps/s");
    }
}
