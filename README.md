# IntervalStep

Library for controlling stepper motors on Teensy 4.x boards. Designed for smooth, non-blocking motion with support for multiple motors running simultaneously.

---

## How it works

Two IntervalTimers run in the background: one fires step pulses at the rate needed to achieve the current speed, the other periodically updates the acceleration ramp. This means all movement happens entirely in the background -- your loop() is never blocked unless you explicitly call the blocking form of a move command.

Multi-motor synchronization uses a Bresenham line algorithm: the fastest motor is the lead, and all others are stepped proportionally so all motors arrive at their targets at the same time.

---

## Main classes

**Stepper** -- represents one physical motor. Configured once with speed, acceleration, and pin numbers.

**StepControl** -- moves one or more motors to a target position, then stops. Supports both blocking and non-blocking operation.

**RotateControl** -- spins one or more motors continuously at a target speed. Speed and acceleration can be changed in real time while running.

---

## Key features

- Up to 10 motors per controller, up to 4 controller instances running concurrently
- Trapezoidal acceleration profile with separate accel and decel rates
- Pull-in and pull-out speeds: the motor can start or stop at a non-zero speed to skip through the resonance zone
- Blocking (move) and non-blocking (moveAsync) variants for position moves
- Real-time speed override and acceleration override on RotateControl
- Completion callback fired from ISR when a move finishes
- Emergency stop (immediate) and graceful stop (decelerates first)
- Synchronized multi-motor moves: all motors start and stop together

---

## Basic usage

```cpp
#include <IntervalStep.h>
using namespace IntervalStep;

Stepper motor(2, 3);         // step pin, dir pin
StepControl ctrl;

void setup() {
    motor.setMaxSpeed(10000).setAcceleration(50000);
    ctrl.moveAsync(motor);   // returns immediately
}
```

For continuous rotation:

```cpp
RotateControl spin;
motor.setMaxSpeed(8000).setAcceleration(15000);
spin.rotateAsync(motor);
spin.overrideSpeed(0.5f);    // slow to 50% on the fly
spin.stop();                 // decelerate and stop
```

---

## Limits

- Max speed: 300,000 steps/s
- Max acceleration: 500,000 steps/s^2
- Max 4 concurrent controller instances (StepControl + RotateControl combined)

---

## Run Tests

**Open your terminal** and navigate to the tests/ directory.

**Run the following command:**

```bash
make
```

**To clean up after run:**

```bash
make clean
```
