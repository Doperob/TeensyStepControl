# TeensyStep4

**Professional Async Stepper Motor Control for Teensy 4.x**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Platform: Teensy 4.x](https://img.shields.io/badge/Platform-Teensy%204.x-orange.svg)](https://www.pjrc.com/teensy/)

TRUE ASYNC stepper control using hardware timers. **NO `run()` calls needed!** Your motor steps in the background while your code does other things.

## ✨ Features

- ✅ **TRUE ASYNC** - Motor runs in background via `IntervalTimer`
- ✅ **Forward & Backward** - Automatic direction handling
- ✅ **Smooth Direction Changes** - Auto decel → reverse → accel
- ✅ **Separate Accel/Decel** - Independent acceleration and deceleration rates
- ✅ **Speed Override** - Change speed on-the-fly (positive or negative)
- ✅ **Position Control** - Move to absolute or relative positions
- ✅ **Zero Configuration** - Works out of the box
- ✅ **Non-Blocking** - Or use blocking mode when convenient
- ✅ **High Speed** - Up to 300,000 steps/s

## 🚀 Quick Start

```cpp
#include <TeensyStep4.h>

Stepper motor(2, 3);          // STEP=pin2, DIR=pin3
RotateControl controller;

void setup() {
  motor.setMaxSpeed(10000);
  motor.setAcceleration(5000);
  
  controller.rotateAsync(motor);  // Start rotating!
  controller.setSpeed(5000);      // 5000 steps/s
}

void loop() {
  // Motor runs in background - NO run() needed!
  // Your code here...
}
```

That's it! Motor is now stepping at 5000 steps/s in the background! 🎉

## 📦 Installation

### Arduino IDE
1. Download `TeensyStep4_Working.zip`
2. Arduino IDE → Sketch → Include Library → Add .ZIP Library
3. Select the downloaded zip file
4. Restart Arduino IDE

### Manual
1. Extract `TeensyStep4.zip`
2. Copy `TeensyStep4` folder to your Arduino libraries folder:
   - **Windows**: `Documents\Arduino\libraries\`
   - **Mac**: `~/Documents/Arduino/libraries/`
   - **Linux**: `~/Arduino/libraries/`
3. Rename folder to `TeensyStep4`
4. Restart Arduino IDE

### PlatformIO
```ini
lib_deps = 
    https://github.com/Doperob/TeensyStep4.git
```

## 📖 Complete API Reference

### Stepper Class

Create and configure your stepper motor:

```cpp
Stepper motor(stepPin, dirPin);
```

#### Configuration Methods

```cpp
motor.setMaxSpeed(20000);           // Max speed in steps/s (1-300000)
motor.setAcceleration(10000);       // Acceleration in steps/s² 
motor.setDeceleration(15000);       // Deceleration (faster stop)
motor.setStepPinPolarity(HIGH);     // HIGH or LOW step pulse
motor.setInverseRotation(true);     // Reverse direction
```

#### Status Methods

```cpp
int32_t pos = motor.getPosition();  // Get current position
motor.setPosition(0);               // Reset position counter
float speed = motor.getSpeed();     // Get current speed
```

### RotateControl Class

Continuous rotation with speed control:

```cpp
RotateControl controller;
```

#### Control Methods

```cpp
controller.rotateAsync(motor);      // Start rotation (async!)
controller.setSpeed(5000);          // Set speed (positive or negative)
controller.overrideSpeed(-3000);    // Change speed on-the-fly
controller.stop();                  // Smooth stop (decelerate)
controller.emergencyStop();         // Immediate stop
```

#### Status Methods

```cpp
bool running = controller.isRunning();
float speed = controller.getCurrentSpeed();
```

### StepControl Class

Position-based movement:

```cpp
StepControl controller;
```

#### Movement Methods

```cpp
// Set target
controller.setTargetAbs(2000);      // Move to position 2000
controller.setTargetRel(500);       // Move 500 steps from current

// Non-blocking (async)
controller.moveAsync(motor);
while (controller.isRunning()) {
  // Do other stuff
}

// Blocking (waits until complete)
controller.move(motor);
```

#### Control Methods

```cpp
controller.stop();                  // Stop movement
controller.emergencyStop();         // Immediate stop
```

#### Status Methods

```cpp
bool running = controller.isRunning();
int32_t speed = controller.getCurrentSpeed();
int32_t target = controller.getTargetPosition();
```

## 💡 Usage Examples

### Example 1: Basic Rotation

```cpp
#include <TeensyStep4.h>

Stepper motor(2, 3);
RotateControl controller;

void setup() {
  motor.setMaxSpeed(10000);
  controller.rotateAsync(motor);
  controller.setSpeed(5000);  // Forward 5000 steps/s
}

void loop() {
  // Motor runs in background!
}
```

### Example 2: Direction Changes

```cpp
void loop() {
  controller.setSpeed(8000);   // Forward
  delay(3000);
  
  controller.setSpeed(-5000);  // Reverse (auto decel+accel)
  delay(3000);
  
  controller.setSpeed(0);      // Stop
  delay(2000);
}
```

### Example 3: Speed Control

```cpp
void loop() {
  // Ramp up
  for (int speed = 1000; speed <= 10000; speed += 1000) {
    controller.setSpeed(speed);
    delay(1000);
  }
  
  // Ramp down
  for (int speed = 10000; speed >= 0; speed -= 1000) {
    controller.setSpeed(speed);
    delay(1000);
  }
}
```

### Example 4: Position Control

```cpp
#include <TeensyStep4.h>

Stepper motor(2, 3);
StepControl controller;

void setup() {
  motor.setMaxSpeed(8000);
  motor.setAcceleration(4000);
}

void loop() {
  // Move to position 2000
  controller.setTargetAbs(2000);
  controller.move(motor);  // Blocking
  delay(1000);
  
  // Move back to 0
  controller.setTargetAbs(0);
  controller.move(motor);
  delay(1000);
}
```

### Example 5: Non-Blocking Position Move

```cpp
void loop() {
  controller.setTargetAbs(5000);
  controller.moveAsync(motor);
  
  // Do other stuff while moving
  while (controller.isRunning()) {
    Serial.print("Position: ");
    Serial.println(motor.getPosition());
    delay(100);
  }
  
  Serial.println("Target reached!");
}
```

### Example 6: RC Car Control

```cpp
#include <TeensyStep4.h>
#include <Servo.h>

Stepper motor(2, 3);
RotateControl controller;
Servo steering;

void setup() {
  Serial.begin(115200);
  
  motor.setMaxSpeed(20000);
  motor.setAcceleration(10000);
  motor.setDeceleration(15000);
  
  steering.attach(7);
  steering.write(90);
  
  controller.rotateAsync(motor);
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    
    switch (cmd) {
      case 'w': controller.setSpeed(10000); break;   // Forward
      case 's': controller.setSpeed(-8000); break;   // Reverse
      case 'a': steering.write(60); break;           // Left
      case 'd': steering.write(120); break;          // Right
      case ' ': controller.setSpeed(0); break;       // Stop
    }
  }
}
```

### Example 7: With TMC2209 Driver

```cpp
#include <TeensyStep4.h>
#include <TMCStepper.h>

#define EN_PIN 4
#define SERIAL_PORT Serial7

TMC2209Stepper driver(&SERIAL_PORT, 0.11f, 0b00);
Stepper motor(2, 3);
RotateControl controller;

void setup() {
  // Init driver
  SERIAL_PORT.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);  // Enable
  
  driver.begin();
  driver.rms_current(1000);   // 1000mA
  driver.microsteps(16);
  driver.pwm_autoscale(true);
  driver.en_spreadCycle(false);
  
  // Start motor
  motor.setMaxSpeed(20000);
  controller.rotateAsync(motor);
  controller.setSpeed(10000);
}

void loop() {
  // Motor runs smoothly and quietly!
}
```

## 🎯 How It Works

TeensyStep4 uses Teensy 4's `IntervalTimer` class for true hardware-based timing:

1. **Step Timer**: Generates step pulses at precise intervals
2. **Acceleration Timer**: Updates speed 200 times per second
3. **Direction Logic**: Automatically handles decel → reverse → accel

```
Forward 5000 → Reverse 3000
     ↓              ↓
  Decel to 0   Change DIR   Accel to 3000
     ||||          |           ||||
     ||||          ↓           ||||
     ████          █           ████
```

Everything happens in hardware interrupts - your `loop()` runs normally!

## 🔧 Advanced Features

### Separate Acceleration and Deceleration

```cpp
motor.setAcceleration(5000);    // Gradual acceleration
motor.setDeceleration(20000);   // Fast braking
```

### Position Tracking

```cpp
Serial.println(motor.getPosition());  // Steps from start
motor.setPosition(0);                 // Reset counter
```

### Speed Monitoring

```cpp
float currentSpeed = controller.getCurrentSpeed();
Serial.print("Speed: ");
Serial.println(currentSpeed);
```

### Emergency Stop

```cpp
controller.emergencyStop();  // Immediate stop (no decel)
motor.setPosition(0);        // Reset position if needed
```

## ⚙️ Technical Details

### Hardware Requirements
- **Teensy 4.0** or **Teensy 4.1**
- Stepper motor driver (A4988, DRV8825, TMC2209, etc.)
- Step/Dir compatible driver

### Performance
- **Max Speed**: ~300,000 steps/s (limited by `digitalWriteFast` speed)
- **Acceleration Update Rate**: 200 Hz (every 5ms)
- **Step Precision**: Hardware timer accuracy (±1 µs)
- **CPU Overhead**: ~1-2% at 10,000 steps/s

### Timers Used
- 1x `IntervalTimer` for step pulses
- 1x `IntervalTimer` for acceleration
- Automatically allocated by Teensy core

### Memory Usage
- Stepper object: ~32 bytes
- RotateControl: ~48 bytes
- StepControl: ~48 bytes

## 🆚 Comparison with Other Libraries

| Feature | TeensyStep4 | AccelStepper | TeensyStep (original) |
|---------|-------------|--------------|----------------------|
| TRUE Async | ✅ Yes | ❌ No | ✅ Yes |
| Need run() | ❌ No | ✅ Yes | ❌ No |
| Direction Changes | ✅ Smooth | ⚠️ Jarring | ❌ Limited |
| Negative Speed | ✅ Auto reverse | ❌ No | ❌ No |
| Separate Accel/Decel | ✅ Yes | ❌ No | ❌ No |
| Position Control | ✅ Yes | ✅ Yes | ✅ Yes |
| Teensy 4 Optimized | ✅ Yes | ❌ No | ❌ No |
| Hardware Timers | ✅ Yes | ❌ No | ✅ Yes |

## 🐛 Troubleshooting

### Motor doesn't move
- Check `controller.isRunning()` returns `true`
- Verify driver is enabled (EN pin LOW for most drivers)
- Check step/dir pin connections
- Test with simple example first

### Motor stutters or skips
- Reduce max speed: `motor.setMaxSpeed(5000)`
- Increase acceleration time: `motor.setAcceleration(3000)`
- Check motor current settings
- Verify power supply is adequate

### Direction doesn't change
- Make sure you're using latest version
- Use `setSpeed()` with negative values, not `setMaxSpeed()`
- Check `motor.setInverseRotation()` if direction is backwards

### Compilation errors
- Make sure Teensy 4.0 or 4.1 is selected in Tools → Board
- Update Teensyduino to latest version
- Check all files are in library folder

### Motor runs but position counter doesn't update
- Position only updates when motor is stepping
- Check with `Serial.println(motor.getPosition())`

## 📝 Examples Included

The library includes several examples:

1. **Basic_Rotation** - Simple continuous rotation
2. **Direction_Change** - Forward/backward switching
3. **Speed_Control** - Dynamic speed changes
4. **Position_Move** - Position-based movement
5. **RC_Car** - Complete RC car controller
6. **TMC2209_Example** - Silent stepper with TMC driver

Find them in Arduino IDE: File → Examples → TeensyStep4

## 🤝 Contributing

Contributions are welcome! Please:

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Test thoroughly on real hardware
5. Submit a pull request

## 📄 License

MIT License - see [LICENSE](LICENSE) file

## 🙏 Credits

- Inspired by the original TeensyStep library
- Built for the Teensy 4.x platform by PJRC
- Developed with love for the maker community

## 📞 Support

- **Issues**: [GitHub Issues](https://github.com/Doperob/TeensyStep4/issues)
- **Discussions**: [GitHub Discussions](https://github.com/Doperob/TeensyStep4/discussions)
- **Forum**: [PJRC Forum](https://forum.pjrc.com/)

---

**Made with ❤️ for Teensy 4.x**

*Remember: Your motor runs in the background - NO `run()` calls needed!* 🚀
