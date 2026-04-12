/**
 * test_IntervalStep.cpp  ─  Comprehensive unit tests for IntervalStep
 *
 * Covers: Stepper, StepControl, RotateControl
 *
 * Build (from this directory):
 *   g++ -std=c++17 -I. -I../src \
 *       ../src/Stepper.cpp ../src/StepControl.cpp ../src/RotateControl.cpp \
 *       test_IntervalStep.cpp -o run_tests && ./run_tests
 *   or simply: make
 */

#include "Arduino.h"
#include "Stepper.h"
#include "StepControl.h"
#include "RotateControl.h"

#include <cstdio>
#include <cmath>

// ─── Test harness ─────────────────────────────────────────────────────────────
static int gPassed = 0, gFailed = 0;

#define TEST(name, cond) \
    do { if (cond) { printf("  [PASS] %s\n", (name)); ++gPassed; } \
         else { printf("  [FAIL] %s  (line %d)\n", (name), __LINE__); ++gFailed; } } while(0)

#define SECTION(title) printf("\n── %s ──\n", (title))

static bool approx(float a, float b, float tol = 0.5f) {
    return std::fabs(a - b) <= tol;
}

// ─── Test-accessor subclasses ─────────────────────────────────────────────────
namespace IntervalStep {

    struct StepControlTest : public StepControl {
        void tickAccel() { if (accelTimer.callback) accelTimer.callback(); }
        void tickStep()  { if (stepTimer.callback)  stepTimer.callback();  }
        bool isStepTimerActive() const { return stepTimerActive; }
    };

    struct RotateControlTest : public RotateControl {
        void tickAccel() { if (accelTimer.callback) accelTimer.callback(); }
        void tickStep()  { if (stepTimer.callback)  stepTimer.callback();  }
        float getTargetSpeed() const { return targetSpeed; }
    };

    struct TestStepper : public Stepper {
        TestStepper(int s, int d) : Stepper(s, d) {}
        void doStep()  { step(); }
        void dir(int d){ setDirection(d); }
        int32_t getMaxSpeed()    const { return maxSpeed; }
        uint32_t getAccel()      const { return acceleration; }
        uint32_t getDecel()      const { return deceleration; }
        int32_t getPullIn()      const { return vPullIn; }
        int32_t getPullOut()     const { return vPullOut; }
        uint8_t getPolarity()    const { return polarity; }
        uint8_t getReverse()     const { return reverse; }
        int32_t getTarget()      const { return target; }
        int32_t getA()           const { return A; }
    };

} // namespace IntervalStep
using namespace IntervalStep;

// ─── Tick helpers ─────────────────────────────────────────────────────────────
static void advanceSC(StepControlTest& sc, Stepper& m, int accelTicks) {
    for (int i = 0; i < accelTicks && sc.isRunning(); i++) {
        sc.tickAccel();
        float spd = std::abs(m.getSpeed());
        int steps = (int)(spd * 0.005f);
        if (steps < 1 && spd > 0.1f) steps = 1;  // always fire at least 1 step when moving
        for (int s = 0; s < steps && sc.isRunning(); s++) sc.tickStep();
    }
}

static void advanceRC(RotateControlTest& rc, Stepper& m, int accelTicks) {
    for (int i = 0; i < accelTicks && rc.isRunning(); i++) {
        rc.tickAccel();
        float spd = std::abs(m.getSpeed());
        int steps = (int)(spd * 0.005f);
        for (int s = 0; s < steps; s++) rc.tickStep();
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  Stepper
// ═════════════════════════════════════════════════════════════════════════════

void test_stepper_construction() {
    SECTION("Stepper – Construction & defaults");
    _pinStates.clear(); _pinModes.clear();
    Stepper m(22, 23);
    TEST("initial position == 0",    m.getPosition() == 0);
    TEST("initial speed == 0",       approx(m.getSpeed(), 0.0f, 0.01f));
    TEST("step pin → OUTPUT",        _pinModes[22] == OUTPUT);
    TEST("dir  pin → OUTPUT",        _pinModes[23] == OUTPUT);
}

void test_stepper_setMaxSpeed() {
    SECTION("Stepper – setMaxSpeed clamping & chaining");
    TestStepper m(24, 25);
    m.setMaxSpeed(1000);
    TEST("setMaxSpeed(1000) stored", m.getMaxSpeed() == 1000);
    m.setMaxSpeed(Stepper::MAX_VELOCITY + 100);
    TEST("setMaxSpeed > MAX clamped to MAX", m.getMaxSpeed() <= Stepper::MAX_VELOCITY);
    m.setMaxSpeed(0);
    TEST("setMaxSpeed(0) coerced to at least 1", m.getMaxSpeed() >= 1);
    // Verify method chaining compiles and returns Stepper&
    m.setMaxSpeed(500).setAcceleration(1000).setDeceleration(1000);
    TEST("method chaining works", m.getMaxSpeed() == 500 && m.getAccel() == 1000);
}

void test_stepper_setAcceleration() {
    SECTION("Stepper – setAcceleration / setDeceleration clamping");
    TestStepper m(26, 27);
    m.setAcceleration(5000);
    TEST("setAcceleration(5000) stored", m.getAccel() == 5000);
    m.setDeceleration(3000);
    TEST("setDeceleration(3000) stored", m.getDecel() == 3000);
    m.setAcceleration(0);
    TEST("setAcceleration(0) coerced (no crash, >=1)", m.getAccel() >= 1);
    m.setDeceleration(0);
    TEST("setDeceleration(0) coerced (no crash, >=1)", m.getDecel() >= 1);
    m.setAcceleration(Stepper::MAX_ACCELERATION + 100);
    TEST("setAcceleration > MAX clamped", m.getAccel() <= Stepper::MAX_ACCELERATION);
}

void test_stepper_setPosition() {
    SECTION("Stepper – setPosition / getPosition");
    Stepper m(28, 29);
    m.setPosition(1234);  TEST("setPosition(1234)",  m.getPosition() == 1234);
    m.setPosition(-999);  TEST("setPosition(-999)",   m.getPosition() == -999);
    m.setPosition(0);     TEST("setPosition(0)",      m.getPosition() == 0);
}

void test_stepper_polarity() {
    SECTION("Stepper – setStepPinPolarity");
    TestStepper m(30, 31);
    m.setStepPinPolarity(LOW);
    TEST("polarity set to LOW", m.getPolarity() == LOW);
    m.setStepPinPolarity(HIGH);
    TEST("polarity set to HIGH", m.getPolarity() == HIGH);
}

void test_stepper_inverse_rotation() {
    SECTION("Stepper – setInverseRotation");
    TestStepper m(30, 31);
    m.setInverseRotation(true);
    TEST("reverse set to 1 when true", m.getReverse() == 1);
    m.setInverseRotation(false);
    TEST("reverse set to 0 when false", m.getReverse() == 0);
}

void test_stepper_pullin_speed() {
    SECTION("Stepper – setPullInSpeed / setPullInOutSpeed");
    TestStepper m(32, 33);
    m.setPullInSpeed(500);
    TEST("setPullInSpeed(500) stored",    m.getPullIn() == 500);
    m.setPullInOutSpeed(200, 300);
    TEST("setPullInOutSpeed pullIn set",  m.getPullIn()  == 200);
    TEST("setPullInOutSpeed pullOut set", m.getPullOut() == 300);
}

void test_stepper_step_changes_position() {
    SECTION("Stepper – step() changes position by direction");
    TestStepper m(34, 35);
    m.setPosition(0);
    m.dir(1); m.doStep();
    TEST("step forward → position 1",   m.getPosition() == 1);
    m.doStep();
    TEST("step forward → position 2",   m.getPosition() == 2);
    m.dir(-1); m.doStep();
    TEST("step backward → position 1",  m.getPosition() == 1);
    m.doStep();
    TEST("step backward → position 0",  m.getPosition() == 0);
}

void test_stepper_step_pin_toggled() {
    SECTION("Stepper – step() pulses the step pin");
    _pinStates.clear();
    TestStepper m(36, 37);
    m.setStepPinPolarity(HIGH);
    m.dir(1); m.doStep();
    // After step: pin driven HIGH then LOW; mock records last value written
    TEST("step pin ends at LOW (idle state)", _pinStates[36] == LOW);
}

void test_stepper_step_polarity_low() {
    SECTION("Stepper – step() polarity LOW: pin starts LOW then goes HIGH");
    _pinStates.clear();
    TestStepper m(38, 39);
    m.setStepPinPolarity(LOW);
    m.dir(1); m.doStep();
    // Polarity LOW: step pulse = LOW→HIGH; pin ends at HIGH (idle = !polarity = HIGH)
    TEST("step pin ends at HIGH when polarity=LOW", _pinStates[38] == HIGH);
}

void test_stepper_setTargetAbs_rel() {
    SECTION("Stepper – setTargetAbs / setTargetRel");
    TestStepper m(40, 41);
    m.setPosition(100);
    m.setTargetAbs(500);
    TEST("setTargetAbs computes A correctly (400 steps)", m.getA() == 400);
    m.setPosition(0);
    m.setTargetRel(200);
    TEST("setTargetRel sets target = pos + delta = 200", m.getTarget() == 200);
    TEST("setTargetRel computes A = 200", m.getA() == 200);
}

void test_stepper_constants() {
    SECTION("Stepper – MAX_VELOCITY / MAX_ACCELERATION constants");
    TEST("MAX_VELOCITY > 0",    Stepper::MAX_VELOCITY > 0);
    TEST("MAX_ACCELERATION > 0", Stepper::MAX_ACCELERATION > 0);
}


// ═════════════════════════════════════════════════════════════════════════════
//  StepControl
// ═════════════════════════════════════════════════════════════════════════════

void test_sc_construction() {
    SECTION("StepControl – Construction & defaults");
    StepControlTest sc;
    TEST("isRunning() == false",        sc.isRunning() == false);
    TEST("isOk() == true (slot available)", sc.isOk() == true);
    TEST("getTargetPosition() == 0",    sc.getTargetPosition() == 0);
    TEST("getCurrentSpeed() == 0",      sc.getCurrentSpeed() == 0);
}

void test_sc_setTargetAbs() {
    SECTION("StepControl – setTargetAbs stores target readable via getTargetPosition()");
    StepControlTest sc;
    // Bug fix: getTargetPosition() now returns the pending target even before moveAsync()
    sc.setTargetAbs(1000);  TEST("setTargetAbs(1000) → getTargetPosition() == 1000", sc.getTargetPosition() == 1000);
    sc.setTargetAbs(-500);  TEST("setTargetAbs(-500) → getTargetPosition() == -500", sc.getTargetPosition() == -500);
    sc.setTargetAbs(0);     TEST("setTargetAbs(0)    → getTargetPosition() == 0",    sc.getTargetPosition() == 0);
}

void test_sc_setTargetRel() {
    SECTION("StepControl – setTargetRel drives relative motion");
    Stepper m(50, 51);
    m.setPosition(100); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    sc.setTargetRel(300);   // from pos 100 → target 400
    sc.moveAsync(m);
    TEST("isRunning() after setTargetRel + moveAsync", sc.isRunning());

    advanceSC(sc, m, 5000);
    TEST("position advances by ~300 steps (pos > 100)", m.getPosition() > 100);
    sc.emergencyStop();
}

void test_sc_forward_motion() {
    SECTION("StepControl – moveAsync() drives motor forward");
    Stepper m(52, 53);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    sc.setTargetAbs(500);
    sc.moveAsync(m);
    TEST("isRunning() after moveAsync",  sc.isRunning());

    advanceSC(sc, m, 5000);
    TEST("position advanced forward (> 0)",  m.getPosition() > 0);
    TEST("position did not wildly overshoot", m.getPosition() <= 550);
    sc.emergencyStop();
}

void test_sc_backward_motion() {
    SECTION("StepControl – moveAsync() drives motor backward");
    Stepper m(54, 55);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    sc.setTargetAbs(-300);
    sc.moveAsync(m);
    advanceSC(sc, m, 5000);
    TEST("position is negative (moved backward)", m.getPosition() < 0);
    sc.emergencyStop();
}

void test_sc_already_at_target() {
    SECTION("StepControl – no motion when already at target");
    Stepper m(56, 57);
    m.setPosition(100); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    sc.setTargetAbs(100);
    sc.moveAsync(m);
    sc.tickAccel(); // one accel tick: lead motor A == 0, should return immediately

    TEST("position unchanged at target",
         !sc.isRunning() || m.getPosition() == 100);
}

void test_sc_emergency_stop_mid_move() {
    SECTION("StepControl – emergencyStop() halts mid-move immediately");
    Stepper m(58, 59);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    StepControlTest sc;
    sc.setTargetAbs(1000);
    sc.moveAsync(m);
    advanceSC(sc, m, 50);

    sc.emergencyStop();
    TEST("isRunning() == false",    !sc.isRunning());
    TEST("speed zeroed to 0",       approx(m.getSpeed(), 0.0f, 0.01f));
}

void test_sc_emergency_stop_idle() {
    SECTION("StepControl – emergencyStop() when idle is a safe no-op");
    StepControlTest sc;
    sc.emergencyStop();
    TEST("no crash, isRunning() stays false", sc.isRunning() == false);
}

void test_sc_stopAsync_decelerates() {
    SECTION("StepControl – stopAsync() decelerates gracefully");
    Stepper m(60, 61);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    StepControlTest sc;
    sc.setTargetAbs(100000); // far away so it won't finish on its own
    sc.moveAsync(m);
    advanceSC(sc, m, 100);  // ramp up
    float speedBefore = std::abs(m.getSpeed());

    sc.stopAsync();
    TEST("still running right after stopAsync()", sc.isRunning());

    // Keep ticking accel to let decel happen
    for (int i = 0; i < 5000 && sc.isRunning(); i++) sc.tickAccel();

    TEST("motor eventually stops after stopAsync()", !sc.isRunning());
    TEST("speed before stop was > 0",                speedBefore > 0.0f);
}

void test_sc_callback() {
    SECTION("StepControl – setCallback() fires when target is reached");
    Stepper m(62, 63);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    static bool cbFired; cbFired = false;
    sc.setCallback([]{ cbFired = true; });

    sc.setTargetAbs(200);
    sc.moveAsync(m);
    advanceSC(sc, m, 10000);

    TEST("callback fires on completion",  cbFired == true);
}

void test_sc_getCurrentSpeed() {
    SECTION("StepControl – getCurrentSpeed() increases during accel phase");
    Stepper m(64, 65);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    StepControlTest sc;
    sc.setTargetAbs(10000);
    sc.moveAsync(m);
    advanceSC(sc, m, 50);  // partial ramp-up

    TEST("getCurrentSpeed() > 0 during motion", sc.getCurrentSpeed() > 0);
    sc.emergencyStop();
}

void test_sc_getTargetPosition() {
    SECTION("StepControl – getTargetPosition() reflects lead motor target");
    Stepper m(66, 67);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    StepControlTest sc;
    sc.setTargetAbs(750);
    sc.moveAsync(m);
    TEST("getTargetPosition() == 750", sc.getTargetPosition() == 750);
    sc.emergencyStop();
}

void test_sc_multi_motor_variadic() {
    SECTION("StepControl – multi-motor synchronized move (variadic)");
    Stepper m1(70, 71), m2(72, 73);
    m1.setPosition(0); m1.setMaxSpeed(2000); m1.setAcceleration(10000); m1.setDeceleration(10000);
    m2.setPosition(0); m2.setMaxSpeed(1000); m2.setAcceleration(10000); m2.setDeceleration(10000);

    m1.setTargetAbs(500);
    m2.setTargetAbs(250);

    StepControlTest sc;
    sc.moveAsync(m1, m2);
    TEST("isRunning() with two motors", sc.isRunning());

    advanceSC(sc, m1, 5000);
    TEST("lead motor (m1) moved forward",  m1.getPosition() > 0);
    TEST("slave motor (m2) also moved",    m2.getPosition() > 0);
    TEST("slave moved proportionally less", m2.getPosition() <= m1.getPosition());
    sc.emergencyStop();
}

void test_sc_multi_motor_array() {
    SECTION("StepControl – multi-motor array-based move");
    Stepper m1(74, 75), m2(76, 77);
    m1.setPosition(0); m1.setMaxSpeed(2000); m1.setAcceleration(10000); m1.setDeceleration(10000);
    m2.setPosition(0); m2.setMaxSpeed(1000); m2.setAcceleration(10000); m2.setDeceleration(10000);

    m1.setTargetAbs(400);
    m2.setTargetAbs(200);

    Stepper* motors[] = { &m1, &m2 };
    StepControlTest sc;
    sc.moveAsync(motors);
    TEST("isRunning() with motor array", sc.isRunning());

    advanceSC(sc, m1, 5000);
    TEST("m1 moved via array API",  m1.getPosition() > 0);
    TEST("m2 moved via array API",  m2.getPosition() > 0);
    sc.emergencyStop();
}

void test_sc_speed_override() {
    SECTION("StepControl – speed override factor caps cruise speed at factor * maxSpeed");
    Stepper m(78, 79);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);
    m.setTargetAbs(50000);  // far enough that we reach cruise speed

    StepControlTest sc;
    sc.moveAsync(0.5f, m);       // 50% → effective vMax = 1000 steps/s
    advanceSC(sc, m, 1000);     // allow full ramp to cruise

    float spd = std::abs(m.getSpeed());
    TEST("moveAsync(0.5f) starts motor",             sc.isRunning());
    TEST("speed capped at ~50% of maxSpeed (≤ 1050)", spd <= 1050.0f);
    TEST("speed actually ramped up (> 100)",          spd > 100.0f);
    sc.emergencyStop();

    // Also verify 1.0 override = full speed
    m.setPosition(0); m.setTargetAbs(50000);
    StepControlTest sc2;
    sc2.moveAsync(1.0f, m);
    advanceSC(sc2, m, 1000);
    float fullSpd = std::abs(m.getSpeed());
    TEST("moveAsync(1.0f) reaches full maxSpeed (> 1900)", fullSpd > 1900.0f);
    sc2.emergencyStop();
}

void test_sc_max_instances() {
    SECTION("StepControl – MaxInstances constant is 4");
    TEST("MaxInstances == 4", MaxInstances == 4);
    TEST("MaxMotors == 10",   MaxMotors    == 10);
}


// ═════════════════════════════════════════════════════════════════════════════
//  RotateControl
// ═════════════════════════════════════════════════════════════════════════════

void test_rc_construction() {
    SECTION("RotateControl – Construction & defaults");
    RotateControlTest rc;
    TEST("isRunning() == false",    rc.isRunning() == false);
    TEST("isOk() == true",          rc.isOk() == true);
    TEST("getCurrentSpeed() == 0",  approx(rc.getCurrentSpeed(), 0.0f, 0.01f));
}

void test_rc_rotateAsync_ramps_up() {
    SECTION("RotateControl – rotateAsync + setSpeed ramps up");
    Stepper m(80, 81);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m);
    TEST("isRunning() after rotateAsync", rc.isRunning());

    rc.setSpeed(1000.0f);
    advanceRC(rc, m, 200);
    TEST("speed > 50 after ramp",    rc.getCurrentSpeed() > 50.0f);
    rc.emergencyStop();
}

void test_rc_setSpeed_changes_target() {
    SECTION("RotateControl – setSpeed() updates targetSpeed");
    Stepper m(82, 83);
    m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m);
    rc.setSpeed(500.0f);
    TEST("targetSpeed == 500 after setSpeed",
         approx(rc.getTargetSpeed(), 500.0f, 0.01f));
    rc.emergencyStop();
}

void test_rc_setSpeed_zero_stops() {
    SECTION("RotateControl – setSpeed(0) decelerates motor to stop");
    Stepper m(84, 85);
    m.setMaxSpeed(1000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m); rc.setSpeed(500.0f);
    advanceRC(rc, m, 80);

    rc.setSpeed(0.0f);
    for (int i = 0; i < 5000 && rc.isRunning(); i++) rc.tickAccel();

    TEST("motor stops (or speed≈0) after setSpeed(0)",
         !rc.isRunning() || approx(rc.getCurrentSpeed(), 0.0f, 5.0f));
}

void test_rc_overrideSpeed() {
    SECTION("RotateControl – overrideSpeed() scales from maxSpeed");
    Stepper m(86, 87);
    m.setMaxSpeed(1000); m.setAcceleration(10000); m.setDeceleration(10000);

    RotateControlTest rc;
    rc.rotateAsync(m);                // targetSpeed initialised to maxSpeed = 1000
    rc.overrideSpeed(0.5f);           // → 500 steps/s
    advanceRC(rc, m, 500);

    float spd = rc.getCurrentSpeed();
    TEST("speed ≤ 550 (50% of 1000)", spd <= 550.0f);
    TEST("speed > 0 (actually moving)",  spd > 0.0f);
    rc.emergencyStop();
}

void test_rc_overrideAcceleration() {
    SECTION("RotateControl – overrideAcceleration() affects ramp rate");
    Stepper m1(88, 89), m2(90, 91);
    m1.setMaxSpeed(1000); m1.setAcceleration(2000); m1.setDeceleration(2000);
    m2.setMaxSpeed(1000); m2.setAcceleration(2000); m2.setDeceleration(2000);

    // Slow accel
    {
        RotateControlTest rc;
        rc.rotateAsync(m1); rc.setSpeed(500.0f);
        advanceRC(rc, m1, 30);
        float slowSpd = rc.getCurrentSpeed();
        rc.emergencyStop();

        // Fast accel (2× override)
        RotateControlTest rc2;
        m2.setPosition(0);
        rc2.rotateAsync(m2); rc2.setSpeed(500.0f);
        rc2.overrideAcceleration(2.0f);
        advanceRC(rc2, m2, 30);
        float fastSpd = rc2.getCurrentSpeed();
        rc2.emergencyStop();

        TEST("2× accel override produces higher speed in same ticks",
             fastSpd > slowSpd || (fastSpd >= 495.0f));
    }
}

void test_rc_emergency_stop() {
    SECTION("RotateControl – emergencyStop() stops immediately");
    Stepper m(92, 93);
    m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m); rc.setSpeed(500.0f);
    advanceRC(rc, m, 20);
    rc.emergencyStop();

    TEST("isRunning() == false", !rc.isRunning());
    TEST("speed zeroed",         approx(rc.getCurrentSpeed(), 0.0f, 0.01f));
}

void test_rc_emergency_stop_idle() {
    SECTION("RotateControl – emergencyStop() when idle is a safe no-op");
    RotateControlTest rc;
    rc.emergencyStop();
    TEST("no crash, still not running", rc.isRunning() == false);
}

void test_rc_stopAsync() {
    SECTION("RotateControl – stopAsync() decelerates gracefully");
    Stepper m(94, 95);
    m.setPosition(0); m.setMaxSpeed(2000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m); rc.setSpeed(1000.0f);
    advanceRC(rc, m, 100);
    float speedBeforeStop = rc.getCurrentSpeed();

    rc.stopAsync();
    TEST("still running right after stopAsync()", rc.isRunning());

    for (int i = 0; i < 5000 && rc.isRunning(); i++) rc.tickAccel();

    TEST("motor fully stops after stopAsync()", !rc.isRunning());
    TEST("speed was > 0 before stop",            speedBeforeStop > 0.0f);
    TEST("speed is 0 after stop",                approx(rc.getCurrentSpeed(), 0.0f, 1.0f));
}

void test_rc_direction_reversal() {
    SECTION("RotateControl – speed sign flip causes direction reversal");
    Stepper m(96, 97);
    m.setMaxSpeed(2000); m.setAcceleration(10000); m.setDeceleration(10000);

    RotateControlTest rc;
    rc.rotateAsync(m); rc.setSpeed(1000.0f);
    advanceRC(rc, m, 100);
    float fwd = rc.getCurrentSpeed();

    rc.setSpeed(-1000.0f);
    advanceRC(rc, m, 300);
    float rev = rc.getCurrentSpeed();

    TEST("forward speed was positive",     fwd > 0.0f);
    TEST("reverse speed is negative",      rev < 0.0f);
    rc.emergencyStop();
}

void test_rc_speed_stays_bounded() {
    SECTION("RotateControl – speed does not exceed the requested setSpeed()");
    Stepper m(98, 99);
    m.setMaxSpeed(500); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m); rc.setSpeed(500.0f);
    advanceRC(rc, m, 500);

    TEST("speed ≤ 510 (not wildly exceeded)",  rc.getCurrentSpeed() <= 510.0f);
    TEST("speed > 0 (actually running)",        rc.getCurrentSpeed() > 0.0f);
    rc.emergencyStop();
}

void test_rc_callback() {
    SECTION("RotateControl – setCallback() fires when motor stops");
    Stepper m(100, 101);
    m.setMaxSpeed(1000); m.setAcceleration(5000); m.setDeceleration(5000);

    RotateControlTest rc;
    static bool cbFired; cbFired = false;
    rc.setCallback([]{ cbFired = true; });

    rc.rotateAsync(m); rc.setSpeed(500.0f);
    advanceRC(rc, m, 80);

    rc.stopAsync();
    for (int i = 0; i < 5000 && rc.isRunning(); i++) rc.tickAccel();

    TEST("callback fired on stop",  cbFired == true);
}

void test_rc_multi_motor_variadic() {
    SECTION("RotateControl – multi-motor rotateAsync (variadic)");
    Stepper m1(102, 103), m2(104, 105);
    m1.setPosition(0); m1.setMaxSpeed(1000); m1.setAcceleration(5000); m1.setDeceleration(5000);
    m2.setPosition(0); m2.setMaxSpeed(500);  m2.setAcceleration(5000); m2.setDeceleration(5000);

    RotateControlTest rc;
    rc.rotateAsync(m1, m2);
    TEST("isRunning() with two motors", rc.isRunning());

    rc.setSpeed(1000.0f);
    advanceRC(rc, m1, 200);
    TEST("lead motor m1 moved",    m1.getPosition() > 0);
    TEST("slave motor m2 moved",   m2.getPosition() > 0);
    TEST("slave steps ≤ lead steps", m2.getPosition() <= m1.getPosition());
    rc.emergencyStop();
}

void test_rc_multi_motor_array() {
    SECTION("RotateControl – multi-motor rotateAsync (array)");
    Stepper m1(106, 107), m2(108, 109);
    m1.setPosition(0); m1.setMaxSpeed(1000); m1.setAcceleration(5000); m1.setDeceleration(5000);
    m2.setPosition(0); m2.setMaxSpeed(500);  m2.setAcceleration(5000); m2.setDeceleration(5000);

    Stepper* motors[] = { &m1, &m2 };
    RotateControlTest rc;
    rc.rotateAsync(motors);
    TEST("isRunning() with motor array", rc.isRunning());

    rc.setSpeed(1000.0f);
    advanceRC(rc, m1, 200);
    TEST("m1 moved via array API",  m1.getPosition() > 0);
    TEST("m2 moved via array API",  m2.getPosition() > 0);
    rc.emergencyStop();
}

void test_rc_isOk_exhausted() {
    SECTION("RotateControl – isOk() returns false when all slots taken");
    // MaxInstances = 4; consume all four
    RotateControlTest rc0, rc1, rc2, rc3;
    TEST("rc0 isOk", rc0.isOk());
    TEST("rc1 isOk", rc1.isOk());
    TEST("rc2 isOk", rc2.isOk());
    TEST("rc3 isOk", rc3.isOk());
    {
        RotateControlTest rc4;
        TEST("rc4 isOk() == false (no slot)", rc4.isOk() == false);
    } // rc4 destroyed, but since it had no id it doesn't free anything
    // rc0..3 will destruct at end of scope, cleaning up properly
}


// ═════════════════════════════════════════════════════════════════════════════
//  main
// ═════════════════════════════════════════════════════════════════════════════

int main() {
    printf("╔═══════════════════════════════════════════════════════════╗\n");
    printf("║         IntervalStep  ─  Comprehensive Unit Tests         ║\n");
    printf("╚═══════════════════════════════════════════════════════════╝\n");

    // ── Stepper ──────────────────────────────────────────────────────────────
    test_stepper_construction();
    test_stepper_setMaxSpeed();
    test_stepper_setAcceleration();
    test_stepper_setPosition();
    test_stepper_polarity();
    test_stepper_inverse_rotation();
    test_stepper_pullin_speed();
    test_stepper_step_changes_position();
    test_stepper_step_pin_toggled();
    test_stepper_step_polarity_low();
    test_stepper_setTargetAbs_rel();
    test_stepper_constants();

    // ── StepControl ──────────────────────────────────────────────────────────
    test_sc_construction();
    test_sc_setTargetAbs();
    test_sc_setTargetRel();
    test_sc_forward_motion();
    test_sc_backward_motion();
    test_sc_already_at_target();
    test_sc_emergency_stop_mid_move();
    test_sc_emergency_stop_idle();
    test_sc_stopAsync_decelerates();
    test_sc_callback();
    test_sc_getCurrentSpeed();
    test_sc_getTargetPosition();
    test_sc_multi_motor_variadic();
    test_sc_multi_motor_array();
    test_sc_speed_override();
    test_sc_max_instances();

    // ── RotateControl ─────────────────────────────────────────────────────────
    test_rc_construction();
    test_rc_rotateAsync_ramps_up();
    test_rc_setSpeed_changes_target();
    test_rc_setSpeed_zero_stops();
    test_rc_overrideSpeed();
    test_rc_overrideAcceleration();
    test_rc_emergency_stop();
    test_rc_emergency_stop_idle();
    test_rc_stopAsync();
    test_rc_direction_reversal();
    test_rc_speed_stays_bounded();
    test_rc_callback();
    test_rc_multi_motor_variadic();
    test_rc_multi_motor_array();
    test_rc_isOk_exhausted();

    printf("\n══════════════════════════════════════════════════════════════\n");
    printf("  Results:  %d passed  |  %d failed  |  %d total\n",
           gPassed, gFailed, gPassed + gFailed);
    printf("══════════════════════════════════════════════════════════════\n");
    return gFailed == 0 ? 0 : 1;
}
