#pragma once

/**
 * @file TeensyStep4.h
 * @brief Working async stepper control for Teensy 4.x
 * @version 4.0.0
 * 
 * TRUE ASYNC with proper:
 * - Forward/backward movement
 * - Direction changes (auto decel->accel)
 * - Separate acceleration/deceleration
 * - Speed override (positive or negative)
 * - Smooth stopping
 * - Position-based moves
 * 
 * NO run() calls needed - motor runs in background!
 */

#include "Stepper.h"
#include "RotateControl.h"
#include "StepControl.h"

using Stepper = TeensyStep4::Stepper;
using RotateControl = TeensyStep4::RotateControl;
using StepControl = TeensyStep4::StepControl;
