#pragma once
// x-io Fusion AHRS adapter: BMI270 g / deg/s, no magnetometer, 400 Hz.
#include <Arduino.h>
#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"

namespace control {
// Legacy vertical-mount gravity angle, before fixed installation offset.
float calculateAccelPitch();
// Called after startup gyro calibration with averaged legacy-axis acceleration.
void initialiseAttitude(float accelX, float accelY, float accelZ);
// Existing control/telemetry outputs: pitch, rates, raw acceleration diagnostics.
void updateAttitude();
}  // namespace control
