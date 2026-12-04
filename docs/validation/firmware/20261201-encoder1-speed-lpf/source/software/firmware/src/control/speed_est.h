#pragma once
// PID_STEP: encoder1 delta -> one LPF (alpha=0.4) -> vehicleSpeed, at 100Hz.
// Legacy non-PID schemes retain their historical estimator implementation.
#include <Arduino.h>
#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"

namespace control {
// Compatibility entry: PID_STEP holds the encoder sample; no IMU velocity integration.
void predictVehicleSpeedKalman();
// Compatibility entry: PID_STEP directly accepts the already-filtered encoder speed.
void correctVehicleSpeedKalman(float encoderMeasurement);
// Encoder snapshot, fixed encoder1 selection and speed update; before remote::tick100.
void tick100();
// Reset estimator diagnostics; PID_STEP also clears its LPF and resynchronises counts.
void resetSpeedEstimator();
// Read IMU and update attitude at 400Hz. PID_STEP does not predict velocity here.
bool tick400();
}  // namespace control
