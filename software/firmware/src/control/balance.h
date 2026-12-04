#pragma once
#include <Arduino.h>
#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"
#include "control/motor.h"
namespace control {
void updateBalance();  // 400Hz: feedback -> acceleration -> wheel speed -> STEP Hz
void resetWheelController();
void clearOutputDiagnostics();
}
