#pragma once
#include <Arduino.h>
#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"
namespace control {
bool positionLoopActive();
void outerLoop(bool jogPositionControl, float manualSpeed=0);
void clearMotionIntegrator();
}
