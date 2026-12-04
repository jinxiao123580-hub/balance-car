#pragma once
#include <Arduino.h>
#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"
#include "control/balance.h"
#include "control/cascade.h"
#include "control/motor.h"
#include "remote/manual_pitch.h"
#include "remote/manual_turn.h"
#include "remote/position_jog.h"
namespace remote {
bool parseManualMotion(const char*,float&,float&);
bool isActive();
void tick(float dt);
void tick100(bool &jogPos);
float manualSpeed();
float turnOffset();
bool manualPitchBusy();
void resetFault();
void updateTurn();
}
