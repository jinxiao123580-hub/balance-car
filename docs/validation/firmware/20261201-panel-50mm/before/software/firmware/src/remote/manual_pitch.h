#pragma once
#include <Arduino.h>
#include <cmath>
#include "remote/manual_turn.h"
struct ManualPitchControl {
  static constexpr float maxAngle=2.0f; // historical packet scale; no longer a tilt setpoint
  float requested=0,applied=0,planned=0,rate=0;
  uint32_t receivedMs=0;
  bool seen=false,needsZero=false;
  int phase=0;
  void clear(){requested=applied=planned=rate=0;seen=false;needsZero=false;phase=0;}
  void seed(float){} // protocol adapter; no hidden control state
  void command(float value,uint32_t now){
    requested=std::isfinite(value)?ManualTurnControl::clamp(value,-maxAngle,maxAngle):0;
    applied=planned=requested;receivedMs=now;seen=true;
  }
  bool busy(uint32_t now)const{return seen && (uint32_t)(now-receivedMs)<350 && requested!=0;}
  float normalAuthority()const{return 1;}
  void update(uint32_t now,float,float){if(!busy(now))requested=applied=planned=0;}
};
extern ManualPitchControl manualForward;
