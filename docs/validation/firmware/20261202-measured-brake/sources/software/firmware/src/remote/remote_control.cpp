#include "remote/remote_control.h"
PositionOdometry positionOdom;
PositionJog positionJog;
ManualTurnControl manualTurn;
ManualPitchControl manualForward;
bool positionHoldWasEnabled=false,positionHoldSuspended=false;
namespace remote {
static bool manualWasActive=false;
bool isActive(){return manualTurn.busy(millis())||manualForward.busy(millis());}
void tick(float dt){
  manualForward.update(millis(),dt,pitch-balanceAngleOffset);
  const bool active=manualForward.busy(millis());
  if(active!=manualWasActive){
    if(positionJog.active)stopPositionJog(PositionJog::STOP);
    captureCurrentPositionTarget();
    speedCmd=0;
  }
  manualWasActive=active;
}
void tick100(bool & jogPos){positionJogTick(jogPos);}
float manualSpeed(){return manualForward.planned/ManualPitchControl::maxAngle*5.0f;}
float turnOffset(){return turnOutput;}
bool manualPitchBusy(){return manualForward.busy(millis());}
void resetFault(){
  manualTurn.clear();manualForward.clear();manualWasActive=false;
  positionJog.cancel(PositionJog::FAULT);positionHoldSuspended=positionHoldWasEnabled=false;
}
}
