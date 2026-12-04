// Existing encoder odometry and distance planner; one position reference, no second control loop.
#include "remote/position_jog.h"
#include "remote/remote_control.h"
float vehiclePosition = 0.0f;
int32_t positionZeroCount1 = 0;
int32_t positionZeroCount2 = 0;
float targetVehiclePosition = 0.0f;

namespace remote {
void positionJogTick(bool & jogPositionControl) {
  jogPositionControl = false;
  if (positionJog.active) {
    int mode = (encoder1Trusted && encoder2Trusted) ? 0: (encoder1Trusted ? 1: (encoder2Trusted ? 2: 3));
    positionJog.update(vehiclePosition, vehicleSpeed, mode, millis(), .01f);
    if (!positionJog.active) {
      captureCurrentPositionTarget();
      if (positionJog.reason == PositionJog::ARRIVED) {
        targetVehiclePosition = positionJog.goal;
        rampTargetCount = targetVehiclePosition;
        positionError = targetVehiclePosition - vehiclePosition;
      }
    } else {
      jogPositionControl = true;
      targetVehiclePosition = positionJog.reference;
      positionError = targetVehiclePosition - vehiclePosition;
      positionSpeedTarget = targetForwardSpeed = -positionJog.referenceSpeed;
    }
  }
}
void positionHold() {
  int32_t a, b;
  noInterrupts();
  a = encoder1Count;
  b = encoder2Count;
  interrupts();
  int mode = (encoder1Trusted && encoder2Trusted) ? 0: (encoder1Trusted ? 1: (encoder2Trusted ? 2: 3));
  vehiclePosition = positionOdom.update(a, b, mode);
  if (positionJog.active && (fabsf(pitch - balanceAngleOffset) > 5 || fabsf(speedKp) < .000001f || !control::positionLoopActive())) {
    stopPositionJog(PositionJog::FAULT);
    return;
  }
  if (positionJog.active && mode != positionJog.source) {
    stopPositionJog(PositionJog::SOURCE_CHANGED);
    return;
  }
  positionHoldSuspended=false;
  if (positionJog.active) targetVehiclePosition = positionJog.reference;
  positionError = targetVehiclePosition - vehiclePosition;
}
void captureCurrentPositionTarget() {
  if (positionJog.active) positionJog.cancel(PositionJog::STOP);
  int32_t a, b;
  noInterrupts();
  a = encoder1Count;
  b = encoder2Count;
  interrupts();
  int mode = (encoder1Trusted && encoder2Trusted) ? 0: (encoder1Trusted ? 1: (encoder2Trusted ? 2: 3));
  vehiclePosition = positionOdom.update(a, b, mode);
  targetVehiclePosition = vehiclePosition;
  rampTargetCount = vehiclePosition; // 同步串级位置参考；捕获只在事件发生时执行。
  positionError = positionSpeedTarget = 0;
  targetForwardSpeed = 0;
  speedIntegral = 0;
  speedErrorPrev = targetForwardSpeed - (- vehicleSpeed);
  speedErrorDotFilt = 0;
}
void stopPositionJog(int reason) {
  positionJog.cancel(reason);
  captureCurrentPositionTarget();
}

}  // namespace remote
