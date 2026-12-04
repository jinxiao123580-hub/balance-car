#include "control/cascade.h"
#include "control/balance.h"

// K: 1/s, X: 1/s, Y: mm/s, M: mm. Obsolete 22-slot fields remain zero for storage/wire compatibility.
int speedLoopDirection = -1;
float speedKp = 6.0f;
float speedKi = 0;
float speedKd = 0;
float MAX_SPEED_ANGLE = 0;
float SPEED_INTEGRAL_LIMIT = 0;
float SPEED_ERROR_DEADBAND = 0;
float MAX_TARGET_FORWARD_SPEED = 30.0f;
float OUTER_FULL_ANGLE_DEG = 0;
float OUTER_DISABLE_ANGLE_DEG = 0;
float outerLoopAuthority = 1.0f;
float targetForwardSpeed = 0;
float speedCmd = 0;
uint32_t lastSpeedCmdMs = 0;
uint32_t spTimeoutCount = 0;
uint32_t estopCount = 0;
float speedError = 0;
float speedPContribution = 0;
float speedIContribution = 0;
float speedAngleUnclamped = 0;
float speedAngleLimited = 0;
float speedIntegral = 0;
float speedAngleCorrection = 0;
float speedErrorPrev = 0;
float speedErrorDotFilt = 0;
float positionKp = 1.0f;
float MAX_POSITION_RETURN_SPEED = 50.0f;
float POSITION_DEADBAND_COUNT = 0.1f;
float positionError = 0;
float positionSpeedTarget = 0;
float rampTargetCount = 0;
float telemetrySpeedSnapshot100Hz = 0;
bool leanResetRequested = false;
float speedMeasTauS = 0;
float motionFeedforwardSpeed = 0;

namespace control {
bool positionLoopActive() { return positionKp > 0.0001f; }

void outerLoop(bool jogPositionControl, float manualSpeed) {
  if (speedCmd!=0 && (uint32_t)(millis()-lastSpeedCmdMs)>=SP_CMD_TIMEOUT_MS) {
    speedCmd=0;
    clearMotionIntegrator();
    ++spTimeoutCount;
  }
  const float requested = manualSpeed!=0 ? manualSpeed : speedCmd;
  if (positionLoopActive()) {
    if (jogPositionControl) rampTargetCount=targetVehiclePosition;
    else if (requested!=0) {
      rampTargetCount -= requested*MOTION_RAMP_DT_RATIO;
      // Limit accumulated command lead while blocked, without moving a stationary parking goal.
      rampTargetCount=clampf(rampTargetCount,vehiclePosition-POS_ERR_CLAMP,vehiclePosition+POS_ERR_CLAMP);
      targetVehiclePosition=rampTargetCount;
    } else rampTargetCount=targetVehiclePosition;
    positionError=rampTargetCount-vehiclePosition;
    float error=positionError;
    const float tolerance=POSITION_DEADBAND_COUNT*10.8f;
    if (error>tolerance) error-=tolerance;
    else if (error< -tolerance) error+=tolerance;
    else error=0;
    const float brakingSpeed=sqrtf(2.0f*MAX_WHEEL_ACCEL_MPS2*fabsf(error)/10800.0f)*540.0f;
    const float limit=fminf(MAX_POSITION_RETURN_SPEED*0.54f,brakingSpeed);
    const float correction=clampf(-positionKp*error*0.05f,-limit,limit);
    const float feedforward=jogPositionControl ? targetForwardSpeed : requested;
    targetForwardSpeed=clampf(feedforward+correction,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
  } else {
    positionError=0;
    targetForwardSpeed=clampf(requested,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
  }
  if(jogPositionControl)targetForwardSpeed=clampf(targetForwardSpeed,-3.0f,3.0f);
  // Keep the direct motion offset while a position error remains, even after the reference stops.
  motionFeedforwardSpeed=jogPositionControl ? targetForwardSpeed : 0;
  positionSpeedTarget=targetForwardSpeed;
  telemetrySpeedSnapshot100Hz=vehicleSpeed;
  vehicleSpeedFiltered=-vehicleSpeed; // diagnostic alias, no second velocity filter
  outerLoopAuthority=1;
  targetBalanceAngle=balanceAngleOffset;
}

void clearMotionIntegrator() {
  motionFeedforwardSpeed=0;
  rampTargetCount=targetVehiclePosition=vehiclePosition;
  positionError=positionSpeedTarget=targetForwardSpeed=0;
  speedIntegral=speedError=speedErrorPrev=speedErrorDotFilt=0;
  speedPContribution=speedIContribution=speedAngleCorrection=speedAngleUnclamped=speedAngleLimited=0;
  vehicleSpeedFiltered=-vehicleSpeed;
  resetWheelController();
}
}  // namespace control
