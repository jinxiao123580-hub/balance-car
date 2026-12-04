#include "control/cascade.h"
#include "control/balance.h"
#include "remote/position_jog.h"

// K: deg/(m/s), I: deg/m, N: deg; X: 1/s, Y: mm/s, M: mm.
int speedLoopDirection = -1;
float speedKp = 6.8754935f;
float speedKi = 6.8754935f;
float speedKd = 0;
float MAX_SPEED_ANGLE = 3.0f;
float SPEED_INTEGRAL_LIMIT = 0;
float SPEED_ERROR_DEADBAND = 0;
float MAX_TARGET_FORWARD_SPEED = 10.8f; // default 20 displayed mm/s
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
static float appliedSpeedTarget=0;
static constexpr float requestAccelerationMps2=.04f; // existing 40 displayed mm/s²
static float brakingSpeedForDistance(float distanceCount) {
  return sqrtf(2.0f*requestAccelerationMps2*fabsf(distanceCount)/10800.0f)*540.0f;
}
static float anticipatedEndpointSpeed(float distanceCount, float measuredTowardSpeed, float requestedTowardSpeed) {
  // Planning assumptions in the existing display scale, not measured physical limits.
  constexpr float brakeAccelerationMps2=.04f;
  constexpr float responseTimeS=.3f;
  const float measured=fmaxf(0.0f,measuredTowardSpeed)/540.0f;
  const float requested=fmaxf(0.0f,requestedTowardSpeed)/540.0f;
  // Reserve the extra stopping distance when the vehicle outruns its request.
  // The remaining request then uses the usual square-root braking envelope.
  const float reserve=measured*responseTimeS+
      fmaxf(0.0f,measured*measured-requested*requested)/(2.0f*brakeAccelerationMps2);
  const float available=fmaxf(0.0f,distanceCount/10800.0f-reserve);
  return sqrtf(2.0f*brakeAccelerationMps2*available)*540.0f;
}
bool positionLoopActive() { return positionKp > 0.0001f; }

void outerLoop(bool jogPositionControl, float manualSpeed) {
  if (speedCmd!=0 && (uint32_t)(millis()-lastSpeedCmdMs)>=SP_CMD_TIMEOUT_MS) {
    speedCmd=0;
    rampTargetCount=targetVehiclePosition=vehiclePosition; // brake smoothly; keep live balance state
    ++spTimeoutCount;
  }
  const float requested = manualSpeed!=0 ? manualSpeed : speedCmd;
  if (positionLoopActive()) {
    if (jogPositionControl) rampTargetCount=targetVehiclePosition;
    else if (requested!=0) {
      // Velocity mode does not simultaneously chase a moving position anchor.
      rampTargetCount=targetVehiclePosition=vehiclePosition;
    } else rampTargetCount=targetVehiclePosition;
    positionError=rampTargetCount-vehiclePosition;
    float error=positionError;
    const float tolerance=POSITION_DEADBAND_COUNT*10.8f;
    if (error>tolerance) error-=tolerance;
    else if (error< -tolerance) error+=tolerance;
    else error=0;
    const float brakingSpeed=brakingSpeedForDistance(error);
    const float limit=fminf(MAX_POSITION_RETURN_SPEED*0.54f,brakingSpeed);
    const float correction=clampf(-positionKp*error*0.05f,-limit,limit);
    const float feedforward=jogPositionControl ? targetForwardSpeed : requested;
    targetForwardSpeed=clampf(feedforward+correction,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
  } else {
    positionError=0;
    targetForwardSpeed=clampf(requested,-MAX_TARGET_FORWARD_SPEED,MAX_TARGET_FORWARD_SPEED);
  }
  if (jogPositionControl && positionJog.active) {
    // Limit the complete request (trajectory + position correction) by distance
    // to the real endpoint, not just distance to the moving reference.
    const float remaining=positionJog.goal-vehiclePosition;
    const float tolerance=POSITION_DEADBAND_COUNT*10.8f;
    const float usableDistance=fmaxf(0.0f,fabsf(remaining)-tolerance);
    const float direction=remaining>=0 ? 1.0f : -1.0f;
    // Position/encoder speed are backward-positive; the request is forward-positive.
    const float endpointLimit=anticipatedEndpointSpeed(usableDistance,
        direction*vehicleSpeed,-direction*targetForwardSpeed);
    if (targetForwardSpeed*remaining>0) targetForwardSpeed=0; // withdraw an outward request
    else targetForwardSpeed=clampf(targetForwardSpeed,-endpointLimit,endpointLimit);
  }
  // Same request acceleration determines the envelope and the final slew.
  const float maxChange=requestAccelerationMps2*540.0f*.01f; // count/50ms per 10ms outer-loop tick
  appliedSpeedTarget+=clampf(targetForwardSpeed-appliedSpeedTarget,-maxChange,maxChange);
  targetForwardSpeed=appliedSpeedTarget;
  // One motion path: target speed -> speed PI -> target pitch.
  motionFeedforwardSpeed=0;
  positionSpeedTarget=targetForwardSpeed;
  telemetrySpeedSnapshot100Hz=vehicleSpeed;
  vehicleSpeedFiltered=-vehicleSpeed; // diagnostic alias, no second velocity filter
  outerLoopAuthority=1;
  // updateBalance refreshes the PI angle at 400Hz.
}

void clearMotionIntegrator() {
  motionFeedforwardSpeed=0;
  appliedSpeedTarget=0;
  rampTargetCount=targetVehiclePosition=vehiclePosition;
  positionError=positionSpeedTarget=targetForwardSpeed=0;
  speedIntegral=speedError=speedErrorPrev=speedErrorDotFilt=0;
  speedPContribution=speedIContribution=speedAngleCorrection=speedAngleUnclamped=speedAngleLimited=0;
  vehicleSpeedFiltered=-vehicleSpeed;
  resetWheelController();
}
}  // namespace control
