#include "control/balance.h"
#include "control/cascade.h"
#include "control/speed_est.h"
#include "control/step_pid.h"

// P,D: m/s² per rad and per rad/s. S: m/s². L: STEP Hz.
// The remaining historical fields are diagnostics/protocol slots, not controllers.
int balanceDirection = -1;
float balanceAngleOffset = 1.0f;
float balanceKp = 50.0f;
float balanceKd = 1.0f;
float BALANCE_OUTPUT_LIMIT_HZ = 9999.0f;
float BALANCE_OUTPUT_SLEW_HZ = 0;
float BALANCE_ACCEL_SCALE = 0;
float BALANCE_ANGLE_DEADBAND_DEG = 0;
float HIGH_SPEED_ACCEL_START_HZ = 0;
float HIGH_SPEED_ACCEL_LIMIT_HZ = 0;
float targetBalanceAngle = 2.0f;
float balanceOutput = 0;
float balancePOutput = 0;
float balanceDOutput = 0;
float finalBalanceOutput = 0;
float mixedBalanceOutput = 0;
float limitedBalanceOutput = 0;
float balanceAccelRawOutput = 0;
float balanceAccelLimitedOutput = 0;
float balanceAccelEffectiveLimit = 0;
bool highSpeedAccelProtectionActive = false;
float balanceAccelSubstepOutput = 0;
float integratedMotorSpeedCommand = 0;
uint8_t balanceAccelDivider = 0;
float lastFinalBalanceOutput = 0;
uint16_t reversalSoftTicksRemaining = 0;
uint8_t fallConfirmCount = 0;

float MAX_WHEEL_ACCEL_MPS2 = 4.0f;
namespace control {
static StepPid wheelController;
void resetWheelController() {
  wheelController.reset();
  integratedMotorSpeedCommand = 0;
  finalBalanceOutput = mixedBalanceOutput = limitedBalanceOutput = lastFinalBalanceOutput = 0;
}

void updateBalance() {
  // Existing odometry/STEP coordinates are positive backward; SP internally is forward-positive.
  constexpr float radiansPerDegree = 0.017453292519943295f;
  constexpr float mpsPerSpeedUnit = 20.0f / 10800.0f;
  constexpr float metresPerStep = 0.0000625f;
  // Speed PI supplies a moving reference; O stays the mechanical baseline.
  speedError = targetForwardSpeed + vehicleSpeed;
  const float velocity = wheelController.update(
      (pitch-balanceAngleOffset)*radiansPerDegree, gyroPitchRate*radiansPerDegree,
      vehicleSpeed*mpsPerSpeedUnit, -targetForwardSpeed*mpsPerSpeedUnit,
      balanceKp, balanceKd, speedKp, MAX_WHEEL_ACCEL_MPS2,
      fminf(BALANCE_OUTPUT_LIMIT_HZ,MAX_STEP_HZ)*metresPerStep, CONTROL_DT,
      speedKi, MAX_SPEED_ANGLE);
  // Existing angle diagnostics now expose the actual PI contributions.
  speedIntegral = wheelController.speedIntegral;
  speedPContribution = wheelController.speedP; // deg
  speedIContribution = wheelController.speedI; // deg
  speedAngleUnclamped = wheelController.tiltRawDeg;
  speedAngleLimited = speedAngleCorrection = wheelController.tiltDeg;
  targetBalanceAngle = balanceAngleOffset + speedAngleCorrection;
  balancePOutput = wheelController.pitchTerm/metresPerStep;  // Hz/s
  balanceDOutput = wheelController.rateTerm/metresPerStep;   // Hz/s
  balanceOutput = balancePOutput+balanceDOutput;
  balanceAccelRawOutput = wheelController.rawAcceleration;       // m/s²
  balanceAccelLimitedOutput = wheelController.acceleration;      // m/s²
  balanceAccelEffectiveLimit = MAX_WHEEL_ACCEL_MPS2;              // m/s²
  integratedMotorSpeedCommand = wheelController.velocity/metresPerStep; // total wheel speed Hz
  finalBalanceOutput = mixedBalanceOutput = limitedBalanceOutput = lastFinalBalanceOutput = velocity/metresPerStep;
}

void clearOutputDiagnostics() {
  resetWheelController();
  balancePOutput=balanceDOutput=balanceOutput=turnOutput=0;
  balanceAccelRawOutput=balanceAccelLimitedOutput=balanceAccelSubstepOutput=0;
  balanceAccelEffectiveLimit=MAX_WHEEL_ACCEL_MPS2;
  telemetrySpeedSnapshot100Hz=positionSpeedTarget=positionError=0;
  speedCmd=0;
  clearMotionIntegrator();
  resetSpeedEstimator();
}
}  // namespace control
