#include "control/attitude.h"

extern "C" {
#include <FusionAhrs.h>
}

float accPitch = 0.0f;
float pitch = 0.0f;
float gyroPitchRate = 0.0f;
float gyroTurnRate = 0.0f;
float gyroIntegAngle = 0.0f;
float accelMagnitude = 1.0f;
float accelMagnitudeError = 0.0f;
// Retain D-frame columns 29/41 for panel/CSV compatibility. No online bias
// estimator or Kalman R remains; both fields are explicitly zero in this build.
float kalmanBias = 0.0f;
float dynamicR = 0.0f;

namespace control {
namespace {
FusionAhrs ahrs;
bool initialised = false;

// readBMI270 already corrects the physical 180-degree mounting rotation.
// This additional proper rotation maps the legacy upright (-X) to Fusion +Z:
// (X,Y,Z)_Fusion = (Z,Y,-X)_legacy, det(R)=+1. Apply R to BOTH sensors.
FusionVector bodyAcceleration(float x, float y, float z) {
  FusionVector result = {};
  result.axis.x = z;
  result.axis.y = y;
  result.axis.z = -x;
  return result;
}

float fusedPitch() {
  const FusionVector gravity = FusionAhrsGetGravity(&ahrs);
  // Preserve the old atan2(-az,-ax) convention, including tilts beyond 90 deg.
  // Euler pitch alone would fold back at 90 deg and change fall detection.
  return atan2f(-gravity.axis.x, gravity.axis.z) * RAD_TO_DEG - pitchZero;
}
}  // namespace

float calculateAccelPitch() {
  return atan2f(-az, -ax) * RAD_TO_DEG;
}

void initialiseAttitude(float accelX, float accelY, float accelZ) {
  FusionAhrsInitialise(&ahrs);
  FusionAhrsSettings settings = fusionAhrsDefaultSettings;
  settings.sampleRate = 1.0f / CONTROL_DT;
  settings.convention = FusionConventionNwu;
  settings.gain = ATTITUDE_FUSION_GAIN;
  // Disabled until the sensor range is explicitly read back; do not guess it.
  settings.gyroscopeRange = 0.0f;
  settings.accelerationRejection = ATTITUDE_FUSION_REJECTION_DEG;
  settings.magneticRejection = 0.0f;
  settings.rejectionTimeout = ATTITUDE_FUSION_RECOVERY_S;
  FusionAhrsSetSettings(&ahrs, &settings);

  // Seed the full orientation from averaged startup gravity. Do not start at
  // zero or redefine the boot pose as upright. Retain Fusion's startup ramp.
  const FusionVector acc = bodyAcceleration(accelX, accelY, accelZ);
  const float rollHalf = 0.5f * atan2f(acc.axis.y, acc.axis.z);
  const float pitchHalf = 0.5f * atan2f(-acc.axis.x,
      sqrtf(acc.axis.y * acc.axis.y + acc.axis.z * acc.axis.z));
  const float cr = cosf(rollHalf), sr = sinf(rollHalf);
  const float cp = cosf(pitchHalf), sp = sinf(pitchHalf);
  FusionQuaternion quaternion = {};
  quaternion.element.w = cr * cp;
  quaternion.element.x = sr * cp;
  quaternion.element.y = cr * sp;
  quaternion.element.z = -sr * sp;
  FusionAhrsSetQuaternion(&ahrs, quaternion);
  initialised = true;
  accPitch = atan2f(-accelZ, -accelX) * RAD_TO_DEG - pitchZero;
  pitch = fusedPitch();
  gyroIntegAngle = pitch;
  kalmanBias = dynamicR = 0.0f;
}

void updateAttitude() {
  // A non-finite gyro sample must not poison the quaternion permanently.
  if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz)) return;
  const bool validAcc = isfinite(ax) && isfinite(ay) && isfinite(az) &&
      (ax * ax + ay * ay + az * az > 1.0e-12f);
  if (!initialised) {
    if (!validAcc) return;
    initialiseAttitude(ax, ay, az);
  }
  gyroPitchRate = GY_DIRECTION * (gy - gyroYZero);
  gyroTurnRate = TURN_GYRO_DIRECTION * (gx - gyroXZero);
  FusionVector gyro = {};
  gyro.axis.x = gz - gyroZZero;
  gyro.axis.y = gyroPitchRate;
  gyro.axis.z = -(gx - gyroXZero);
  FusionVector acc = {};
  if (validAcc) {
    accPitch = calculateAccelPitch() - pitchZero;
    accelMagnitude = sqrtf(ax * ax + ay * ay + az * az);
    accelMagnitudeError = fabsf(accelMagnitude - 1.0f);
    acc = bodyAcceleration(ax, ay, az);
  } else {
    // Fusion defines zero acceleration as a missing measurement: gyro-only
    // prediction continues. Never substitute a stale gravity direction.
    accelMagnitude = 0.0f;
    accelMagnitudeError = 1.0f;
  }
  FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, acc);
  pitch = fusedPitch();
  gyroIntegAngle += gyroPitchRate * CONTROL_DT;

  // Existing forward-acceleration/velocity-prediction interface is preserved.
  imuForwardAccelG = validAcc ? clampf(IMU_FORWARD_ACCEL_DIRECTION *
      (az + sinf(pitch * DEG_TO_RAD)), -IMU_ACCEL_CLAMP_G, IMU_ACCEL_CLAMP_G) : 0.0f;
  imuForwardAccelFilteredG = (1.0f - IMU_ACCEL_LPF_ALPHA) *
      imuForwardAccelFilteredG + IMU_ACCEL_LPF_ALPHA * imuForwardAccelG;
  if (accelMagnitudeError < ACC_ERR_LOW) {
    imuSpeedPredictionTrust = 1.0f;
  } else if (accelMagnitudeError < ACC_ERR_HIGH) {
    imuSpeedPredictionTrust = 0.45f;
  } else {
    imuSpeedPredictionTrust = 0.12f;
  }
}
}  // namespace control
