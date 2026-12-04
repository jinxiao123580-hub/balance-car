#pragma once
#include <cmath>

// Speed PI -> target pitch -> pitch PD -> integrated wheel speed.
// Control relationship follows JJRobots B-ROBOT EVO2 (Control.ino, GPL v2).
// Gains are expressed in this vehicle's SI units, not copied from B-ROBOT.
// Positive position, pitch and STEP command use this vehicle's backward direction.
namespace control {
struct StepPid {
  float velocity = 0;  // complete wheel speed, m/s
  float speedIntegral = 0; // integral of speed error, m
  float tiltDeg = 0, speedP = 0, speedI = 0, tiltRawDeg = 0;
  float pitchTerm = 0, rateTerm = 0, velocityTerm = 0;
  float rawAcceleration = 0, acceleration = 0;

  static float bounded(float x, float limit) {
    return std::fmax(-limit, std::fmin(x, limit));
  }
  void reset() { *this = StepPid{}; }

  float update(float pitchErrorRad, float rateRadS, float measuredMps,
               float requestedMps, float kp, float kd, float kv,
               float maxAcceleration, float maxVelocity, float dt,
               float ki=0, float maxTiltDeg=3) {
    if (!std::isfinite(pitchErrorRad) || !std::isfinite(rateRadS) ||
        !std::isfinite(measuredMps) || !std::isfinite(requestedMps) ||
        !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(kv) ||
        !std::isfinite(maxAcceleration) || !std::isfinite(maxVelocity) ||
        !std::isfinite(dt) || !std::isfinite(ki) || !std::isfinite(maxTiltDeg) ||
        dt <= 0 || maxAcceleration <= 0 || maxVelocity <= 0 || maxTiltDeg <= 0 || kv < 0 || ki < 0) {
      reset();
      return 0;
    }
    const float error = requestedMps - measuredMps;
    speedP = kv * error; // deg, K is deg/(m/s)
    // Bound the integral's angle contribution and freeze only when it would
    // drive an already saturated angle/actuator further into saturation.
    const float nextIntegral = ki > 0 ? bounded(speedIntegral + error*dt, maxTiltDeg/ki) : 0;
    const float nextTilt = speedP + ki*nextIntegral;
    const float deltaTilt = ki*(nextIntegral-speedIntegral);
    const bool angleBlocked = (nextTilt > maxTiltDeg && error > 0) || (nextTilt < -maxTiltDeg && error < 0);
    const bool actuatorBlocked = (std::fabs(rawAcceleration) >= maxAcceleration && deltaTilt*rawAcceleration < 0) ||
                                (std::fabs(velocity) >= maxVelocity && deltaTilt*velocity < 0);
    if (!angleBlocked && !actuatorBlocked) speedIntegral = nextIntegral;
    if (ki == 0) speedIntegral = 0;
    speedI = ki*speedIntegral;
    tiltRawDeg = speedP + speedI;
    tiltDeg = bounded(tiltRawDeg,maxTiltDeg);
    pitchTerm = kp * (pitchErrorRad - tiltDeg*0.017453292519943295f);
    rateTerm = kd * rateRadS;
    velocityTerm = 0; // no parallel velocity-to-acceleration or STEP offset path
    rawAcceleration = pitchTerm + rateTerm;
    acceleration = bounded(rawAcceleration, maxAcceleration);
    velocity = bounded(velocity + acceleration * dt, maxVelocity);
    return velocity;
  }
};
}  // namespace control
