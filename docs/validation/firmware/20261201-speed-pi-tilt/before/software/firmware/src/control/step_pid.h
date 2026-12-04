#pragma once
#include <cmath>

// Adapted control flow from lgitrt/BalancingRobot controller.c, commit
// dfa31fb4a9c52059f02f9de77e2aeed7dfff9e0e. SI units throughout.
// Positive position, pitch and STEP command use this vehicle's backward direction.
namespace control {
struct StepPid {
  float velocity = 0;  // balance correction integrator only, m/s
  float pitchTerm = 0, rateTerm = 0, velocityTerm = 0;
  float rawAcceleration = 0, acceleration = 0;

  static float bounded(float x, float limit) {
    return std::fmax(-limit, std::fmin(x, limit));
  }
  void reset() { *this = StepPid{}; }

  float update(float pitchErrorRad, float rateRadS, float measuredMps,
               float requestedMps, float kp, float kd, float kv,
               float maxAcceleration, float maxVelocity, float dt, float feedforwardMps=0) {
    if (!std::isfinite(pitchErrorRad) || !std::isfinite(rateRadS) ||
        !std::isfinite(measuredMps) || !std::isfinite(requestedMps) ||
        !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(kv) ||
        !std::isfinite(maxAcceleration) || !std::isfinite(maxVelocity) ||
        !std::isfinite(dt) || !std::isfinite(feedforwardMps) || dt <= 0 || maxAcceleration <= 0 || maxVelocity <= 0) {
      reset();
      return 0;
    }
    pitchTerm = kp * pitchErrorRad;
    rateTerm = kd * rateRadS;
    // Positive velocity feedback matches the chosen inverted-pendulum coordinates:
    // braking first moves the wheels under the centre of mass.
    velocityTerm = kv * (measuredMps - requestedMps);
    rawAcceleration = pitchTerm + rateTerm + velocityTerm;
    acceleration = bounded(rawAcceleration, maxAcceleration);
    const float output = bounded(velocity + acceleration * dt + feedforwardMps, maxVelocity);
    velocity = output - feedforwardMps; // anti-windup follows the actual total-output limit
    return output; // final sum every tick; feedforward never enters the correction integral
  }
};
}  // namespace control
