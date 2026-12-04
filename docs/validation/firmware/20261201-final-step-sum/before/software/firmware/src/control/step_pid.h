#pragma once
#include <cmath>

// Adapted control flow from lgitrt/BalancingRobot controller.c, commit
// dfa31fb4a9c52059f02f9de77e2aeed7dfff9e0e. SI units throughout.
// Positive position, pitch and STEP command use this vehicle's backward direction.
namespace control {
struct StepPid {
  float velocity = 0;  // sole wheel-command integrator, m/s
  float pitchTerm = 0, rateTerm = 0, velocityTerm = 0;
  float rawAcceleration = 0, acceleration = 0;
  float previousFeedforward = 0; // velocity feedforward memory, not another integrator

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
    // Increment the same wheel command by the trajectory's change in feedforward.
    // Constant feedforward is added once, never accumulated every tick.
    const float feedforwardAcceleration=(feedforwardMps-previousFeedforward)/dt;
    previousFeedforward=feedforwardMps;
    rawAcceleration = pitchTerm + rateTerm + velocityTerm + feedforwardAcceleration;
    acceleration = bounded(rawAcceleration, maxAcceleration);
    velocity = bounded(velocity + acceleration * dt, maxVelocity);
    return velocity;
  }
};
}  // namespace control
