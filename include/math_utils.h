#pragma once

#include <math.h>

namespace math_utils {

constexpr float PI_F = 3.14159265358979323846f;
constexpr float TWO_PI_F = 2.0f * PI_F;

inline float degToRad(float deg) {
  return deg * (PI_F / 180.0f);
}

inline float radToDeg(float rad) {
  return rad * (180.0f / PI_F);
}


inline float wrapAngle(float rad) {
  float wrapped = fmodf(rad + PI_F, TWO_PI_F);
  if (wrapped < 0.0f) {
    wrapped += TWO_PI_F;
  }
  return wrapped - PI_F;
}

inline float clamp(float value, float minVal, float maxVal) {
  if (value < minVal) return minVal;
  if (value > maxVal) return maxVal;
  return value;
}


/// Compute exponential ramp time constant tau = max(|target - current| / accel, tauMin).
inline float computeExpTau(float current, float target, float accel,
                           float tauMin = 0.02f) {
  if (accel <= 0.0f) {
    return tauMin;
  }
  const float rawTau = fabsf(target - current) / accel;
  return (rawTau > tauMin) ? rawTau : tauMin;
}

/// Advance current velocity exponentially toward target with max acceleration
/// bound (accel * dt), snapping cleanly within snapEpsilon.
inline float expRampStep(float current, float target, float tauSec,
                         float accel, float dt, float snapEpsilon = 0.002f) {
  const float err = target - current;
  if (fabsf(err) <= snapEpsilon) {
    return target;
  }
  if (dt <= 0.0f) {
    return current;
  }
  const float safeTau = (tauSec > 0.02f) ? tauSec : 0.02f;
  const float alpha = 1.0f - expf(-dt / safeTau);
  const float maxDv = (accel > 0.0f) ? (accel * dt) : fabsf(err);
  return current + clamp(err * alpha, -maxDv, maxDv);
}

} 
