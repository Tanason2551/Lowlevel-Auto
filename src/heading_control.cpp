#include "heading_control.h"

#include <math.h>

#include "math_utils.h"

HeadingController::HeadingController(float kp, float ki, float kd,
                                     float integralLimitDeg,
                                     float maxAngularVelDeg,
                                     float maxAngularAccelDeg,
                                     float yawToleranceDeg)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      integralLimitDeg_(fabsf(integralLimitDeg)),
      maxAngularVelDeg_(fabsf(maxAngularVelDeg)),
      maxAngularAccelDeg_(fabsf(maxAngularAccelDeg)),
      yawToleranceDeg_(fabsf(yawToleranceDeg)) {}

void HeadingController::reset() {
  integralDeg_ = 0.0f;
  prevYawRad_ = 0.0f;
  hasPrevYaw_ = false;
  lastOmegaDeg_ = 0.0f;
}

void HeadingController::setGains(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

HeadingControlOutput HeadingController::compute(float currentYawRad,
                                                float targetYawRad, float dt) {
  HeadingControlOutput out;
  if (dt <= 0.0f || !isfinite(currentYawRad) || !isfinite(targetYawRad)) {
    return out;
  }

  const float errorRad = math_utils::wrapAngle(targetYawRad - currentYawRad);
  out.yawErrorDeg = math_utils::radToDeg(errorRad);

  if (fabsf(out.yawErrorDeg) <= yawToleranceDeg_) {
    out.atGoal = true;
    out.omegaDeg = 0.0f;
    out.omegaRad = 0.0f;
    integralDeg_ = 0.0f;
    lastOmegaDeg_ = 0.0f;
    prevYawRad_ = currentYawRad;
    hasPrevYaw_ = true;
    return out;
  }

  out.atGoal = false;
  integralDeg_ = math_utils::clamp(integralDeg_ + out.yawErrorDeg * dt,
                                   -integralLimitDeg_, integralLimitDeg_);

  // Derivative on wrapped measurement (deg/s) avoids target-step & wrap spikes.
  float yawRateDeg = 0.0f;
  if (hasPrevYaw_) {
    const float dYawRad = math_utils::wrapAngle(currentYawRad - prevYawRad_);
    yawRateDeg = math_utils::radToDeg(dYawRad) / dt;
  }
  prevYawRad_ = currentYawRad;
  hasPrevYaw_ = true;

  const float rawOmegaDeg = math_utils::clamp(
      kp_ * out.yawErrorDeg + ki_ * integralDeg_ - kd_ * yawRateDeg,
      -maxAngularVelDeg_, maxAngularVelDeg_);

  lastOmegaDeg_ = math_utils::slewRateLimit(lastOmegaDeg_, rawOmegaDeg,
                                            maxAngularAccelDeg_, dt);
  out.omegaDeg = lastOmegaDeg_;
  out.omegaRad = math_utils::degToRad(lastOmegaDeg_);
  return out;
}
