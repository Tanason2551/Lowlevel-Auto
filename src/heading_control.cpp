#include "heading_control.h"

#include <math.h>

#include "math_utils.h"

HeadingController::HeadingController(float kp, float ki, float kd,
                                     float integralLimitDeg,
                                     float maxAngularVelDeg,
                                     float yawToleranceDeg)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      integralLimitDeg_(fabsf(integralLimitDeg)),
      maxAngularVelDeg_(fabsf(maxAngularVelDeg)),
      yawToleranceDeg_(fabsf(yawToleranceDeg)) {}

void HeadingController::reset() {
  integralDeg_ = 0.0f;
  prevYawRad_ = 0.0f;
  hasPrevYaw_ = false;
}

void HeadingController::setGains(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

HeadingControlOutput HeadingController::compute(float currentYawRad,
                                                float targetYawRad, float dt) {
  return computeWithTolerance(currentYawRad, targetYawRad, dt,
                              yawToleranceDeg_);
}

HeadingControlOutput HeadingController::computeWithTolerance(
    float currentYawRad, float targetYawRad, float dt, float yawToleranceDeg) {
  HeadingControlOutput out;
  if (dt <= 0.0f || !isfinite(currentYawRad) || !isfinite(targetYawRad)) {
    return out;
  }

  const float tol =
      (yawToleranceDeg >= 0.0f) ? yawToleranceDeg : yawToleranceDeg_;
  const float errorRad = math_utils::wrapAngle(targetYawRad - currentYawRad);
  out.yawErrorDeg = math_utils::radToDeg(errorRad);

  if (fabsf(out.yawErrorDeg) <= tol) {
    out.atGoal = true;
    out.omegaDeg = 0.0f;
    out.omegaRad = 0.0f;
    integralDeg_ = 0.0f;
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

  out.omegaDeg = math_utils::clamp(
      kp_ * out.yawErrorDeg + ki_ * integralDeg_ - kd_ * yawRateDeg,
      -maxAngularVelDeg_, maxAngularVelDeg_);
  out.omegaRad = math_utils::degToRad(out.omegaDeg);
  return out;
}
